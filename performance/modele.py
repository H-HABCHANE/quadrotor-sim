"""Performances d'un avion à turbopropulseurs : atmosphère, puissance, traînée, montée, croisière, décollage, mission. Unités SI en interne."""
import functools, math, tomllib
import numpy as np

G, R, GAM = 9.80665, 287.05287, 1.4
P0, T0, RHO0, A0 = 101325.0, 288.15, 1.225, 340.294
KT, FT, NM, SHP = 0.514444, 0.3048, 1852.0, 745.69987


def atmosphere(h, disa=0.0):
    """h en m (altitude-pression) -> pression, température, densité. Troposphère seulement."""
    if not -600 <= h <= 11000:
        raise ValueError(f'altitude {h:.0f} m hors du modèle (-600 à 11 000 m)')
    p = P0 * (1 - 0.0065 * h / T0) ** 5.2558797
    t = T0 - 0.0065 * h + disa
    return p, t, p / (R * t)


def cas_vers_tas(cas, h, disa=0.0):
    p, t, _ = atmosphere(h, disa)
    qc = P0 * ((1 + 0.2 * (cas / A0) ** 2) ** 3.5 - 1)
    return math.sqrt(5 * GAM * R * t * ((qc / p + 1) ** (1 / 3.5) - 1))


def tas_vers_cas(tas, h, disa=0.0):
    p, t, _ = atmosphere(h, disa)
    qc = p * ((1 + tas ** 2 / (5 * GAM * R * t)) ** 3.5 - 1)
    return A0 * math.sqrt(5 * ((qc / P0 + 1) ** (1 / 3.5) - 1))


class HorsDomaine(Exception):
    """L'avion ne peut pas voler ce point : la raison est enregistrée dans la base."""


class Avion:
    def __init__(self, chemin=None, donnees=None, **remplace):
        self.d = donnees or tomllib.load(open(chemin, 'rb'))
        self.v = {k: float(x[0]) for k, x in self.d['parametres'].items()} | remplace
        for k, x in self.v.items():
            setattr(self, k, x)
        self.k = 1 / (math.pi * self.envergure ** 2 / self.surface_aile * self.oswald)
        self.disque = math.pi * self.diametre_helice ** 2 / 4

    # --- forces -------------------------------------------------------------------------------------------------
    def puissance(self, regime, h, disa=0.0):
        """Puissance d'un moteur (W) : limite mécanique du régime, ou limite thermique quand l'air est moins dense ou plus chaud."""
        rho = atmosphere(h, 0)[2]
        th = self.p_thermique_sol * (rho / RHO0) ** self.exposant_densite * (1 - self.perte_par_degre * disa)
        return min(self.v['p_' + regime], th * self.v['p_' + regime] / self.p_croisiere if regime != 'montee' else th * self.p_montee / self.p_croisiere) * SHP

    def poussee(self, p, v, rho):
        """Poussée d'une hélice : théorie du disque actif, P·rendement = T (V + vi) avec T = 2 rho A (V + vi) vi."""
        u, a = self.rendement_helice * p, 2 * rho * self.disque
        w = (u / a) ** (1 / 3) + v                                    # w = V + vi, racine de a w² (w - V) = u
        for _ in range(40):
            f = a * w * w * (w - v) - u; pas = f / (a * (3 * w * w - 2 * w * v)); w -= pas
            if abs(pas) < 1e-10:
                break
        return u / w

    def puissance_pour(self, t, v, rho):
        vi = (-v + math.sqrt(v * v + 2 * t / (rho * self.disque))) / 2
        return t * (v + vi) / self.rendement_helice

    def trainee(self, m, v, rho, un_moteur=False, n=1.0):
        q = 0.5 * rho * v * v; cz = n * m * G / (q * self.surface_aile)
        return q * self.surface_aile * (self.cx0 + (self.cx0_un_moteur if un_moteur else 0) + self.k * cz * cz)

    def debit(self, p_totale, h, moteurs=2):
        """Consommation (kg/s) : droite de Willans. Une turbine brûle déjà du carburant à puissance nulle, d'autant moins que l'air est peu dense."""
        vide = self.conso_a_vide * moteurs * self.p_decollage * SHP * atmosphere(h)[0] / P0
        return self.cs * (p_totale + vide) / 3.6e6

    # --- montée -------------------------------------------------------------------------------------------------
    def montee(self, m, h, disa=0.0, cas=None, un_moteur=False):
        """Vitesse verticale (m/s), vitesse vraie, débit."""
        rho = atmosphere(h, disa)[2]; cas = cas or self.v_montee * KT; v = cas_vers_tas(cas, h, disa)
        n, regime = (1, 'continue') if un_moteur else (2, 'montee'); p = self.puissance(regime, h, disa)
        pente = (n * self.poussee(p, v, rho) - self.trainee(m, v, rho, un_moteur)) / (m * G)
        acc = v / G * (cas_vers_tas(cas, h + 50, disa) - cas_vers_tas(cas, h - 50, disa)) / 100      # CAS constante : l'avion accélère en montant
        t = atmosphere(h, disa)[1]
        return v * pente / (1 + acc) * (t - disa) / t, v, self.debit(n * p, h, n)

    def monter(self, m, h0, h1, disa=0.0, pas=150.0):
        """Temps (s), distance (m), carburant (kg) entre deux altitudes."""
        t = d = f = 0.0; n = max(1, math.ceil((h1 - h0) / pas)); dh = (h1 - h0) / n
        for i in range(n):
            vz, v, q = self.montee(m - f, h0 + (i + .5) * dh, disa)
            if vz < 100 * FT / 60:
                raise HorsDomaine('montee_inferieure_a_100_ft_min')
            dt = dh / vz; t += dt; d += math.sqrt(max(v * v - vz * vz, 0)) * dt; f += q * dt
        return t, d, f

    # --- croisière ----------------------------------------------------------------------------------------------
    def v_max_reglementaire(self, h, disa=0.0):
        t = atmosphere(h, disa)[1]
        return min(cas_vers_tas(self.vmo * KT, h, disa), self.mmo * math.sqrt(GAM * R * t))

    def croisiere_a(self, m, h, v, disa=0.0):
        """Débit (kg/s) à la vitesse vraie v."""
        rho = atmosphere(h, disa)[2]
        return self.debit(2 * self.puissance_pour(self.trainee(m, v, rho) / 2, v, rho), h)

    def v_mini(self, m, h, disa=0.0):
        """Au moins 1,3 fois la vitesse de décrochage volets rentrés, déduite de V2 (V2 = 1,13 Vs, volets sortis ; +20 % sans volets : hypothèse)."""
        return cas_vers_tas(1.3 * 1.2 * self.v2_masse_max / 1.13 * KT * math.sqrt(m / self.masse_max_decollage), h, disa)

    def croisiere_max(self, m, h, disa=0.0):
        """Vitesse vraie (m/s) et débit au régime de croisière maximal."""
        rho = atmosphere(h, disa)[2]; p = self.puissance('croisiere', h, disa)
        ex = lambda v: 2 * self.poussee(p, v, rho) - self.trainee(m, v, rho)
        haut, bas = self.v_max_reglementaire(h, disa), self.v_mini(m, h, disa)
        if ex(haut) >= 0:
            return haut, self.croisiere_a(m, h, haut, disa), 'vitesse_limite'
        g = np.linspace(haut, bas, 40); s = next((i for i, v in enumerate(g) if ex(v) >= 0), None)
        if s is None:
            raise HorsDomaine('puissance_insuffisante')
        a, b = g[s], g[s - 1]
        for _ in range(50):
            c = (a + b) / 2
            a, b = (c, b) if ex(c) >= 0 else (a, c)
        return a, self.croisiere_a(m, h, a, disa), 'puissance'

    def croisiere_economique(self, m, h, disa=0.0):
        """Vitesse donnant 99 % de la meilleure distance par kg, du côté rapide (« long range »)."""
        vmax = self.croisiere_max(m, h, disa)[0]; g = np.linspace(self.v_mini(m, h, disa), vmax, 120)
        sr = np.array([v / self.croisiere_a(m, h, v, disa) for v in g]); i = int(sr.argmax())
        j = i + int(np.flatnonzero(sr[i:] >= 0.99 * sr[i])[-1])
        return float(g[j]), self.croisiere_a(m, h, float(g[j]), disa), 'economique'

    # --- décollage ----------------------------------------------------------------------------------------------
    def v2(self, m, h, disa=0.0):
        return cas_vers_tas(self.v2_masse_max * KT * math.sqrt(m / self.masse_max_decollage), h, disa)

    def pente_n1(self, m, h, disa=0.0):
        """Pente en montée au second segment, un moteur arrêté, train rentré, volets de décollage."""
        rho = atmosphere(h, disa)[2]; v = self.v2(m, h, disa); q = .5 * rho * v * v * self.surface_aile
        cz = m * G / q; d = q * (self.cx0 + self.cx0_un_moteur + 0.5 * self.cx0_decollage + self.k * cz * cz)
        return (self.poussee(self.puissance('decollage_un_moteur', h, disa), v, rho) - d) / (m * G)

    def decollage(self, m, h, disa=0.0, vent=0.0, pente=0.0):
        """Longueur de décollage (m) : la plus grande de 1,15 x décollage normal et de la longueur équilibrée avec panne d'un moteur.
        Vent de face compté à 50 %, vent arrière à 150 %, comme dans la réglementation."""
        rho = atmosphere(h, disa)[2]; w = vent * (0.5 if vent > 0 else 1.5); s = self.surface_aile
        v2 = self.v2(m, h, disa); vr = 0.95 * v2
        if self.pente_n1(m, h, disa) < 0.024:
            raise HorsDomaine('pente_un_moteur_inferieure_a_2_4_pourcent')
        cx = self.cx0 + self.cx0_decollage + self.k * self.cz_roulage ** 2 * 0.6      # 0,6 : effet de sol
        pn, p1 = self.puissance('decollage', h, disa), self.puissance('decollage_un_moteur', h, disa)

        def acc(v, n):
            q = .5 * rho * v * v * s; t = n * self.poussee(pn if n == 2 else p1, max(v, 1.0), rho) if n else 0.0
            mu, x, z = (self.frottement, cx, self.cz_roulage) if n else (self.freinage, cx + 0.03, 0.1)
            return (t - q * (x + (self.cx0_un_moteur if n == 1 else 0)) - mu * max(m * G - q * z, 0)) / m - G * pente

        N = 60; g = np.linspace(max(w, 0), vr, N + 1); mi = (g[1:] + g[:-1]) / 2; dv = np.diff(g)      # vitesses air ; la distance se compte au sol
        a2, a1, a0 = (np.array([acc(v, n) for v in mi]) for n in (2, 1, 0))
        if a2.min() <= 0:
            raise HorsDomaine('acceleration_insuffisante')
        x2 = np.r_[0, np.cumsum((mi - w) * dv / a2)]
        x1 = np.r_[0, np.cumsum(((mi - w) * dv / np.maximum(a1, 1e-3))[::-1])][::-1]       # de V1 à VR sur un moteur
        x0 = np.r_[0, np.cumsum((mi - w) * dv / -a0)]                                       # arrêt depuis V1
        def envol(n):
            gm = max((n * self.poussee(pn if n == 2 else p1, v2, rho) - .5 * rho * v2 ** 2 * s * (self.cx0 + self.cx0_decollage + self.k * (m * G / (.5 * rho * v2 ** 2 * s)) ** 2)) / (m * G) - pente, 0.012)
            return (v2 - w) * 2.0 + 35 * FT / gm                                            # 2 s de rotation puis 35 ft à pente constante
        normal = 1.15 * (x2[-1] + envol(2))
        continuer = x2 + (g - w) * 1.0 + x1 + envol(1); arreter = x2 + (g - w) * 3.0 + x0  # 1 s et 3 s de réaction
        equilibre = float(np.maximum(continuer, arreter).min())
        return max(normal, equilibre), v2, 'normal' if normal >= equilibre else 'panne_moteur'

    # --- plafond et mission -------------------------------------------------------------------------------------
    def plafond_un_moteur(self, m, disa=0.0):
        """Altitude (m) où la pente nette (brute moins 1,1 %) s'annule, à la meilleure vitesse."""
        def net(h):
            return max(vz / v for vz, v, _ in (self.montee(m, h, disa, c * KT, True) for c in range(120, 181, 5))) - 0.011
        a, b = 0.0, self.plafond * FT
        if net(a) < 0:
            raise HorsDomaine('pente_nette_negative_au_sol')
        if net(b) >= 0:
            return b
        for _ in range(40):
            c = (a + b) / 2; a, b = (c, b) if net(c) >= 0 else (a, c)
        return a

    def descendre(self, m, h0, h1, disa=0.0):
        t = d = f = 0.0; vz = self.vz_descente * FT / 60; n = max(1, math.ceil((h0 - h1) / 300)); dt = (h0 - h1) / n / vz
        for i in range(n):
            h = h0 - (i + .5) * (h0 - h1) / n; v = min(cas_vers_tas(self.v_descente * KT, h, disa), self.v_max_reglementaire(h, disa)); rho = atmosphere(h, disa)[2]
            pousse = max(self.trainee(m, v, rho) - m * G * vz / v, 0)
            t += dt; d += v * dt; f += self.debit(2 * self.puissance_pour(pousse / 2, v, rho), h) * dt
        return t, d, f

    def etape(self, m, distance, h, disa=0.0, mode='max'):
        """Montée, croisière, descente et manoeuvres autour des aéroports : temps (s) et carburant (kg), sans roulage."""
        tm, dm, fm = self.monter(m, 1500 * FT, h, disa); td, dd, fd = self.descendre(m - fm, h, 1500 * FT, disa); reste = distance - dm - dd
        if reste < 0:
            raise HorsDomaine('etape_trop_courte_pour_ce_niveau')
        t = f = 0.0; N = 10
        for _ in range(N):
            v, q, _r = (self.croisiere_max if mode == 'max' else self.croisiere_economique)(m - fm - f, h, disa); dt = reste / N / v; t += dt; f += q * dt
        bas = 1500 * FT; man = self.manoeuvres * 60
        return tm + t + td + man, fm + f + fd + man * self.croisiere_a(m - fm - f - fd, bas, 1.3 * self.v_mini(m, bas) / 1.2, disa)

    def reserves(self, m):
        """Dégagement de 100 NM et attente de 30 min (hypothèses) ; les 5 % d'imprévus sont ajoutés par `mission`."""
        h = 10000 * FT; v, q, _ = self.croisiere_economique(m, h); hatt = 1500 * FT
        g = np.linspace(self.v_mini(m, hatt), self.v_max_reglementaire(hatt), 40)
        return 100 * NM / v * q * 1.15 + 1800 * min(self.croisiere_a(m, hatt, x) for x in g)

    def mission(self, distance, passagers=72, niveau=200, mode='max', roulage=10):
        """Carburant et temps « bloc », en ajustant la masse au décollage au carburant emporté."""
        m = self.masse_max_decollage; vide = self.masse_a_vide + passagers * self.masse_passager; taxi = roulage * 60 * self.debit(0.05 * 2 * self.p_croisiere * SHP, 0)
        for _ in range(30):
            t, f = self.etape(min(m, self.masse_max_decollage), distance, niveau * 100 * FT, mode=mode); r = self.reserves(vide + 500) + 0.05 * f
            n = vide + f + r
            if abs(n - m) < 0.05:
                break
            m = n
        return dict(masse_decollage=n, carburant_bloc=f + taxi, temps_bloc=t + roulage * 60, carburant_embarque=f + r + taxi)

    def rayon(self, passagers=72, niveau=200, mode='eco'):
        """Distance maximale (m) avec ce nombre de passagers, limitée par la masse au décollage ou le réservoir."""
        a, b = 150 * NM, 2500 * NM
        for _ in range(30):
            c = (a + b) / 2; x = self.mission(c, passagers, niveau, mode); ok = x['masse_decollage'] <= self.masse_max_decollage and x['carburant_embarque'] <= self.carburant_max
            a, b = (c, b) if ok else (a, c)
        return a


def meilleur_niveau(av, m, disa=0.0):
    """Niveau (centaines de pieds) où la vitesse de croisière maximale est la plus grande."""
    return max(range(100, int(av.plafond / 100) + 1, 10), key=lambda n: _v(av, m, n, disa))


def _v(av, m, n, disa):
    try:
        return av.croisiere_max(m, n * 100 * FT, disa)[0]
    except HorsDomaine:
        return 0.0
