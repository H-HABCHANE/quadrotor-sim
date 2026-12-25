"""Règle 4 paramètres sur 4 points publiés, puis compare le modèle aux points absents du réglage numérique.
Ce n'est pas une validation à l'aveugle : voir docs/phase11_performance.md."""
from scipy.optimize import least_squares
from .modele import FT, KT, NM, Avion, HorsDomaine, meilleur_niveau

INCONNUES = {'cx0': (0.018, 0.045), 'rendement_helice': (0.75, 0.95), 'p_thermique_sol': (2132, 5000), 'cs': (0.2, 0.4)}


def points_calage(av):
    m = av.masse_max_decollage; r = {'vz_montee_sol': av.montee(m, 0)[0] / FT * 60}
    try:
        r['temps_montee_fl170'] = av.monter(m, 0, 17000 * FT)[0] / 60
    except HorsDomaine:
        r['temps_montee_fl170'] = 60.0
    v, q, _ = av.croisiere_max(.95 * 23000, 20000 * FT)
    return r | {'vitesse_croisiere_fl200': v / KT, 'debit_croisiere_fl200': q * 3600}


def points_verification(av):
    m = av.masse_max_decollage; e2, e3 = av.mission(200 * NM), av.mission(300 * NM)
    n = meilleur_niveau(av, .95 * m); v, q, _ = av.croisiere_max(.95 * m, n * 100 * FT)
    return dict(vitesse_croisiere_max=v / KT, debit_croisiere_max=q * 3600, decollage_masse_max=av.decollage(m, 0)[0], decollage_300nm=av.decollage(e3['masse_decollage'], 0)[0],
                decollage_300nm_3000ft_isa10=av.decollage(e3['masse_decollage'], 3000 * FT, 10)[0], plafond_un_moteur=av.plafond_un_moteur(.95 * m, 10) / FT,
                carburant_200nm=e2['carburant_bloc'], temps_200nm=e2['temps_bloc'] / 60, carburant_300nm=e3['carburant_bloc'], temps_300nm=e3['temps_bloc'] / 60,
                rayon_max_passagers=av.rayon() / NM)


def caler(donnees):
    noms = list(INCONNUES); cible = {k: x[0] for k, x in donnees['calage'].items()}; ech = [donnees['parametres'][n][0] for n in noms]

    def ecart(x):
        p = points_calage(Avion(donnees=donnees, **{n: v * e for n, v, e in zip(noms, x, ech)}))
        return [p[k] / c - 1 for k, c in cible.items()]
    bornes = tuple([INCONNUES[n][i] / e for n, e in zip(noms, ech)] for i in (0, 1))
    # plusieurs départs : selon que la montée est limitée par la puissance mécanique ou thermique, il existe de mauvais minimums locaux
    departs = [(c, 0.88, p, 0.26) for c in (0.025, 0.031) for p in (2400, 2850, 3600)]
    essais = [least_squares(ecart, [v / e for v, e in zip(x, ech)], bounds=bornes, diff_step=0.01, max_nfev=40) for x in departs]
    s = min(essais, key=lambda r: r.cost)
    return {n: float(v * e) for n, v, e in zip(noms, s.x, ech)}, ecart(s.x)


def seconde_fiche(av):
    m = av.masse_max_decollage; e = {d: av.mission(d * NM) for d in (200, 300, 400)}
    r = dict(decollage_masse_max=av.decollage(m, 0)[0], decollage_300nm=av.decollage(e[300]['masse_decollage'], 0)[0], plafond_un_moteur=av.plafond_un_moteur(.95 * m, 10) / FT,
             rayon_max_passagers=av.rayon() / NM)
    for d, x in e.items():
        r[f'carburant_{d}nm'], r[f'temps_vol_{d}nm'] = x['carburant_bloc'], x['temps_bloc'] / 60 - 10
    return [('seconde_fiche', k, x[0], x[1], float(r[k]), float(r[k]) / x[0] - 1) for k, x in av.d['seconde_fiche'].items()]


def tableau(av):
    c, v = points_calage(av), points_verification(av)
    return [(g, k, x[0], x[1], float(p[k]), float(p[k]) / x[0] - 1) for g, p in (('calage', c), ('verification', v)) for k, x in av.d[g].items()]
