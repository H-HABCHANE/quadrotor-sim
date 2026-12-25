"""Génère la base de performances : calcule la grille en parallèle, contrôle les tables, les compare à la fiche publique, puis enregistre le tout."""
import datetime, hashlib, itertools, json, os, sqlite3, tomllib
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
from . import calage
from .modele import FT, KT, NM, Avion, HorsDomaine, tas_vers_cas

ICI = Path(__file__).resolve().parent
AVERTISSEMENT = 'Modèle pédagogique calé sur une fiche publique. Interdit en exploitation : seuls les documents du constructeur font foi.'
CLES = {'decollage': ('masse', 'ecart_isa', 'terrain_ft', 'vent_kt'), 'montee': ('masse', 'ecart_isa', 'niveau'), 'croisiere': ('masse', 'ecart_isa', 'niveau')}
VALEURS = {'decollage': ('longueur_m', 'v2_kt'), 'montee': ('vz_ft_min', 'temps_min', 'distance_nm', 'carburant_kg'),
           'croisiere': ('tas_kt', 'cas_kt', 'debit_kg_h', 'nm_par_kg')}


def lire(chemin):
    d = tomllib.load(open(chemin, 'rb'))
    for k, x in d['parametres'].items():
        if len(x) != 3 or x[2] not in ('fiche', 'cale', 'hypothese'):
            raise ValueError(f'paramètre « {k} » : attendu [valeur, unité, origine], reçu {x}')
    for k, g in d['grille'].items():
        if len(g) < 2 or any(b <= a for a, b in zip(g, g[1:])):
            raise ValueError(f'grille « {k} » : il faut au moins deux valeurs croissantes')
    return d


def empreinte(d):
    h = hashlib.sha256(json.dumps(d, sort_keys=True).encode())
    for f in ('modele.py', 'generateur.py', 'schema.sql'):
        h.update((ICI / f).read_bytes())
    return h.hexdigest()


# --- calcul d'un point, partagé par le générateur et par le contrôle d'interpolation -----------------------------------------
def point_decollage(av, masse, ecart_isa, terrain_ft, vent_kt):
    l, v2, lim = av.decollage(masse, terrain_ft * FT, ecart_isa, vent_kt * KT)
    return dict(longueur_m=l, v2_kt=tas_vers_cas(v2, terrain_ft * FT, ecart_isa) / KT, limite=lim)


def point_montee(av, masse, ecart_isa, niveau):
    h = niveau * 100 * FT; vz = av.montee(masse, h, ecart_isa)[0] / FT * 60
    t, d, f = av.monter(masse, 0, h, ecart_isa) if niveau else (0, 0, 0)
    if vz < 100:
        raise HorsDomaine('montee_inferieure_a_100_ft_min')
    return dict(vz_ft_min=vz, temps_min=t / 60, distance_nm=d / NM, carburant_kg=f)


def point_croisiere(av, regime, masse, ecart_isa, niveau):
    h = niveau * 100 * FT; v, q, lim = (av.croisiere_max if regime == 'max' else av.croisiere_economique)(masse, h, ecart_isa)
    return dict(tas_kt=v / KT, cas_kt=tas_vers_cas(v, h, ecart_isa) / KT, debit_kg_h=q * 3600, nm_par_kg=v / NM / q, limite=lim)


def _essai(f, *a):
    try:
        return {k: float(x) if k != 'limite' else x for k, x in f(*a).items()} | {'raison': None}
    except HorsDomaine as e:
        return {'raison': str(e)}


def _tranche(arg):
    """Toutes les tables pour une masse et une température : l'unité de travail parallèle."""
    d, m, i = arg; av, g = Avion(donnees=d), d['grille']; r = {k: [] for k in CLES}
    for t, w in itertools.product(g['terrain_ft'], g['vent_kt']):
        r['decollage'].append(dict(masse=m, ecart_isa=i, terrain_ft=t, vent_kt=w) | _essai(point_decollage, av, m, i, t, w))
    for n in g['niveau']:
        c = dict(masse=m, ecart_isa=i, niveau=n)
        r['montee'].append(c | _essai(point_montee, av, m, i, n))
        for reg in ('max', 'economique'):
            r['croisiere'].append(dict(regime=reg) | c | _essai(point_croisiere, av, reg, m, i, n))
    return r


def calculer(d, processus=None):
    taches = [(d, m, i) for m in d['grille']['masse'] for i in d['grille']['ecart_isa']]; r = {k: [] for k in CLES}
    if processus == 1:
        parts = map(_tranche, taches)
    else:
        pool = ProcessPoolExecutor(processus or os.cpu_count()); parts = pool.map(_tranche, taches)
    for p in parts:
        for k in r:
            r[k] += p[k]
    return r


# --- contrôles ---------------------------------------------------------------------------------------------------------------
def _monotone(lignes, valeur, axe, signe, autres, tolerance=1e-6):
    """Vérifie que `valeur` varie dans le sens attendu le long de `axe`, tout le reste étant fixé."""
    g, fautes, n = {}, [], 0
    for l in lignes:
        if l['raison'] is None:
            g.setdefault(tuple(l[k] for k in autres), []).append((l[axe], l[valeur]))
    for c, s in g.items():
        s.sort()
        for (a, x), (b, y) in zip(s, s[1:]):
            n += 1
            if signe * (y - x) < -tolerance * abs(x):
                fautes.append(f'{dict(zip(autres, c))} {axe} {a}->{b} : {x:.4g}->{y:.4g}')
    return not fautes and n > 0, f'{n} paires, {len(fautes)} fautes' + (' ; ' + ' | '.join(fautes[:3]) if fautes else '')


def controler(d, t):
    r, g = {}, d['grille']; p = {k: x[0] for k, x in d['parametres'].items()}
    attendu = {'decollage': np.prod([len(g[k]) for k in ('masse', 'ecart_isa', 'terrain_ft', 'vent_kt')]), 'montee': len(g['masse']) * len(g['ecart_isa']) * len(g['niveau'])}
    attendu['croisiere'] = 2 * attendu['montee']
    for k, l in t.items():
        r[f'{k}_complet'] = len(l) == attendu[k], f'{len(l)} lignes sur {attendu[k]}, dont {sum(x["raison"] is not None for x in l)} hors domaine'
        v = [x[c] for x in l if x['raison'] is None for c in VALEURS[k]]
        r[f'{k}_valeurs_finies'] = bool(v) and bool(np.isfinite(v).all()) and min(v) >= 0, f'{len(v)} valeurs'
    dec, mon, cro = (t[k] for k in ('decollage', 'montee', 'croisiere')); D = CLES['decollage']; M = CLES['montee']
    autre = lambda c, x: tuple(k for k in c if k != x)
    for axe, s in (('masse', 1), ('ecart_isa', 1), ('terrain_ft', 1), ('vent_kt', -1)):
        r[f'decollage_selon_{axe}'] = _monotone(dec, 'longueur_m', axe, s, autre(D, axe))
    for axe in M:
        r[f'montee_selon_{axe}'] = _monotone(mon, 'vz_ft_min', axe, -1, autre(M, axe))
    r['temps_selon_niveau'] = _monotone(mon, 'temps_min', 'niveau', 1, ('masse', 'ecart_isa'))
    r['distance_par_kg_selon_masse'] = _monotone(cro, 'nm_par_kg', 'masse', -1, ('regime', 'ecart_isa', 'niveau'), 2e-3)
    trop = [x for x in cro if x['raison'] is None and x['cas_kt'] > p['vmo'] + 0.01]
    r['vitesse_limite_respectee'] = not trop, f'{len(trop)} dépassements de {p["vmo"]:.0f} kt CAS'
    eco = {tuple(x[k] for k in M): x for x in cro if x['regime'] == 'economique' and x['raison'] is None}
    mal = [k for x in cro if x['regime'] == 'max' and x['raison'] is None and (k := tuple(x[c] for c in M)) in eco and eco[k]['nm_par_kg'] < x['nm_par_kg'] * (1 - 1e-6)]
    r['economique_consomme_moins'] = not mal, f'{len(eco)} points, {len(mal)} fautes'
    return r


# --- base --------------------------------------------------------------------------------------------------------------------
def ouvrir(chemin):
    neuf = not os.path.exists(chemin); con = sqlite3.connect(chemin); con.row_factory = sqlite3.Row
    if neuf:
        con.executescript((ICI / 'schema.sql').read_text())
    con.execute('PRAGMA foreign_keys = ON')
    return con


def generer(chemin_avion, base, processus=None):
    """Renvoie (numéro de génération, nouvelle ?). Même code et mêmes données : rien n'est recalculé."""
    d = lire(chemin_avion); e = empreinte(d); con = ouvrir(base)
    deja = con.execute('SELECT id FROM generation WHERE empreinte = ?', (e,)).fetchone()
    if deja:
        return deja[0], False
    t = calculer(d, processus); c = controler(d, t); av = Avion(donnees=d)
    comp = calage.seconde_fiche(av) if 'seconde_fiche' in d else calage.tableau(av)
    rate = [f'{k} ({x[1]})' for k, x in c.items() if not x[0]]
    if rate:
        raise ValueError('base refusée, contrôles en échec : ' + ' ; '.join(rate))
    with con:                                   # une seule transaction : une génération est complète ou absente
        i = con.execute('INSERT INTO generation (avion, source, empreinte, cree_le, avertissement) VALUES (?,?,?,?,?)',
                        (d['nom'], d['source'], e, datetime.datetime.now(datetime.UTC).isoformat(timespec='seconds'), AVERTISSEMENT)).lastrowid
        con.executemany('INSERT INTO parametre VALUES (?,?,?,?,?)', [(i, k, *x) for k, x in d['parametres'].items()])
        for k, l in t.items():
            col = (['regime'] if k == 'croisiere' else []) + [*CLES[k], *VALEURS[k]] + (['limite'] if k != 'montee' else []) + ['raison']
            con.executemany(f'INSERT INTO {k} (generation, {", ".join(col)}) VALUES ({", ".join("?" * (len(col) + 1))})', [(i, *(x.get(q) for q in col)) for x in l])
        con.executemany('INSERT INTO controle VALUES (?,?,?,?)', [(i, k, int(x[0]), x[1]) for k, x in c.items()])
        con.executemany('INSERT INTO comparaison VALUES (?,?,?,?,?,?,?)', [(i, *x) for x in comp])
    return i, True


def interroger(con, table, generation=None, regime=None, **ou):
    """Interpolation linéaire dans la grille. Refuse d'extrapoler et de s'appuyer sur un point hors domaine."""
    i = generation or con.execute('SELECT MAX(id) FROM generation').fetchone()[0]; filtre, arg = 'generation = ?', [i]; cles = CLES[table]
    if set(ou) != set(cles):
        raise ValueError(f'il faut exactement : {", ".join(cles)}')
    if table == 'croisiere':
        filtre += ' AND regime = ?'; arg.append(regime or 'max')
    coins = [((), 1.0)]
    for k in cles:
        g = [x[0] for x in con.execute(f'SELECT DISTINCT {k} FROM {table} WHERE generation = ? ORDER BY 1', (i,))]
        if not g[0] <= ou[k] <= g[-1]:
            raise ValueError(f'{k} = {ou[k]:g} est hors de la base ({g[0]:g} à {g[-1]:g})')
        j = min(max(int(np.searchsorted(g, ou[k], 'right')) - 1, 0), len(g) - 2); f = (ou[k] - g[j]) / (g[j + 1] - g[j])
        coins = [((*c, x), p * q) for c, p in coins for x, q in ((g[j], 1 - f), (g[j + 1], f)) if q > 0]
    r = dict.fromkeys(VALEURS[table], 0.0)
    for c, p in coins:
        l = con.execute(f'SELECT * FROM {table} WHERE {filtre} AND ' + ' AND '.join(f'{k} = ?' for k in cles), (*arg, *c)).fetchone()
        if l['raison']:
            raise HorsDomaine(f'{l["raison"]} au point voisin {dict(zip(cles, c))}')
        for k in r:
            r[k] += p * l[k]
    return r
