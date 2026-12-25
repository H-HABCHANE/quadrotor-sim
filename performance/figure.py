"""Figure de synthèse : python -m performance.figure BASE_1 BASE_2 results/performance.png  (données lues dans les bases)."""
import sys
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from .generateur import ouvrir

NOMS = {'vitesse_croisiere_max': 'vitesse max', 'debit_croisiere_max': 'débit à vitesse max', 'decollage_masse_max': 'décollage, masse max', 'decollage_300nm': 'décollage, étape 300 NM',
        'decollage_300nm_3000ft_isa10': 'décollage, 3 000 ft, ISA+10', 'plafond_un_moteur': 'plafond, un moteur', 'rayon_max_passagers': 'rayon, 72 passagers'}


def nom(k):
    a, _, d = k.rpartition('_')
    return NOMS.get(k) or {'carburant': 'carburant', 'temps': 'temps', 'temps_vol': 'temps'}[a] + ' ' + d.replace('nm', ' NM')


def main(b1, b2, sortie):
    c1, c2 = ouvrir(b1), ouvrir(b2); plt.rcParams.update({'font.size': 9, 'axes.spines.top': False, 'axes.spines.right': False})
    f, (g, d) = plt.subplots(1, 2, figsize=(12, 5.6), gridspec_kw={'width_ratios': [1, 1.15]}, layout='constrained')
    tons = ['#9ec5e8', '#5b9bd0', '#2a6fa8', '#123f66']; masses = [16000, 18000, 20000, 22000]
    for m, c in zip(masses, tons):
        l = c1.execute('SELECT ecart_isa, longueur_m FROM decollage WHERE masse=? AND terrain_ft=2000 AND vent_kt=0 AND raison IS NULL ORDER BY 1', (m,)).fetchall()
        g.plot([x[0] for x in l], [x[1] for x in l], '-o', color=c, lw=2, ms=4); g.annotate(f'{m // 1000} t', (l[-1][0], l[-1][1]), xytext=(6, -3), textcoords='offset points', color=c)
    g.set(xlabel='Écart à la température standard (°C)', ylabel='Longueur de décollage (m)', title='Décollage à 2 000 ft, sans vent (modèle)'); g.set_xlim(-22, 36); g.grid(axis='y', alpha=.25)
    e = [('2020', x) for x in c1.execute("SELECT nom, ecart FROM comparaison WHERE groupe='verification' ORDER BY nom")] + [('2022', x) for x in c2.execute('SELECT nom, ecart FROM comparaison ORDER BY nom')]
    for i, (a, x) in enumerate(e[::-1]):
        v = round(100 * x['ecart'], 1) + 0.0; d.barh(i, v, color='#c8553d' if abs(v) > 5 else '#2a6fa8', height=.62); d.annotate(f'{v:+.1f}', (v, i), xytext=(4 if v >= 0 else -4, 0), textcoords='offset points', va='center', ha='left' if v >= 0 else 'right', fontsize=8)
    d.set_yticks(range(len(e)), [f'{nom(x["nom"])} ({a})' for a, x in e[::-1]]); d.axvline(0, color='#444', lw=.8); d.set_xlim(-8, 19)
    d.set(xlabel='Écart entre le modèle et la fiche publique (%)', title='21 valeurs absentes du réglage (rouge : > 5 %)'); f.savefig(sortie, dpi=130)


if __name__ == '__main__':
    main(*sys.argv[1:4])
