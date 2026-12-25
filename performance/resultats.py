"""Résume deux bases dans results/performance.json : python -m performance.resultats BASE_1 BASE_2 results/performance.json"""
import json, sys
from . import generateur as G, precision
from .modele import FT, KT, Avion


def main(b1, b2, sortie):
    f = G.ICI / 'avions' / 'atr72_600.toml'; r = {'interpolation': precision.mesurer(b1, f)}; a = Avion(f)
    for n, b in (('fiche_2020', b1), ('fiche_2022', b2)):
        c = G.ouvrir(b); r[n] = {'comparaison': [tuple(x)[1:] for x in c.execute('SELECT * FROM comparaison')],
                                 'lignes_et_hors_domaine': {t: tuple(c.execute(f'SELECT COUNT(*), SUM(raison IS NOT NULL) FROM {t}').fetchone()) for t in G.CLES},
                                 'controles_et_reussis': tuple(c.execute('SELECT COUNT(*), SUM(reussi) FROM controle').fetchone())}
    r['croisiere_max_95pc_masse'] = {n: [round(float(a.croisiere_max(.95 * 22800, n * 100 * FT)[i]) * k, 1) for i, k in ((0, 1 / KT), (1, 3600))] for n in range(100, 201, 20)}
    json.dump(r, open(sortie, 'w', encoding='utf-8'), indent=1, ensure_ascii=False)


if __name__ == '__main__':
    main(*sys.argv[1:4])
