"""Erreur d'interpolation : compare la base au calcul direct sur des points tirés au hasard. python -m performance.precision BASE AVION"""
import json, sys
import numpy as np
from . import generateur as G
from .modele import Avion, HorsDomaine

POINTS = {'decollage': G.point_decollage, 'montee': G.point_montee, 'croisiere': G.point_croisiere}


def mesurer(base, chemin, n=300, graine=0):
    d = G.lire(chemin); av = Avion(donnees=d); con = G.ouvrir(base); rng = np.random.default_rng(graine); r = {}
    for t, f in POINTS.items():
        for reg in (('max', 'economique') if t == 'croisiere' else (None,)):
            e, refus, contraire = {k: [] for k in G.VALEURS[t]}, 0, 0
            for _ in range(n):
                q = {k: float(rng.uniform(d['grille'][k][0], d['grille'][k][-1])) for k in G.CLES[t]}
                try:
                    x = G.interroger(con, t, regime=reg, **q)
                except HorsDomaine:
                    refus += 1; continue
                try:
                    v = f(av, *([reg] if reg else []), *q.values())
                except HorsDomaine:
                    contraire += 1; continue                      # la base répond là où l'avion ne peut pas voler
                for k in e:
                    if abs(v[k]) > 1e-9: e[k].append(abs(x[k] / v[k] - 1))
            r[t + (f'_{reg}' if reg else '')] = dict(points=n, refuses=refus, reponses_a_tort=contraire, **{k: {'mediane': round(float(np.median(l)), 5), 'p95': round(float(np.quantile(l, .95)), 5), 'max': round(float(max(l)), 5)} for k, l in e.items()})
    return r


if __name__ == '__main__':
    print(json.dumps(mesurer(*sys.argv[1:3]), indent=1, ensure_ascii=False))
