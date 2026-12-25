# Optimisation multidisciplinaire : GEMSEO et OpenMDAO

Quelle est la masse minimale d'un quadricoptère qui doit tenir une durée donnée ? Agrandir la batterie augmente l'autonomie, mais alourdit aussi la structure, les moteurs et les variateurs. Le même problème couplé est résolu avec GEMSEO et OpenMDAO, puis contrôlé sans eux.

![Front masse/autonomie](../results/mdo.png)

À gauche, l'optimum pour chaque nombre d'éléments de batterie. À droite, le surcoût en masse pour tenir la durée avec 95 % de réussite.

## Problème

- **Objectifs :** minimiser la masse, maximiser l'autonomie en stationnaire. Le front est obtenu en imposant une autonomie de 10 à 20 min (epsilon-contrainte).
- **Variables :** diamètre d'hélice (0,18 à 0,33 m) et capacité (1 à 10 Ah), continus ; nombre d'éléments en série (3 à 6), entier et énuméré.
- **Contraintes :** autonomie, courant maximal de la batterie, vitesse de rotation nécessaire pour une poussée de deux fois le poids, chute de tension comprise.
- **Disciplines :** structure, propulsion, énergie, masse. La masse totale dépend des trois autres et les alimente en retour.

**MDF** résout ce couplage à chaque itération (Gauss-Seidel). **IDF** donne à l'optimiseur une copie des variables échangées et impose leur égalité par des contraintes. Les quatre combinaisons utilisent SLSQP, les mêmes équations et les mêmes dérivées (pas complexe).

## Résultats

| Outil | Formulation | Cas résolus | Évaluations de disciplines (médiane) | Jacobiennes (médiane) |
|---|---|---:|---:|---:|
| GEMSEO | MDF | 23 / 24 | 1 007 | 28 |
| GEMSEO | IDF | 23 / 24 | 32 | 32 |
| OpenMDAO | MDF | 23 / 24 | 892 | 28 |
| OpenMDAO | IDF | 23 / 24 | 32 | 28 |

- **Même solution partout :** sur les 23 cas, l'écart de masse entre les quatre résultats reste sous 0,01 g.
- **Contrôle indépendant :** une grille d'un million de points par cas ne trouve jamais mieux, et s'approche à moins de 2 g. Elle ne trouve aucun point admissible pour le 24e cas (3 éléments, 20 min).
- **IDF évalue environ 30 fois moins les disciplines que MDF ici.** Ce rapport dépend de la tolérance très serrée du couplage (1e-11). Il ne mesure pas la qualité des outils, dont les coûts sont proches à formulation égale.

| Autonomie visée | Éléments | Diamètre | Masse | Réussite avec incertitudes | Masse pour 95 % | Autonomie sur le huit simulé |
|---:|---:|---:|---:|---:|---:|---:|
| 10 min | 5 | 0,189 m | 711 g | 77 % | 732 g | 9,9 min |
| 12 min | 5 | 0,191 m | 752 g | 50 % | 808 g | 11,3 min |
| 14 min | 5 | 0,195 m | 825 g | 50 % | 917 g | 13,1 min |
| 16 min | 5 | 0,200 m | 925 g | 50 % | 1 094 g | 15,0 min |
| 18 min | 5 | 0,207 m | 1 079 g | 50 % | 1 616 g (6 éléments) | 16,9 min |
| 20 min | 5 | 0,228 m | 1 421 g | 50 % | aucune solution | 18,8 min |

- **Un optimum sans marge échoue une fois sur deux.** À 14 min, passer à 95 % de réussite coûte 11 % de masse. À 18 min, le surcoût atteint 50 %. À 20 min, aucune solution n'existe dans les bornes.
- **Le stationnaire est optimiste.** Rejoué sur un huit de 5 s avec le simulateur à six degrés de liberté, chaque drone optimisé à partir de 12 min perd environ 6 % d'autonomie. Il faudrait intégrer cette mission dans la contrainte.
- À 10 min, la capacité est à sa borne basse (1 Ah), ce qui explique les 77 %.

## Reproduire

```bash
pip install -r requirements-mdo.txt
python etude_mdo.py --jobs 4        # environ 3 minutes -> results/mdo.csv, mdo.json, mdo.png
python -m pytest -q tests/test_mdo.py
```

## Limites

- Les lois de masse, la résistance de la batterie et les écarts-types (5 % sur la capacité et le couple, 3 % sur la poussée, 0,02 sur le rendement) sont des hypothèses, sans mesure ni données constructeur. Les masses obtenues ne sont donc pas des valeurs de conception.
- Le point de référence reprend les paramètres du dépôt : 760 g sans batterie à 1 kg. Le diamètre de référence de 0,254 m est supposé.
- La marge de fiabilité est cherchée sur l'autonomie seulement, avec 20 000 tirages, puis vérifiée sur 20 000 autres. Les contraintes de courant et de vitesse restent déterministes.
- L'énumération convient à quatre valeurs entières. Avec beaucoup de variables discrètes, il faudrait un algorithme adapté.
- GEMSEO est utilisé en version 7.0.0rc0, la version installée par pip sous Python 3.14.
