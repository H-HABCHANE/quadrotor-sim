# Bilan d'énergie d'un circuit simulé

Quelle erreur commet-on si l'on estime la consommation pendant un virage à partir du seul vol stationnaire ? Le script compare le calcul statique à une période d'un huit simulé par le modèle à six degrés de liberté du dépôt.

![Puissance et durée équivalente](../results/energy.png)

La ligne est la moyenne des trois périodes. La zone colorée couvre leurs valeurs extrêmes.

## Reproduire les résultats

Depuis la racine du dépôt, avec les dépendances du simulateur, NumPy, Matplotlib, pytest et un compilateur C++17 accessible par la commande `c++`, exécuter les commandes suivantes.

```bash
python3 bilan_energie.py --jobs 3
python3 comparer_energie.py --minutes 10
python3 -m pytest -q tests/test_energy.py
```

Le premier script compile le lecteur C++ dans un répertoire temporaire et produit [les bilans par circuit](../results/energy.csv). Le second lit ce fichier, vérifie que les 27 cas sont présents une seule fois et produit [la comparaison au stationnaire](../results/energy_design.csv) et le graphique. On peut le relancer seul pour modifier la durée cible.

## Hypothèses et calcul

- Le châssis de référence pèse 760 g. Les batteries fictives pèsent 160, 240 et 320 g. On ajoute 0, 100 ou 200 g au centre de masse. Les inerties et les paramètres des moteurs restent fixes.
- Le huit horizontal a des amplitudes de 1 m et 0,5 m. Les périodes testées sont de 5, 7 et 9 s. On intègre séparément les 2 s de mise en vitesse (ramp_wh) et le premier tour complet (energy_wh), à 500 Hz. Leur somme doit retrouver l'intégrale sur le journal entier. Seul le tour est répété pour calculer la durée équivalente.
- En stationnaire, la poussée totale équilibre le poids. Les quatre moteurs tournent à la même vitesse. La puissance mécanique vaut alors `m g km_ratio omega_hover`.
- En mouvement, on multiplie le module du couple résistant de chaque rotor par sa vitesse angulaire. Les quatre contributions s'additionnent, quels que soient les sens de rotation. La puissance électrique est la somme divisée par un rendement constant de 0,80, avec 4 W pour les auxiliaires. L'intégrale par trapèzes est convertie de joules en Wh.
- Le budget disponible vaut 80 % de la masse de batterie en kg multipliée par 160 Wh/kg. La durée équivalente en minutes vaut 60 fois ce budget divisé par la puissance moyenne du circuit en W.

## Résultats et interprétation

Le modèle stationnaire sous-estime la consommation d'un tour de 0,47 à 6,09 % par rapport à la simulation dynamique. La différence est la plus grande à la période de 5 s.

| Masse de la batterie | Durée équivalente minimale sur neuf cas |
| --- | ---: |
| 160 g | 9,69 min |
| 240 g | 13,14 min |
| 320 g | 15,95 min |

Pour illustrer une contrainte de conception, on fixe un seuil arbitraire de 10 minutes dans chacun des neuf cas. Parmi les trois options, celle de 240 g est la plus légère qui satisfait ce critère. Le modèle statique aurait accepté celle de 160 g. À 16 minutes, aucune des trois ne convient.

Le programme [C++](../validation/energy/replay.cpp) relit les temps et les quatre vitesses brutes fournis par Python. Il recalcule la puissance de pointe, l'énergie et le budget restant. Sur les 94 527 échantillons, l'écart maximal entre les deux intégrales d'un tour est inférieur à 2 × 10⁻¹⁵ Wh sur la machine de test. L'écart quadratique moyen de suivi de position reste inférieur à 7,8 cm pour chaque circuit.

Cet accord vérifie la cohérence des implémentations. Les deux utilisent les mêmes hypothèses physiques. La durée est une extrapolation à consommation périodique constante. Le modèle ne traite ni le décollage et l'atterrissage, ni la décharge non linéaire, les effets de température ou le vent. Aucune mesure sur batterie ou en vol réel n'a servi à étalonner ces estimations.
