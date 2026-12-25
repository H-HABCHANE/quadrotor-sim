# Phase 11 : générateur automatique de base de données de performances avion

Une commande calcule les performances d'un avion régional à turbopropulseurs (décollage, montée,
croisière) selon la masse, l'altitude, la température et le vent. Elle les contrôle, les compare à des
chiffres publiés, puis les range dans une base SQL où chaque valeur a une origine.

**Ce que ce modèle n'est pas :** ce ne sont pas des données ATR. Le modèle est simplifié, calé sur deux
fiches publiques de l'ATR 72-600, et sans aucun lien avec le constructeur. **Il est interdit de s'en servir
en exploitation.** Cet avertissement est enregistré dans la base et affiché à chaque consultation.

## Utiliser

```bash
pip install numpy scipy matplotlib pytest                       # Python 3.11 ou plus
python -m performance generer atr72_600                         # -> performances.db, environ 5 s
python -m performance interroger decollage --masse 21500 --ecart-isa 5 --terrain-ft 1500 --vent-kt 5
python -m performance rapport                                   # contrôles et écarts avec la fiche
python -m performance exporter tables/                          # un CSV par table
python -m pytest -q tests/test_performance.py
```

Pour un autre avion : copier `performance/avions/atr72_600.toml` et changer les valeurs. Le code ne change pas.

## Chaîne

```
avion.toml ─► calcul de la grille ─► contrôles ─► comparaison ─► SQLite ─► consultation, CSV
(valeur, unité,  (en parallèle)      (17)         à la fiche     (une seule
 origine)                              │ échec : rien n'est écrit   transaction)
```

- **Origine de chaque paramètre** : `fiche` (publié), `cale` (réglé) ou `hypothese` (choisi par moi).
- **Version** : la génération porte une empreinte du code, des paramètres et de la grille. Relancer sans
  rien changer ne recalcule rien ; changer un paramètre crée une nouvelle génération, l'ancienne reste.
- **Points impossibles** : ils gardent leur ligne avec la raison (pente insuffisante avec un moteur arrêté,
  puissance insuffisante...). Sur 2 268 points, 134 sont dans ce cas.
- **Consultation** : interpolation linéaire. Hors de la grille ou près d'un point impossible, la commande refuse.

## Modèle

| Partie | Hypothèse |
|---|---|
| Air | Atmosphère standard, décalée en température |
| Traînée | Polaire parabolique, CD = CD0 + CL² / (π A e) |
| Hélice | Disque actif, avec un rendement constant en plus |
| Moteur | Puissance limitée par la mécanique, ou par la température quand l'air est chaud ou peu dense |
| Consommation | Droite de Willans : une turbine consomme déjà à puissance nulle |
| Décollage | Plus grande de 1,15 × décollage normal et de la longueur équilibrée avec panne d'un moteur |
| Vent | 50 % du vent de face, 150 % du vent arrière |
| Étape | Montée, croisière, descente, réserves ; la masse est ajustée au carburant emporté |

## Validation

Quatre paramètres inconnus (traînée, rendement d'hélice, puissance thermique, consommation) sont réglés
sur quatre valeurs publiées : vitesse verticale au sol, temps de montée au FL170, vitesse et débit au FL200.
Le modèle est ensuite comparé à **21 autres valeurs publiées : 19 sont à moins de 5 %**.

![Décollage et écarts](../results/performance.png)

| Écart | Valeurs |
|---|---|
| Décollage (5 valeurs) | +0,2 à +3,9 % |
| Carburant d'étape, 200 à 400 NM (5 valeurs) | -2,0 à -0,6 % |
| Temps d'étape (5 valeurs) | -0,7 à +2,5 % |
| Plafond avec un moteur (2 valeurs) | +3,0 et +4,2 % |
| Rayon avec 72 passagers (2 valeurs) | -1,7 % (2020) et **+6,4 % (2022)** |
| Vitesse maximale / débit à cette vitesse | +0,6 % / **+15,2 %** |

**Le débit à vitesse maximale est faux de 15 %.** La fiche donne 275 kt « au niveau optimal », sans dire
lequel. Mon modèle trouve sa vitesse maximale au FL100, où l'avion consomme plus. Au FL160, il donne
274,5 kt et 748 kg/h, proches des 762 kg/h publiés, mais rien ne prouve que ce soit le niveau de la fiche.

**Ce n'est pas une validation à l'aveugle.** J'ai vu ces 21 valeurs pendant la mise au point. La première
version sous-estimait le carburant d'étape de 13 à 23 % : j'ai alors ajouté la consommation à puissance
nulle, 4 min de manœuvres, et pris le FL200 comme point de réglage, car son altitude est connue. Les deux
fiches décrivent aussi presque le même avion. Il faudrait des données non vues pour conclure davantage.

### Erreur d'interpolation

La base est comparée au calcul direct sur 300 points tirés au hasard par table. Elle n'a jamais répondu là
où l'avion ne peut pas voler.

| Grandeur | Médiane | 95 % des points | Maximum |
|---|---|---|---|
| Longueur de décollage | 0,5 % | 1,5 % | 2,2 % |
| Débit, croisière maximale | 0,05 % | 1,4 % | 2,0 % |
| Carburant de montée | 0,6 % | 1,9 % | 4,6 % |
| Temps de montée | 1,1 % | 2,8 % | 8,7 % |

### Tests

22 tests, dont l'équilibre des forces en croisière, le bilan d'énergie en montée, l'égalité entre calcul
parallèle et séquentiel, et le refus d'une base contenant une valeur fausse. Quatorze erreurs introduites
volontairement (signe du vent, réserves oubliées, contrôle désactivé...) ont toutes été détectées.

## Limites

- V1, VR, la piste mouillée, la pente de piste, le givrage et l'atterrissage ne sont pas dans la base.
- Les vitesses limites (250 kt, Mach 0,55), les coefficients de frottement, les réserves et l'effet de la
  température sur le moteur sont des hypothèses, non vérifiées dans un document officiel.
- Le rendement d'hélice est constant ; en réalité il dépend de la vitesse et de la puissance.
- Un vrai outil partirait des données et des logiciels du constructeur, et suivrait un processus qualifié.

## Sources

- [Fiche ATR 72-600, 2020](https://www.atr-aircraft.com/wp-content/uploads/2020/07/Factsheets_-_ATR_72-600.pdf)
- [Fiche ATR 72-600, 2022](https://www.atr-aircraft.com/wp-content/uploads/2022/06/ATR_Fiche72-600-3.pdf)
