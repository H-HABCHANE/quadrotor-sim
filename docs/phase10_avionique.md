# Phase 10 : centrale anémométrique en C++17

Une centrale anémométrique (*Air Data Computer*) transforme deux pressions et une température
en altitude, vitesse et nombre de Mach. Ce modèle est écrit comme un composant de simulateur
d'entraînement : des exigences, une architecture, un modèle C++, des tests et des pannes à injecter.

**Ce que ce modèle n'est pas :** il ne reproduit aucun équipement réel. Les formules viennent de
l'atmosphère standard et de l'écoulement isentropique. Aucune donnée constructeur n'a été utilisée,
et le code ne suit pas de processus de certification.

## Exigences

Chaque exigence a un test du même nom (`ctest -R EXG-ADC-04`). Un test Python vérifie que la liste
ci-dessous et celle du code sont identiques.

| Identifiant | Exigence | Preuve |
|---|---|---|
| EXG-ADC-01 | Calculer l'altitude-pression de -2 000 à 50 000 ft, à 1 ft près aux points publiés | U.S. Standard Atmosphere 1976 (0 et 11 km ; 20 km pour la fonction d'atmosphère) |
| EXG-ADC-02 | Corriger l'altitude du QNH ; un QNH invalide ne touche que cette sortie | Lecture de l'altitude du terrain au sol |
| EXG-ADC-03 | Calculer la vitesse conventionnelle (CAS) à 0,05 kt près au niveau de la mer | CAS = TAS = M·a₀ en atmosphère standard |
| EXG-ADC-04 | Calculer le Mach à 10⁻⁴ près | Tables NACA 1135, M = 0,5 ; 0,8 ; 1,0 |
| EXG-ADC-05 | Calculer la température statique et la vitesse vraie (TAS) | Formule de la vitesse du son |
| EXG-ADC-06 | Calculer la vitesse verticale à 1 % près, 10 s après le début d'une montée stable | Montée imposée à 1 500 ft/min |
| EXG-ADC-07 | Signaler une entrée non finie, nulle ou négative, sans invalider les sorties qui n'en dépendent pas | 4 valeurs invalides sur 4 entrées |
| EXG-ADC-08 | Ne rien afficher hors domaine : altitude, CAS < 30 kt, M > 1, pression totale sous la statique | 6 cas aux limites |
| EXG-ADC-09 | Reproduire un pitot bouché, drain bouché ou ouvert, et le retour à la normale | Sens de l'erreur en montée |
| EXG-ADC-10 | Reproduire une prise statique bouchée | Altitude figée, CAS surestimée en descente |
| EXG-ADC-11 | Alerter si deux voies diffèrent plus que le seuil pendant plus que la durée choisie | Avant, après, retour, voie invalide |
| EXG-ADC-12 | Échanger les sorties en mots ARINC 429 (BNR) et rejeter tout bit inversé | Mot de référence, aller-retour, 32 bits inversés un à un |

## Architecture

```
pressions vraies ─► PressureLines ─► AirDataComputer ─► Outputs ─► encode_bnr ─► mot 32 bits
                    (pannes)          (calcul, validité)    │
                                                            └─► DisagreeMonitor (voie 1 / voie 2)
```

- La **panne est séparée du calculateur** : comme sur un avion, il ne sait pas que sa prise est bouchée.
- Chaque sortie porte un **état** : normal, pas de donnée calculée, ou panne. Une valeur invalide
  n'est jamais présentée comme bonne.
- `update` fonctionne à pas fixe, **sans allocation ni exception**.

| Fichier | Rôle |
|---|---|
| `avionique/include/atmosphere.hpp` | Atmosphère standard et écoulement isentropique |
| `avionique/include/centrale.hpp` | Interfaces |
| `avionique/src/centrale.cpp` | Calculs, pannes, comparateur, ARINC 429 |
| `avionique/src/scenarios.cpp` | Trois exercices de panne |
| `avionique/tests/test_centrale.cpp` | Un test par exigence |
| `tests/test_avionique.py` | Contrôle croisé avec Python |

## Validation croisée

`tests/test_avionique.py` tire 5 000 points de vol au hasard (altitude, Mach de 0,2 à 0,95, écart
de température de ±30 K). La pression statique y vient d'une **intégration numérique de l'équilibre
hydrostatique**, et non de la formule du C++. La CAS est retrouvée par résolution numérique.

Sur les points où la CAS dépasse 30 kt, l'écart maximal est inférieur à 0,00001 ft en altitude et
0,00001 kt en CAS et en TAS.

La loi de compression isentropique est la même des deux côtés ; elle est contrôlée séparément par
les tables NACA (EXG-ADC-04). Ces écarts mesurent la justesse du calcul, **pas celle d'un vrai
capteur** : ni bruit, ni retard des tuyaux, ni erreur de position des prises.

## Exercices de panne

Voie 1 en panne à 60 s, voie 2 saine, vitesse vraie de 250 kt (CAS) pendant tout l'exercice.
La trajectoire est imposée : l'avion ne réagit pas à ce que lit le pilote.

![Exercices de panne](../results/avionique.png)

| Exercice | Ce que lit la voie 1 après 5 min | Alerte vitesse | Alerte altitude |
|---|---|---|---|
| Pitot et drain bouchés, montée de 10 000 à 20 000 ft | **432 kt** au lieu de 250 | 9,9 s | aucune |
| Pitot bouché, drain ouvert, palier à 10 000 ft | plus de vitesse affichée | 5,1 s | aucune |
| Prise statique bouchée, descente de 20 000 à 10 000 ft | **432 kt** et toujours 20 000 ft | 11,8 s | 11,0 s |

Les délais sont comptés depuis la panne et comprennent les 5 s de confirmation.

**Le piège est dans le premier et le troisième cas :** la vitesse lue augmente alors que l'avion garde
la même. Un pilote qui réduit les gaz ou cabre pour la corriger s'approche du décrochage.

Seuils du comparateur : 5 kt et 200 ft pendant plus de 5 s, valeurs courantes dans les supports de
formation du 737. Ils n'ont pas été vérifiés dans un manuel constructeur. Un comparateur à deux voies
signale le désaccord, mais **ne dit pas laquelle a tort**.

## ARINC 429

Labels 203 (altitude, 17 bits), 206 (CAS, 14 bits) et 210 (TAS, 15 bits). Leurs plages ont été
recoupées avec le tableau d'interface d'un manuel Honeywell MK VI. Le Mach n'est pas transmis, faute
de source vérifiée pour sa plage.

## Reproduire

```bash
cmake -S avionique -B build/avionique && cmake --build build/avionique
ctest --test-dir build/avionique --output-on-failure
python -m pytest -q tests/test_avionique.py     # demande aussi scipy
python scenarios_avionique.py                   # -> results/avionique*.{csv,json,png}
```

Le code compile sans avertissement avec `-Wall -Wextra -Wpedantic -Wconversion -Wshadow -Werror`.
Douze erreurs introduites volontairement (exposant, seuil, panne, parité, etc.) ont toutes été détectées
par au moins un test. Les tests passent aussi avec AddressSanitizer et UBSan (`-DADC_SANITIZE=ON`).
