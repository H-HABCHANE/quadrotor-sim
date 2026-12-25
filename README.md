# Projet drone — du modèle physique au vol réel

*[English version](README.en.md)*

Simulateur de quadricoptère écrit de zéro en Python : modèle physique 6 degrés de liberté,
commande en cascade de même architecture que les autopilotes PX4 / ArduPilot, capteurs
bruités et filtre de Kalman (ESKF), tests de robustesse, visualisation 3D. Les mêmes
trajectoires pilotent ensuite le vrai logiciel de vol PX4 dans Gazebo. Enfin, le contrôleur
est traduit en C et compilé dans le firmware d'un Crazyflie 2.1+ pour voler sur le drone réel
(voir [feuille de route](docs/feuille_de_route.md) et [guide matériel](docs/materiel.md)).

**[Bilan énergétique du huit simulé](docs/phase7_energie.md)** — Sur 27 configurations, le calcul en vol stationnaire sous-estime la consommation de 0,47 à 6,09 %. Un lecteur C++17 vérifie les bilans Python à partir des vitesses des moteurs.

**[Optimisation multidisciplinaire avec GEMSEO et OpenMDAO](docs/phase8_mdo.md)** — Front masse/autonomie avec variables mixtes et incertitudes. Les deux outils donnent la même masse à moins de 0,01 g sur 23 cas, résultat contrôlé par une grille.

**[Prédimensionnement d'un eVTOL à voilure fixe](docs/phase9_evtol.md)** — Aile calculée par ligne portante et VLM (0,2 % d'écart avec une référence publiée), charges, centrage et masse optimisée avec OpenMDAO. L'aile devient rentable vers 8 km.

**[Centrale anémométrique en C++17](docs/phase10_avionique.md)** — Modèle avionique pour simulateur d'entraînement : 12 exigences reliées à 12 tests, pannes de Pitot et de prise statique, comparateur à deux voies, mots ARINC 429. Contrôle croisé avec Python sur 5 000 points.

**[Générateur de base de données de performances avion](docs/phase11_performance.md)** — Tables de décollage, montée et croisière d'un turbopropulseur régional, dans une base SQL traçable. Modèle pédagogique calé sur 4 chiffres publics de l'ATR 72-600 ; 19 des 21 autres sont retrouvés à moins de 5 %.

![huit](results/huit/animation.gif)

## Lancer

```bash
pip install -r requirements.txt
python main.py tous            # tous les scénarios -> results/<scenario>/
python main.py huit --anim     # un scénario + animation GIF
python main.py vent --show     # ouvre les graphes à l'écran
python main.py huit --capteurs gps   # vol avec capteurs bruités + ESKF (ou --capteurs mocap)
python main.py filtres         # compare ESKF, Mahony et gyro seul
python robustesse.py -n 40     # 40 vols avec un drone réel différent du modèle
python -m pytest -q            # 36 tests
```

## Galerie

| Décollage | Échelon brutal + lacet de 45° | Rafale de vent de 3 N |
|---|---|---|
| ![décollage](results/decollage/animation.gif) | ![échelon](results/echelon/animation.gif) | ![vent](results/vent/animation.gif) |
| **Mission : carré de 3 m** | **Huit avec GPS simulé + ESKF** | **Stationnaire puis huit (comparaison des filtres)** |
| ![mission](results/mission/animation.gif) | ![huit gps](results/huit_gps/animation.gif) | ![filtres](results/filtres/animation.gif) |

## Structure

| Fichier | Rôle |
|---|---|
| `drone/params.py` | Paramètres physiques (masse, inertie, moteurs) et matrice d'allocation |
| `drone/rotations.py` | Quaternions, matrices de rotation, angles d'Euler |
| `drone/dynamics.py` | Équations du mouvement, intégration Runge-Kutta 4, contact avec le sol |
| `drone/mixer.py` | Poussée + couples → vitesses des 4 moteurs, gestion des saturations |
| `drone/controller.py` | Commande en cascade position → vitesse → attitude → vitesse angulaire |
| `drone/trajectory.py` | Point fixe, segments à secousse minimale, missions, huit |
| `drone/sensors.py` | Capteurs simulés : IMU biaisée, baromètre, boussole, GPS ou capture de mouvement |
| `drone/estimation.py` | Filtre de Kalman ESKF 15 états, filtre complémentaire de Mahony |
| `drone/equivariant.py` | Filtre équivariant (EqF) sur SE₂(3), trois symétries au choix |
| `drone/simulator.py` | Boucle de simulation (physique 1 kHz, contrôleur 500 Hz) et métriques |
| `drone/plots.py` | Courbes, vue 3D, animation GIF |
| `main.py` | Scénarios prêts à lancer |
| `robustesse.py` | Vols de Monte-Carlo avec erreurs de modèle |
| `comparaison_eqf.py` | Banc d'essai commun ESKF / EqF (Monte-Carlo, alignement sans compas) |
| `px4/` | PX4 v1.18 + Gazebo dans Docker, pilotage offboard avec MAVSDK (`offboard.py`) |
| `crazyflie/` | Contrôleur en C pour le firmware du Crazyflie, test SIL, compilation, script de vol |
| `avionique/` | Centrale anémométrique en C++17 (CMake, CTest), pannes et ARINC 429 |
| `performance/` | Générateur de performances avion : modèle, calage, base SQLite, contrôles, export CSV |
| `tests/` | Tests du modèle, du mixeur et du vol en boucle fermée |

## Modèle physique

État : position **p**, vitesse **v** (repère monde, z vers le haut), quaternion **q**,
vitesse angulaire **ω** (repère corps), vitesses des moteurs **Ω**.

```
ṗ = v
m v̇ = R(q)·[0, 0, T] − m g e_z − k_d v + F_vent
q̇ = ½ q ⊗ [0, ω]
J ω̇ = τ − ω × J ω
Ω̇ = (Ω_cmd − Ω) / τ_m              moteurs du premier ordre (τ_m = 20 ms)
[T, τx, τy, τz] = A · (k_f Ω²)       A : matrice d'allocation du quadricoptère en X
```

Drone de référence : 1 kg, bras de 22,5 cm (châssis de classe 450 mm), rapport
poussée/poids ≈ 3,3. Les quaternions évitent le blocage de cardan des angles d'Euler.

## Commande

```
consigne (p, v, a, lacet)
   │
   ▼  P                     PI + anticipation           géométrie
position ──► vitesse voulue ──► accélération voulue ──► poussée T + attitude voulue
                                                               │
                         P                    PID              ▼
              attitude ──► vitesse angulaire ──► couples τ ──► mixeur ──► moteurs
```

- Chaque boucle est environ 3 fois plus rapide que celle qui l'entoure. On peut donc
  les régler une par une, de l'intérieur vers l'extérieur.
- **Anticipation (feedforward)** : la trajectoire fournit aussi la vitesse et l'accélération
  voulues. Sur le huit, l'erreur de suivi passe de 1,09 m RMS (correction seule) à ~5 cm RMS.
- **Mixeur avec priorités** : si les moteurs saturent, on sacrifie d'abord la poussée,
  puis le lacet, et seulement en dernier le roulis/tangage, qui empêchent le drone de se retourner.
- **Limites** : inclinaison max 35°, vitesse max 5 m/s, terme intégral borné.

## Résultats

| Scénario | Ce qu'il montre | Résultat |
|---|---|---|
| `decollage` | décollage depuis le sol jusqu'à 1,5 m | erreur finale < 1 mm |
| `echelon` | saut brutal de consigne de 2,3 m + lacet de 45° | stabilisé en ~3 s, sans dépassement |
| `vent` | rafale de 3 N (30 % du poids) pendant 5 s | écart max ≈ 40 cm, compensé par l'intégrale |
| `huit` | deux tours d'un huit de 4 m × 2 m à ~1,6 m/s | erreur de suivi ≈ 5 cm RMS |
| `mission` | carré de 3 m, lacet vers chaque point, atterrissage | erreur max ≈ 5 cm |

Les valeurs exactes sont dans `results/<scenario>/metriques.json`.

![vent](results/vent/courbes.png)

### Compromis de réglage (gain intégral de la boucle de vitesse)

| Ki | Écart max sous rafale | Retour après rafale | Fin d'un échelon brutal |
|---|---|---|---|
| 1,5 | 48 cm | lent (~3 s de constante de temps) | rapide |
| 3 (choisi) | 40 cm | rapide | traîne de quelques cm |
| 6 | 31 cm | très rapide | traîne plus longue |

Un Ki élevé compense mieux le vent mais crée une traîne après les grands déplacements.
Intégrer seulement les petites erreurs (anti-emballement conditionnel) a été essayé : c'est
pire, car sous un vent constant l'erreur ne devient jamais assez petite pour que l'intégrale
démarre. En pratique, les trajectoires lisses (scénarios `huit`, `mission`) évitent le problème.

## Phase 2 : le drone ne connaît que ses capteurs

Détails et équations : [docs/phase2_estimation.md](docs/phase2_estimation.md).

Le contrôleur vole uniquement avec l'état estimé par un **ESKF** (filtre de Kalman étendu à
état d'erreur, comme l'EKF2 de PX4). Ce filtre fusionne une IMU biaisée à 500 Hz avec un
baromètre, une boussole et un GPS ou une capture de mouvement.

**Estimateurs d'attitude, sur les mêmes mesures** (stationnaire puis huit, `python main.py filtres`) :

| Méthode | Erreur d'attitude RMS |
|---|---|
| Gyromètre seul | 13,9° (dérive sans fin à cause du biais) |
| Filtre complémentaire de Mahony | 6,4° (trompé par l'accélération dans les virages) |
| **ESKF** | **0,65°** (il estime aussi les biais de l'IMU) |

![filtres](results/filtres/comparaison_filtres.png)

**Vol en boucle fermée sur estimation :**

| Huit de 4 m × 2 m | Erreur de suivi RMS | Erreur d'estimation RMS |
|---|---|---|
| État exact (phase 1) | 4,5 cm | — |
| Capture de mouvement + ESKF | 4,2 cm | 0,2 cm |
| GPS + ESKF | 10,9 cm | 10,0 cm |

Avec le GPS, l'erreur vient presque entièrement de l'estimation : pour mieux faire, il faut
un meilleur capteur (GPS RTK, capture de mouvement), pas un meilleur contrôleur.

**Robustesse** (`robustesse.py`) : le contrôleur garde les paramètres nominaux, et chaque vol
utilise un drone différent (masse ±20 %, inertie ±20 %, poussée ±10 %, un moteur jusqu'à
15 % plus faible, moteurs plus lents, rafale de 1 à 3 N).

| Capteurs | Vols réussis | Erreur RMS médiane | Pire erreur max |
|---|---|---|---|
| GPS + ESKF | 40/40 | 15,7 cm | 45 cm |
| Capture de mouvement + ESKF | 40/40 | 12,6 cm | 40 cm |

![robustesse](results/robustesse_gps/robustesse.png)

## Phase 3 : le vrai logiciel de vol PX4

Détails : [docs/phase3_px4.md](docs/phase3_px4.md).

PX4 v1.18 tourne en SITL avec Gazebo Harmonic (drone x500) dans un conteneur Docker.
`px4/offboard.py` le pilote en MAVLink avec **les mêmes trajectoires** que le simulateur
(position + vitesse + accélération voulues, à 50 Hz). C'est le code qui servira sur le drone réel.

```bash
./px4/lancer_px4.sh --headless     # terminal 1 : PX4 + Gazebo
python px4/offboard.py huit        # terminal 2 : décollage PX4, huit en offboard, atterrissage
```

| Trajectoire | Notre simulateur | PX4 + Gazebo (x500, réglages par défaut) |
|---|---|---|
| Stationnaire | 0 cm | 5,2 cm RMS |
| Huit 4 m × 2 m | 4,7 cm RMS | 25,9 cm RMS |
| Huit, position seule (sans anticipation) | — | 158 cm RMS |
| Carré de 3 m avec lacet | 2,9 cm RMS | 14,2 cm RMS |

![px4 huit](results/px4_huit/comparaison.png)

- **L'anticipation compte aussi pour PX4 :** sans la vitesse et l'accélération voulues,
  l'erreur sur le huit est multipliée par 6.
- **Pourquoi PX4 est moins précis ici :**
  - ses gains par défaut sont prudents, choisis pour tous les drones ;
  - le x500 pèse environ 2 kg, contre 1 kg pour notre modèle ;
  - il estime sa position avec un GPS simulé, alors que notre simulateur utilise ici l'état exact.

  La prochaine étape est d'aligner les deux : mêmes paramètres physiques et mêmes capteurs.

## Phase 4 : notre contrôleur en C, dans le firmware d'un vrai drone

Détails, achats et procédure de premier vol : [docs/phase4_crazyflie.md](docs/phase4_crazyflie.md).

La cascade est traduite en C pur (`crazyflie/app_cascade/src/cascade.c`). Ce **même fichier** est :
- testé dans le simulateur Python via ctypes, avec le modèle du Crazyflie 2.1+ (30 g, constantes
  du firmware) et une copie de son mixeur (`crazyflie/sil.py`) ;
- compilé dans le firmware officiel 2026.08 comme contrôleur « out of tree »
  (`./crazyflie/compiler_firmware.sh` → `cf2.bin`, Docker `bitcraze/builder`).

| Vérification | Résultat |
|---|---|
| C comparé au Python, 2000 états aléatoires | écart relatif ≤ 2·10⁻⁶ (précision float32) |
| Huit 1,2 m × 0,6 m, code C, état exact | 4,2 cm RMS |
| Idem avec Flow deck simulé (sans position absolue) + ESKF | 4,6 cm RMS |
| Masse +10 % / moteur −10 % / moteurs à 50 ms | 5,2 / 4,5 / 4,2 cm RMS |
| Firmware compilé | 0 avertissement, 30 % de la flash utilisés |

```bash
./crazyflie/compiler_firmware.sh                         # firmware avec notre contrôleur
cfloader flash crazyflie/app_cascade/build/cf2.bin stm32-fw
python -m crazyflie.vol huit                             # vol réel (stabilizer.controller = 6)
python -m crazyflie.vol huit --controleur pid            # même vol avec le PID de Bitcraze
```

Le vol réel est la prochaine étape : il attend le matériel.

## Phase 6 : filtre équivariant (EqF) contre ESKF

Détails, équations et vérifications : [docs/phase6_eqf.md](docs/phase6_eqf.md).

Le filtre équivariant représente l'erreur de navigation comme une erreur de **groupe** sur les
poses étendues SE₂(3) = (R, v, p), et non comme des écarts additifs. Trois symétries sont
implémentées (`drone/equivariant.py`) et comparées à l'ESKF **sur exactement les mêmes
mesures** (`python comparaison_eqf.py`, 16 vols simulés de 30 s) :

- **initialisation nominale** : les quatre filtres sont équivalents (attitude 0,64 à 0,68°) ;
- **alignement en mouvement sans compas, erreur de cap initiale de 90°** : vols convergés sous 2°
  sur 16 : **EqF à erreur gauche 15**, ESKF 12, EqF « TG » 11, EqF à erreur droite 3.

Le choix de la symétrie compte plus que le fait d'être équivariant : avec une mesure GPS,
l'erreur à gauche rend la mesure invariante et met les biais dans le même repère que l'erreur.

![alignement](results/eqf/alignement.png)

## Suite

Voir [docs/feuille_de_route.md](docs/feuille_de_route.md).
