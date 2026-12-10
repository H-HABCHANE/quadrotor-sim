# Phase 3 : le vrai logiciel de vol PX4, simulé dans Gazebo

Jusqu'ici, tout tournait dans notre propre simulateur. Dans cette phase, le drone est piloté par
**PX4 v1.18**, l'autopilote open source utilisé sur de vrais drones. La physique est simulée
par **Gazebo Harmonic** avec le modèle x500, un quadricoptère de 500 mm.
C'est la SITL (« Software In The Loop ») : le même code que sur la carte de vol, compilé pour le PC.

```
offboard.py (ton code, Python)  ──MAVLink/UDP 14540──►  PX4 (EKF2 + commande)  ◄──►  Gazebo (physique, capteurs)
    trajectoires de drone/trajectory.py                      dans un conteneur Docker Ubuntu 24.04
```

Sur le drone réel, seule la ligne de connexion change : PX4 tourne sur la carte de vol, et
`offboard.py` tourne sur un ordinateur de bord (Raspberry Pi) ou au sol via une radio de télémétrie.

## Pourquoi Docker
PX4 ne prend officiellement en charge que Ubuntu 22.04 et 24.04, alors que le PC est en 26.04.
Le conteneur (`px4/Dockerfile`) contient Ubuntu 24.04, PX4 v1.18.0 et Gazebo, installés par le
script officiel `Tools/setup/ubuntu.sh` et compilés à l'avance. Rien n'est installé sur le système.

```bash
# une seule fois (~30 min selon la connexion ; image de 2,6 Go)
cd px4 && docker build -t projet-drone-px4:v1.18.0 .

# terminal 1 : PX4 + Gazebo
./px4/lancer_px4.sh               # avec la fenêtre 3D
./px4/lancer_px4.sh --headless    # sans fenêtre

# terminal 2 : ton code pilote le drone
python px4/offboard.py huit       # ou : stationnaire, mission
python px4/offboard.py huit --sans-anticipation   # position seule, pour comparer
```

Pour tout supprimer : `docker rmi projet-drone-px4:v1.18.0`.

## Ce que fait `offboard.py`
1. Se connecte à PX4 en MAVLink et attend que l'estimateur de PX4 (EKF2) ait une position valide.
2. Arme le drone et le fait décoller jusqu'à 1,5 m avec la commande de décollage de PX4, puis
   passe en mode **offboard** : PX4 suit alors les consignes envoyées par le PC. La trajectoire
   est relative au point où le drone se trouve à ce moment-là.
3. Envoie à 50 Hz la position, la vitesse et l'accélération voulues, tirées des **mêmes trajectoires**
   que dans notre simulateur. PX4 utilise la vitesse et l'accélération en anticipation,
   comme notre contrôleur.
4. Fait atterrir le drone, enregistre la télémétrie, puis compare le vol PX4 + Gazebo avec notre
   simulateur sur la même trajectoire (`results/px4_<scenario>/comparaison.png`).

Changement de repère : notre monde est (x avant, y gauche, z haut), PX4 utilise NED (Nord, Est, Bas).
`Nord = x`, `Est = −y`, `Bas = −z`, et `lacet_NED = −lacet`.

## Sécurité, à reprendre sur le drone réel
- Si le PC cesse d'envoyer des consignes pendant plus de 0,5 s, PX4 quitte le mode offboard
  (paramètre `COM_OF_LOSS_T`) et applique l'action de secours prévue (`COM_OBL_RC_ACT`).
- Sur le vrai drone : garder la radiocommande en main, avec un interrupteur pour reprendre la main
  en mode manuel et un interrupteur de coupure moteur.

## Résultats et leçons

| Trajectoire | Notre simulateur | PX4 + Gazebo |
|---|---|---|
| Stationnaire | 0 cm | 5,2 cm RMS |
| Huit 4 m × 2 m | 4,7 cm RMS | 25,9 cm RMS |
| Huit, position seule | — | 158 cm RMS |
| Carré de 3 m avec lacet | 2,9 cm RMS | 14,2 cm RMS |

Problèmes rencontrés et corrigés :
- **Image Docker qui ne finissait jamais :** avec `make px4_sitl gz_x500`, PX4 démarre même avec
  `DONT_RUN=1`. Le Dockerfile compile seulement (`make px4_sitl`).
- **MAVSDK 4 :** la nouvelle API est différente. Le projet utilise `mavsdk-grpc`, qui garde l'API classique.
- **Décollage en offboard depuis le sol :** les sécurités de PX4 (détection d'atterrissage, montée
  progressive) retardaient le décollage d'environ 3 s, ce qui faussait la comparaison. Le décollage
  est maintenant confié à PX4, et l'offboard commence en vol stationnaire.
- **Origine du repère :** PX4 garde son origine depuis son démarrage. Après un premier vol, le drone
  repart donc d'ailleurs (2,7 m d'erreur au début de la mission). Les trajectoires sont désormais
  relatives à la position du drone au début du vol offboard.
