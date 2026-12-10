# Feuille de route

## Phase 1 — Simulateur (fait)
- [x] Modèle physique 6 DDL avec quaternions, moteurs du 1er ordre, traînée, sol
- [x] Commande en cascade (position, vitesse, attitude, vitesse angulaire) + mixeur avec priorités
- [x] Trajectoires lisses : décollage, huit, mission par points de passage
- [x] Perturbation (vent), métriques, graphes, animation 3D, tests automatiques

## Phase 2 — Réalisme : le drone ne connaît pas son état exact (fait)
Détails : [phase2_estimation.md](phase2_estimation.md)
- [x] Capteurs simulés : IMU avec bruit et biais qui dérivent, baromètre, boussole, GPS ou capture de mouvement
- [x] Filtre complémentaire de Mahony (attitude)
- [x] ESKF 15 états (position, vitesse, attitude, biais IMU), utilisé en boucle fermée
- [x] Robustesse : 2 × 40 vols de Monte-Carlo avec erreurs de modèle, tous réussis
- [ ] Plus tard : retard du GPS, vibrations, comparaison avec un régulateur LQR ou une commande géométrique

## Phase 3 — Simulation avec le vrai logiciel de vol (fait)
Détails : [phase3_px4.md](phase3_px4.md)
- [x] PX4 v1.18 SITL + Gazebo Harmonic dans Docker (Ubuntu 24.04), sans rien installer sur le PC
- [x] `px4/offboard.py` : connexion MAVLink, décollage, trajectoires en offboard, atterrissage, comparaison
- [x] Vols stationnaire, huit et carré réussis ; l'anticipation divise l'erreur de PX4 par 6
- [ ] Aligner notre modèle sur le x500 (masse, inertie, poussée) et comparer à paramètres égaux
- [ ] Régler les gains de PX4 (MPC_XY_P, MPC_XY_VEL_P_ACC…) et mesurer le gain
- [ ] Option : ROS 2 si tu vises la robotique

## Phase 4 — Drone réel
Voir [materiel.md](materiel.md). Deux options, à choisir selon le but :
- **A. Code embarqué** : micro-drone open source (Crazyflie), sur lequel tu écris ton propre
  contrôleur en C. Sans danger en intérieur.
- **B. Drone complet** : châssis de 450 mm + contrôleur de vol PX4, piloté par ton code de
  la phase 3.

## Phase 5 — Valoriser le projet
- Dépôt GitHub public avec ce README, les GIF et une courte vidéo du vol réel.
- Une page « résultats » : comparaison simulation / vol réel sur la même trajectoire.
- Une ligne sur le CV : « Conception d'un simulateur de quadricoptère et d'une commande en
  cascade (Python), validation sur PX4/Gazebo puis en vol réel. »
