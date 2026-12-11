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

## Phase 4 — Drone réel : Crazyflie 2.1+ avec notre contrôleur en C
Détails : [phase4_crazyflie.md](phase4_crazyflie.md)
- [x] Contrôleur en C pur (`cascade.c`), identique au Python à la précision float32 près
- [x] Test SIL : le code C vole dans le simulateur avec le modèle du Crazyflie et une copie de son mixeur
- [x] Flow deck simulé (vitesse + hauteur, sans position absolue), robustesse masse/moteurs
- [x] Firmware 2026.08 compilé avec le contrôleur « out of tree » (Docker), paramètres et journaux réglables
- [x] Script de vol `crazyflie/vol.py` (cflib) : décollage, trajectoire, atterrissage, arrêt d'urgence
- [ ] Acheter : Crazyflie 2.1+, Flow deck v2, Crazyradio 2.0 (~350 €)
- [ ] Premiers vols : PID de Bitcraze, puis notre contrôleur ; comparer au simulateur
- [ ] Plus tard : drone de 450 mm avec PX4, piloté par `px4/offboard.py`

## Phase 5 — Valoriser le projet
- [x] Dépôt GitHub public, README en français et en anglais, GIF et graphes
- [x] Fiche projet + préparation d'entretien (pitchs, questions techniques, limites) — hors dépôt, en PDF
- [x] Blocs CV prêts (version longue et courte) et texte de post LinkedIn
- [ ] Description et sujets du dépôt sur GitHub (About), épingler sur le profil
- [ ] Vidéo du premier vol réel et comparaison simulation / vol réel sur la même trajectoire

## Phase 6 — Filtre équivariant (fait)
- [x] EqF sur SE₂(3) avec biais de l'IMU, trois symétries (produit direct à droite, à gauche, fibré tangent « TG »)
- [x] Linéarisation vérifiée numériquement, 11 tests
- [x] Banc d'essai commun avec l'ESKF : Monte-Carlo, alignement en mouvement sans compas
- [ ] Symétrie TG avec erreur à gauche, terre ronde en rotation, données réelles

