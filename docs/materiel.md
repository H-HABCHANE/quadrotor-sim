# Guide matériel (phase 4)

> Les prix sont des ordres de grandeur, à vérifier au moment de l'achat.

## Option A — Micro-drone programmable : Crazyflie 2.x (Bitcraze)
Recommandée pour la partie « code embarqué ».
- Drone de 27 g, firmware open source en C (FreeRTOS, STM32), utilisé en recherche.
- Tu remplaces son contrôleur par le tien (même cascade que `drone/controller.py`, traduite en C)
  et tu compares avec la simulation.
- Vol en intérieur sans danger. Pour la position, il faut une carte d'extension
  (Flow deck : flux optique + capteur de distance).
- Budget indicatif : ~200–350 € avec le Flow deck et une radio Crazyradio.

## Option B — Quadricoptère de 450 mm avec PX4
Recommandée pour un drone complet, proche de l'industrie.

| Élément | Exemple de choix | Rôle |
|---|---|---|
| Châssis | F450 ou équivalent, 450 mm | structure (correspond au modèle simulé) |
| Moteurs | 4 × brushless de classe 2212, ~920 KV | propulsion |
| Hélices | 10 × 4,5 (2 CW + 2 CCW, avec des rechanges) | poussée |
| Variateurs (ESC) | 4 × 20–30 A, protocole DShot | commande des moteurs |
| Contrôleur de vol | carte compatible Pixhawk (Holybro, etc.) avec PX4 | IMU, baro, calcul de la commande |
| GPS + boussole | module compatible PX4 | position en extérieur |
| Batterie | LiPo 3S, 2200–3300 mAh + chargeur à équilibrage | énergie |
| Radio | émetteur + récepteur (ELRS, par exemple) | pilotage manuel et coupure d'urgence |
| Télémétrie / ordinateur de bord | radio de télémétrie, ou Raspberry Pi pour MAVSDK | lien avec ton code |

Budget indicatif : ~350–600 € selon ce que tu as déjà (la radio et le chargeur coûtent cher).

## Étapes de montage et de premier vol
1. Monter **sans les hélices** : câblage, soudures, configuration avec QGroundControl
   (calibration de l'IMU, de la boussole et de la radio, sens de rotation des moteurs = schéma de `params.py`).
2. Mesurer la masse réelle et la poussée d'un moteur (balance de cuisine + support), puis
   mettre à jour `QuadParams` pour que la simulation corresponde au vrai drone.
3. Premier vol en mode stabilisé manuel, en extérieur dégagé, à faible hauteur.
4. Puis les modes automatiques, puis le mode offboard avec ton code (phase 3).

## Sécurité et réglementation
- **Toujours enlever les hélices** quand tu travailles sur le drone branché.
- Configurer un **interrupteur de coupure** (kill switch) sur la radio et les sécurités en cas de
  perte de liaison ou de batterie faible.
- Batteries LiPo : charge surveillée, sac ignifugé, ne jamais utiliser une batterie gonflée.
- En France, l'usage de loisir relève de la « catégorie ouverte ». Au-delà de 250 g (ou avec
  caméra), il faut en général s'enregistrer comme exploitant sur **AlphaTango** et suivre une
  formation en ligne. Il existe aussi des zones interdites (carte Géoportail). Les règles
  évoluent : vérifie sur le site de la DGAC avant de voler. Le Crazyflie (27 g) en intérieur
  évite ces contraintes.
