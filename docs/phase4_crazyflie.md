# Phase 4 : vol réel avec un Crazyflie 2.1+ et notre propre contrôleur en C

Le contrôleur en cascade du simulateur est traduit en C et **compilé dans le firmware** du
Crazyflie. Le drone vole alors avec notre code, à 500 Hz, sur son microcontrôleur STM32.

```
crazyflie/app_cascade/src/cascade.c   ← le contrôleur (C pur, sans dépendance)
        │
        ├── testé dans le simulateur Python : crazyflie/sil.py (bibliothèque partagée + ctypes)
        └── compilé dans le firmware      : controller_cascade.c (adaptateur) → cf2.bin
```

## 1. Ce qui est fait sans matériel

| Étape | Résultat |
|---|---|
| Traduction en C (`cascade.c`) | compile sans avertissement (`-Wall -Wextra -Wpedantic`) |
| C comparé au Python sur 2000 états aléatoires | écart relatif max 2·10⁻⁷ (poussée), 2·10⁻⁶ (couples) : précision float32 |
| Modèle du Crazyflie 2.1+ | constantes du firmware 2026.08 : 30,6 g avec Flow deck, poussée max 4 × 0,12 N, poussée/poids 1,6 |
| Mixeur | copie de `powerDistributionForceTorque()` + `powerDistributionCap()` du firmware |
| Vol simulé avec le code C : huit de 1,2 m × 0,6 m à 0,5 m | 4,2 cm RMS (état exact), 4,6 cm (Flow deck simulé + ESKF) |
| Robustesse (masse +10 %, moteur −10 %, moteurs à 50 ms) | 4,2 à 5,2 cm RMS, moteurs ≤ 85 % |
| Firmware complet compilé (Docker `bitcraze/builder`) | `crazyflie/app_cascade/build/cf2.bin` |

Le Flow deck est simulé par la vitesse horizontale (flux optique, 100 Hz) et la hauteur (capteur
de distance) : il n'y a **pas de position absolue**, donc la position xy dérive lentement, comme
sur le vrai drone.

## 2. Liste d'achats

| Article | Rôle | Prix indicatif |
|---|---|---|
| Crazyflie 2.1+ | le drone (27 g, batterie et chargeur USB inclus) | ~240 $ chez Bitcraze, ~216 € HT chez Exp-Tech |
| Flow deck v2 | flux optique + distance : tenir une position en intérieur sans infrastructure | ~55 $ / ~50 € HT |
| Crazyradio 2.0 | clé USB radio entre le PC et le drone | ~43 $ / ~39 € HT |
| Recommandé : batteries de rechange + hélices de rechange | une batterie donne ~7 min de vol ; les hélices cassent | quelques dizaines d'euros |

Total : environ 350 € TTC avec la livraison. Les prix sont à vérifier sur
[store.bitcraze.io](https://store.bitcraze.io) ou chez les revendeurs européens (Exp-Tech, etc.).

## 3. Installation sur le PC (une seule fois)

```bash
# client graphique et outils de Bitcraze (cflib est déjà installé dans jupyter-env)
~/jupyter-env/bin/pip install cfclient

# autoriser l'accès USB à la Crazyradio et au Crazyflie (demande ton mot de passe)
sudo tee /etc/udev/rules.d/99-bitcraze.rules > /dev/null <<'EOF'
SUBSYSTEM=="usb", ATTRS{idVendor}=="1915", ATTRS{idProduct}=="7777", MODE="0664", GROUP="plugdev"
SUBSYSTEM=="usb", ATTRS{idVendor}=="1915", ATTRS{idProduct}=="0101", MODE="0664", GROUP="plugdev"
SUBSYSTEM=="usb", ATTRS{idVendor}=="0483", ATTRS{idProduct}=="5740", MODE="0664", GROUP="plugdev"
EOF
sudo udevadm control --reload-rules && sudo udevadm trigger
```

## 4. Premier vol, étape par étape

> Espace dégagé d'au moins 2 m × 2 m, sol texturé (pas de carrelage uni ni de surface
> brillante : le flux optique a besoin de motifs), bon éclairage, personne à moins de 1 m.

1. **Vérifier le matériel avec le firmware d'origine.** Monte les hélices dans le bon sens (voir
   la notice) et le Flow deck sous le drone. Dans `cfclient`, mets à jour le firmware officiel, puis
   fais un vol stationnaire avec le contrôleur PID de Bitcraze (onglet Flight Control, mode « hover »).
   Si ça ne marche pas, le problème vient du matériel et pas de ton code.
2. **Compiler et flasher notre firmware :**
   ```bash
   ./crazyflie/compiler_firmware.sh
   # Crazyflie éteint : maintenir le bouton ON ~3 s jusqu'au clignotement bleu (mode bootloader)
   ~/jupyter-env/bin/cfloader flash crazyflie/app_cascade/build/cf2.bin stm32-fw
   ```
   Le firmware flashé contient **aussi** les contrôleurs de Bitcraze : on choisit lequel vole
   avec le paramètre `stabilizer.controller` (1 = PID, 6 = le nôtre).
3. **Vol stationnaire avec le PID de Bitcraze, depuis notre script :**
   `python -m crazyflie.vol stationnaire --controleur pid`. Cela valide la radio, l'estimateur et le script.
4. **Vol stationnaire avec notre contrôleur :** `python -m crazyflie.vol stationnaire`.
   Garde la main sur Ctrl+C : les moteurs se coupent immédiatement.
5. **Huit :** `python -m crazyflie.vol huit`, puis le même vol avec `--controleur pid` pour comparer.
6. **Régler en vol si besoin :** dans `cfclient`, onglet Parameters, groupe `cascade`
   (gains, masse). Les variables internes se tracent dans l'onglet Plotter, groupe `cascade`.

## 5. Si ça se passe mal

| Symptôme | Cause probable | Que faire |
|---|---|---|
| Le drone bascule dès le décollage | sens d'une hélice, moteur ou numérotation | revenir à l'étape 1 avec le firmware d'origine |
| Oscillations rapides (bourdonnement) | gains de vitesse angulaire trop forts pour le vrai drone | baisser `cascade.kp_rate_rp` (30 → 20) |
| Oscillations lentes en position | gains de position et de vitesse trop forts, ou flux optique bruité | baisser `kp_vel_xy` (4 → 2.5), vérifier le sol |
| Il descend lentement puis remonte | masse réelle ≠ masse prévue | peser le drone et régler `cascade.mass` |
| Il dérive dans une direction | normal sans position absolue (Flow deck) | dérive de quelques cm par minute ; au-delà, vérifier le sol et l'éclairage |

## 6. Différences entre la simulation et le vrai drone
- Le vrai drone vole avec **l'estimateur de Bitcraze** (filtre de Kalman du firmware), pas avec notre ESKF.
- Les moteurs à balais du Crazyflie perdent de la poussée quand la batterie se vide. Le firmware
  compense, mais l'intégrale verticale fera le reste.
- Le Flow deck ne mesure plus rien au-delà d'environ 4 m de hauteur ou sur un sol sans texture.
