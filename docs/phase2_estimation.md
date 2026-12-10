# Phase 2 : capteurs, estimation d'état, robustesse

En phase 1, le contrôleur lisait l'état exact du simulateur. Un vrai drone ne connaît que
ses mesures : bruitées, biaisées, à des fréquences différentes. La phase 2 ferme la
boucle de façon réaliste :

```
vrai drone ──► capteurs simulés ──► ESKF ──► état estimé ──► contrôleur ──► moteurs ──► vrai drone
```

## 1. Capteurs simulés (`drone/sensors.py`)

| Capteur | Fréquence | Bruit | Défaut supplémentaire |
|---|---|---|---|
| Gyromètre | 500 Hz | 0,005 rad/s | biais jusqu'à ±0,02 rad/s (~1 °/s) qui dérive |
| Accéléromètre | 500 Hz | 0,05 m/s² | biais jusqu'à ±0,1 m/s² qui dérive |
| Baromètre | 50 Hz | 10 cm | — |
| Boussole (cap) | 50 Hz | 2° | — |
| GPS (extérieur) | 10 Hz | 30 cm (xy), 50 cm (z), vitesse 10 cm/s | — |
| Capture de mouvement (intérieur) | 100 Hz | 5 mm | pas de vitesse |

Point clé : l'accéléromètre ne mesure **pas** l'accélération mais la force spécifique
`f = Rᵀ(a + g e_z)`. Au repos il mesure +g vers le haut, et en chute libre il mesure 0.

## 2. Estimateurs (`drone/estimation.py`)

### Intégration du gyromètre seul
On intègre `q̇ = ½ q ⊗ ω_mesurée`. Le biais du gyromètre fait dériver l'attitude sans limite.

### Filtre complémentaire de Mahony
On intègre le gyromètre, et on corrige vers la direction de la gravité mesurée par
l'accéléromètre (roulis/tangage) et vers le cap mesuré par la boussole (lacet). Un terme
intégral estime le biais du gyromètre.

- **Limite fondamentale :** il suppose que l'accéléromètre ne voit que la gravité. Dans
  un virage, l'accélération centripète fausse la « verticale » mesurée.
- **Compromis :** un gain fort donne une bonne précision en stationnaire mais une grosse
  erreur en virage, et un gain faible l'inverse.
- **Biais de l'accéléromètre :** il ne peut pas l'estimer. Il reste donc environ 0,5° d'erreur
  de roulis et de tangage, même à l'arrêt.

### ESKF : filtre de Kalman étendu à état d'erreur (15 états)
C'est l'approche de l'EKF2 de PX4. L'état « nominal » (p, v, q, b_a, b_g) est intégré avec
l'IMU. Le filtre de Kalman ne suit que la petite **erreur** sur cet état :
`δx = [δp, δv, δθ, δb_a, δb_g]`. L'erreur reste petite, donc la linéarisation est
excellente, et l'attitude (3 paramètres δθ) n'a aucune singularité.

**Prédiction (500 Hz) :**
```
a = R (f_m − b_a) − g e_z
p ← p + v dt + ½ a dt²      v ← v + a dt      q ← q ⊗ exp((ω_m − b_g) dt)

        δp    δv        δθ               δb_a    δb_g
F = [   I    I·dt       0                 0       0    ]
    [   0     I    −R[f_m − b_a]× dt    −R dt     0    ]
    [   0     0    exp(−[ω]× dt)          0     −I dt  ]
    [   0     0         0                 I       0    ]
    [   0     0         0                 0       I    ]
P ← F P Fᵀ + Q
```

**Correction (à l'arrivée de chaque mesure) :**
```
K = P Hᵀ (H P Hᵀ + R)⁻¹       δx = K (z − h(x))
p, v, b += δp, δv, δb         q ← q ⊗ exp(δθ)
P ← (I − K H) P (I − K H)ᵀ + K R Kᵀ      (forme de Joseph : P reste symétrique positive)
```
Les mesures de position, de vitesse et d'altitude ont un H linéaire. Le cap a un H calculé
par différences finies sur δθ.

**Pourquoi il fait mieux que Mahony :** il sait que l'accéléromètre mesure aussi
l'accélération du drone. Cette accélération est observée indirectement par le GPS, donc
les virages ne le trompent pas. Il estime aussi les biais. Le terme `−R[f]× δθ` relie une
erreur d'attitude à une erreur de vitesse : c'est par là que le GPS corrige l'attitude.

## 3. Robustesse (`robustesse.py`)

Le contrôleur et le filtre utilisent les paramètres **nominaux**. Chaque vol simulé utilise
un drone « réel » tiré au hasard :

| Paramètre | Variation |
|---|---|
| Masse | ±20 % |
| Inertie | ±20 % par axe |
| Coefficient de poussée | ±10 % |
| Un moteur affaibli | jusqu'à −15 % |
| Constante de temps des moteurs | 15 à 40 ms (nominal 20) |
| Traînée | ×0,5 à ×2 |
| Rafale de vent | 1 à 3 N, direction et instant aléatoires |

Un vol est réussi si l'erreur de suivi reste sous 75 cm et l'inclinaison sous 40°.

## 4. Ce que la phase 2 a révélé (et corrigé)

- **Boussole lente :** dans Mahony, la correction de cap n'était appliquée qu'à l'arrivée
  des mesures de la boussole (1 pas sur 25), d'où une correction 25 fois trop faible et un
  cap qui dérivait. Le filtre garde maintenant la dernière mesure de cap.
- **Intégrale verticale trop lente :** avec un drone 20 % plus lourd que prévu, il fallait
  plus de 10 s pour revenir à l'altitude de consigne. Le gain intégral vertical est passé de 1 à 2.

## 5. Pour aller plus loin
- Retard du GPS (~100 ms) : il faut alors un filtre à « horizon retardé », comme dans PX4.
- Erreurs GPS corrélées dans le temps (multitrajets) au lieu d'un bruit blanc.
- Vibrations des moteurs sur l'IMU, et filtrage du gyromètre (filtre passe-bas, filtre coupe-bande).
- Estimation en ligne de la poussée de vol stationnaire (masse réelle).
