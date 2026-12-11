# Phase 6 : filtre équivariant (EqF) contre ESKF

L'ESKF de la phase 2 représente l'erreur d'attitude sur SO(3), mais traite la position, la
vitesse et les biais comme des vecteurs indépendants de cette rotation. Le **filtre
équivariant** (EqF) exploite les symétries du système : l'erreur de navigation est une erreur
de **groupe**, sur les poses étendues SE₂(3) = (R, v, p). La question de cette phase : quel
gain apporte cette représentation, et quel est l'effet du **choix de la symétrie** ?

Code : `drone/equivariant.py` ; banc d'essai : `python comparaison_eqf.py` ; tests :
`tests/test_equivariant.py`.

Références : van Goor, Hamel, Mahony, *Equivariant Filter (EqF)*, IEEE TAC 2023 ;
Fornasier et al., *Equivariant filter design for inertial navigation systems with input
measurement biases*, ICRA 2022 ; Fornasier et al., *Equivariant symmetries for inertial
navigation systems*, arXiv:2309.03765 ; Cellier-Devaux et Grimaud Salmon, *Equivariant filter:
navigation on the rotating round-Earth model using a left-error state*, GSI 2025.

## 1. Le modèle sur SE₂(3)

Même modèle que l'ESKF (IMU biaisée, GPS position + vitesse, baromètre, compas) :

```
Ṙ = R (ω_m − b_ω)^      v̇ = R (a_m − b_a) + g      ṗ = v
```

Avec T = (R, v, p) ∈ SE₂(3), cela s'écrit `Ṫ = T (W − B + N) + (G − N) T`, où W contient
les mesures de l'IMU, B les biais, G la gravité et N la matrice qui produit ṗ = v.

Propriété clé : sans biais, l'erreur E = T T̂⁻¹ (ou η = T̂⁻¹ T) évolue **indépendamment de
l'état**. Sa linéarisation est exacte, sans dépendance à l'erreur, contrairement à l'EKF.

## 2. Trois symétries, trois filtres

Dans tous les cas, l'estimé suit le modèle (le relèvement équivariant redonne la dynamique) :
**la prédiction de l'état est identique à celle de l'ESKF**. Seules changent la géométrie de
l'erreur, sa covariance et la façon d'appliquer une correction.

| Filtre | Groupe et action | Erreur de navigation | Erreur de biais | Dimension |
|---|---|---|---|---|
| ESKF | (SO(3) × ℝ¹², additif) | δp, δv additifs, δθ local | b − b̂ (corps) | 15 |
| **EqF-DP** | SE₂(3) × ℝ⁶, T ↦ T C | E = T T̂⁻¹ (monde) | b − b̂ (corps) | 15 |
| **EqF-TG** | SE₂(3) ⋉ se₂(3) (fibré tangent) | E = T T̂⁻¹ (monde) | β = Ad_T̂ (b − b̂) (monde) | 18 (biais virtuel b_ν) |
| **EqF-G** | SE₂(3) × ℝ⁶, T ↦ C⁻¹ T | η = T̂⁻¹ T (corps) | b − b̂ (corps) | 15 |

Dynamique linéarisée de l'erreur (dérivée à la main, vérifiée numériquement) :

```
EqF-DP : ε̇ = A₀ ε − Ad_T̂ b̃ − Ad_T̂ n                 A₀ : φ̇ = 0, ε̇_v = [g]× φ, ε̇_p = ε_v
EqF-TG : ε̇ = A₀ ε − β − Ad_T̂ n,   β̇ = ad_M β + Ad_T̂ n_b     (M = Ṫ̂ T̂⁻¹)
EqF-G  : ξ̇ = −ad_(ω̂, â, 0) ξ + (0, 0, ξ_v) − b̃ − n
```

Correction : `T̂ ← exp(δ^) T̂` (DP, TG) ou `T̂ ← T̂ exp(δ^)` (G), et pour TG
`b̂ ← b̂ + Ad_T̂⁻¹ δβ`.

**Mesures.** Avec l'erreur à droite, l'innovation GPS dépend de l'estimé :
`y − p̂ ≈ −[p̂]× φ + ε_p`. Avec l'erreur à gauche, `y − p̂ ≈ R̂ ξ_p` : la position ne dépend
plus de l'erreur d'attitude, la mesure est « invariante ». C'est la raison de la variante G.

## 3. Vérifications (`tests/test_equivariant.py`, 11 tests)

- exp, log, Ad, ad de SE₂(3) contre `scipy.linalg.expm` et la définition matricielle (10⁻¹⁰) ;
- **la matrice A prédit l'erreur exacte** : partant d'une petite erreur ε₀, on propage pendant
  0,5 s un état vrai et un estimé avec les mêmes mesures d'IMU, et on compare à Φ ε₀. Écart
  de 0,1 à 0,3 % ; avec une matrice A volontairement faussée (signe d'un bloc, terme de biais
  divisé par 2), l'écart monte à 18–290 % : le test discrimine ;
- jacobiennes de mesure par différences finies ;
- estimation du biais du gyromètre (0,2 °/s près) et vol du huit en boucle fermée avec l'EqF.

## 4. Banc d'essai commun (`comparaison_eqf.py`)

16 vols simulés (stationnaire 3 s puis huit de 4 m × 2 m, 30 s), avec des biais d'IMU tirés
au hasard. **Les quatre filtres reçoivent exactement les mêmes mesures et la même erreur
initiale** ; la covariance initiale est la même, exprimée dans les coordonnées de chacun.
Le NEES (cohérence : 1 = le filtre connaît bien sa propre incertitude) est calculé sur les
mêmes 15 erreurs physiques pour tous.

### Cas A : initialisation nominale, avec compas

| Filtre | Attitude RMS | Position RMS | NEES / dim |
|---|---|---|---|
| ESKF | 0,66° | 8,6 cm | 0,77 |
| EqF-DP | 0,64° | 8,6 cm | 0,76 |
| EqF-TG | 0,68° | 9,6 cm | 1,05 |
| EqF-G | 0,66° | 8,7 cm | 0,77 |

Quand l'erreur est petite, **les quatre filtres sont équivalents** : la représentation de
l'erreur ne compte qu'au second ordre.

![nominal](../results/eqf/nominal.png)

### Cas B : alignement en mouvement, sans compas, grande erreur de cap

GPS + baromètre seulement : le cap n'est observable que lorsque le drone accélère. Erreur de
cap initiale de 30° à 170° (covariance initiale de cap : 90°). Nombre de vols (sur 16) dont
l'erreur d'attitude finale est sous 2°, et erreur finale médiane :

| Cap initial | ESKF | EqF-DP | EqF-TG | **EqF-G** |
|---|---|---|---|---|
| 30° | 16 — 0,80° | 15 — 0,76° | 16 — 0,89° | **16 — 0,74°** |
| 60° | 15 — 0,92° | 11 — 1,51° | 13 — 0,80° | **15 — 0,82°** |
| 90° | 12 — 1,11° | 3 — 3,62° | 11 — 1,40° | **15 — 0,91°** |
| 135° | 3 — 3,83° | 2 — 8,27° | 2 — 8,21° | **6 — 2,44°** |
| 170° | 2 — 4,58° | 0 — 14,9° | 0 — 12,5° | **4 — 4,92°** |

![alignement](../results/eqf/alignement.png)

## 5. Ce que l'on en retient

1. **Le choix de la symétrie compte plus que le fait d'être « équivariant ».** Avec les
   mêmes mesures, EqF-DP (erreur à droite, biais dans le repère corps) est le **pire** des
   quatre pour les grands caps : son erreur de biais entre dans l'erreur de navigation par
   `Ad_T̂`, une linéarisation qui n'est valable que si l'erreur de rotation est petite.
2. **L'erreur à gauche (EqF-G) est la mieux adaptée à ce capteur** : la mesure GPS y est
   invariante et les biais de l'IMU vivent dans le même repère (corps) que l'erreur. C'est le
   meilleur filtre à 90° (15/16 contre 12/16 pour l'ESKF) et à 135° (6/16 contre 3/16).
3. **La symétrie TG** corrige le défaut de DP (biais transporté dans le repère monde) et fait
   presque jeu égal avec l'ESKF jusqu'à 90°, mais avec une mesure de position « à droite » elle
   reste derrière EqF-G.
4. **Limites honnêtes** : au-delà de 135°, aucun filtre ne converge de façon fiable en 30 s ;
   le NEES moyen est tiré vers le haut par les vols non convergés ; la terre est plate et sans
   rotation ; les données sont simulées ; un seul réglage de bruit, identique pour tous.

Pistes : symétrie TG avec erreur à gauche, réinitialisation de la covariance après correction
(« reset »), modèle de terre ronde en rotation (Cellier-Devaux et Grimaud Salmon 2025),
données réelles d'IMU et de GNSS.
