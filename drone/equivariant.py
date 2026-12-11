"""Filtre équivariant (EqF) pour la navigation inertielle avec biais de l'IMU.

Références : van Goor, Hamel, Mahony, « Equivariant Filter (EqF) », IEEE TAC 2023 ;
Fornasier et al., « Equivariant filter design for inertial navigation systems with input
measurement biases », ICRA 2022 ; Fornasier et al., « Equivariant symmetries for inertial
navigation systems », arXiv:2309.03765.

Système (même modèle que l'ESKF de `estimation.py`) :
    Ṙ = R (ω_m − b_ω)^,   v̇ = R (a_m − b_a) + g,   ṗ = v − R b_ν      (b_ν : biais « virtuel », nul)
Écrit sur le groupe des poses étendues T = (R, v, p) ∈ SE₂(3) :
    Ṫ = T (W − B + N) + (G − N) T

Deux symétries (deux représentations de l'erreur) sont proposées :

- "DP" : groupe produit direct SE₂(3) × ℝ⁶. Erreur de navigation E = T T̂⁻¹ (invariante à droite,
  dans le repère monde), erreur de biais b − b̂ dans le repère corps. État d'erreur à 15 dimensions :
  ε = (φ, ε_v, ε_p, b̃_ω, b̃_a). Équivalent à l'« imperfect IEKF ».
- "G" : même groupe SE₂(3) × ℝ⁶, mais avec l'action T ↦ C⁻¹ T : l'erreur de navigation devient
  η = T̂⁻¹ T (invariante à gauche, repère corps), biais dans le repère corps. Pour une mesure de
  position GNSS (y = T b), l'innovation R̂ᵀ(y − p̂) ne dépend plus de l'estimé : jacobienne constante.
  C'est l'erreur « à gauche » de Cellier-Devaux et Grimaud Salmon (GSI 2025).
- "TG" : groupe produit semi-direct SE₂(3) ⋉ se₂(3) (symétrie du fibré tangent). L'erreur de biais
  est transportée dans le repère monde : β = Ad_T̂ (b − b̂). État d'erreur à 18 dimensions
  (le biais virtuel b_ν est inclus, avec un bruit très faible). La dynamique de l'erreur de
  navigation devient alors ε̇ = A₀ ε − β : elle ne dépend plus de l'estimé.

Dans les deux cas, l'estimé (T̂, b̂) suit exactement le modèle (le « relèvement » équivariant
redonne la dynamique du système) : la prédiction de l'état est identique à celle de l'ESKF.
Ce qui change, c'est la géométrie de l'erreur : sa linéarisation, sa covariance et la façon
dont une correction est appliquée (multiplication à gauche dans le groupe).

Vecteurs de se₂(3) : x = (x_ω, x_a, x_ν) ∈ ℝ⁹ (rotation, vitesse, position).
"""
import numpy as np

from .estimation import quat_exp, skew, wrap
from .rotations import quat_mul, quat_normalize, quat_to_euler, quat_to_rot


# ----------------------------------------------------------------------------- SO(3) / SE₂(3)
def so3_exp(phi):
    a = np.linalg.norm(phi)
    K = skew(phi)
    if a < 1e-9:
        return np.eye(3) + K + 0.5 * K @ K
    return np.eye(3) + np.sin(a) / a * K + (1 - np.cos(a)) / a**2 * K @ K


def so3_log(R):
    c = np.clip((np.trace(R) - 1) / 2, -1.0, 1.0)
    a = np.arccos(c)
    w = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if a < 1e-9:
        return 0.5 * w
    if np.pi - a < 1e-6:                       # rotation d'un demi-tour : axe = vecteur propre
        Bm = (R + np.eye(3)) / 2
        axis = np.sqrt(np.clip(np.diag(Bm), 0, None))
        i = np.argmax(axis)
        axis = Bm[:, i] / np.sqrt(Bm[i, i])
        return a * axis / np.linalg.norm(axis)
    return a / (2 * np.sin(a)) * w


def so3_jl(phi):
    """Jacobienne à gauche de SO(3)."""
    a = np.linalg.norm(phi)
    K = skew(phi)
    if a < 1e-9:
        return np.eye(3) + 0.5 * K
    return np.eye(3) + (1 - np.cos(a)) / a**2 * K + (a - np.sin(a)) / a**3 * K @ K


def se23_exp(x):
    """exp : se₂(3) → SE₂(3), renvoie (R, v, p)."""
    J = so3_jl(x[0:3])
    return so3_exp(x[0:3]), J @ x[3:6], J @ x[6:9]


def se23_log(R, v, p):
    phi = so3_log(R)
    J = so3_jl(phi)
    return np.r_[phi, np.linalg.solve(J, v), np.linalg.solve(J, p)]


def se23_Ad(R, v, p):
    """Adjoint de T = (R, v, p) : Ad_T x = (T x^ T⁻¹)∨."""
    A = np.zeros((9, 9))
    A[0:3, 0:3] = A[3:6, 3:6] = A[6:9, 6:9] = R
    A[3:6, 0:3] = skew(v) @ R
    A[6:9, 0:3] = skew(p) @ R
    return A


def se23_ad(x):
    """ad_x y = [x^, y^]∨."""
    A = np.zeros((9, 9))
    W = skew(x[0:3])
    A[0:3, 0:3] = A[3:6, 3:6] = A[6:9, 6:9] = W
    A[3:6, 0:3] = skew(x[3:6])
    A[6:9, 0:3] = skew(x[6:9])
    return A


def se23_matrix(R, v, p):
    T = np.eye(5)
    T[0:3, 0:3], T[0:3, 3], T[0:3, 4] = R, v, p
    return T


def se23_hat(x):
    X = np.zeros((5, 5))
    X[0:3, 0:3], X[0:3, 3], X[0:3, 4] = skew(x[0:3]), x[3:6], x[6:9]
    return X


# ----------------------------------------------------------------------------- filtre
class EqF:
    """Filtre équivariant, même interface que `ESKF` (step, state, sigma, attributs p, v, q, ba, bg).

    `P0_nav` : covariance initiale (9×9) de (δp, δv, φ) où φ est l'erreur d'attitude dans le repère
    monde. Par défaut : la même incertitude que l'ESKF (0,5 m, 0,1 m/s, 5°).
    """

    def __init__(self, cfg, p0, q0=(1, 0, 0, 0), g=9.81, symetrie="TG", P0_nav=None,
                 nu_noise=1e-3, nu_bias0=1e-3, nu_bias_walk=1e-4):
        assert symetrie in ("DP", "G", "TG")
        self.cfg, self.sym = cfg, symetrie
        self.gvec = np.array([0.0, 0.0, -g])
        self.p, self.v = np.array(p0, float), np.zeros(3)
        self.q = np.array(q0, float)
        self.bg, self.ba, self.bn = np.zeros(3), np.zeros(3), np.zeros(3)
        self.nu_noise, self.nu_bias_walk = nu_noise, nu_bias_walk
        self.n = 18 if symetrie == "TG" else 15
        if P0_nav is None:
            P0_nav = np.diag(np.r_[np.full(3, 0.5**2), np.full(3, 0.1**2), np.full(3, np.radians(5)**2)])
        Pb = np.diag(np.r_[np.full(3, (1.5 * cfg.gyro_bias0)**2), np.full(3, (1.5 * cfg.acc_bias0)**2),
                           np.full(3, nu_bias0**2)])
        self._Pb = Pb
        self.P = self._P_depuis_navigation(P0_nav, Pb)

    # --- outils ---
    @property
    def R(self):
        return quat_to_rot(self.q)

    def Ad(self):
        return se23_Ad(self.R, self.v, self.p)

    def _P_depuis_navigation(self, P_nav, Pb):
        """Passe d'une covariance en (δp, δv, φ) + biais corps vers les coordonnées d'erreur du filtre."""
        J = np.zeros((9, 9))
        if self.sym == "G":
            # T = T̂ exp(ξ^) : ξ_φ = R̂ᵀ φ, ξ_v = R̂ᵀ δv, ξ_p = R̂ᵀ δp
            Rt = self.R.T
            J[0:3, 6:9], J[3:6, 3:6], J[6:9, 0:3] = Rt, Rt, Rt
        else:
            # ε_φ = φ, ε_v = δv + [v̂]× φ, ε_p = δp + [p̂]× φ   (au premier ordre, T = exp(ε^) T̂)
            J[0:3, 6:9] = np.eye(3)
            J[3:6, 3:6], J[3:6, 6:9] = np.eye(3), skew(self.v)
            J[6:9, 0:3], J[6:9, 6:9] = np.eye(3), skew(self.p)
        P = np.zeros((self.n, self.n))
        P[0:9, 0:9] = J @ P_nav @ J.T
        if self.sym in ("DP", "G"):
            P[9:15, 9:15] = Pb[0:6, 0:6]
        else:
            A = self.Ad()
            P[9:18, 9:18] = A @ Pb @ A.T
        return P

    def erreur_physique(self, R, v, p, bg, ba):
        """Erreur (navigation dans la géométrie du filtre, b̃_ω, b̃_a) et sa covariance 15×15 : NEES comparable."""
        e = self.erreur(R, v, p, bg, ba)
        if self.sym != "TG":
            return e, self.P
        J = np.zeros((15, 18))
        J[0:9, 0:9] = np.eye(9)
        J[9:15, 9:18] = np.linalg.inv(self.Ad())[0:6]
        return J @ e, J @ self.P @ J.T

    def erreur(self, R, v, p, bg, ba):
        """Coordonnées d'erreur exactes du filtre pour un état vrai donné (pour le NEES)."""
        Rh = self.R
        if self.sym == "G":
            eE = se23_log(Rh.T @ R, Rh.T @ (v - self.v), Rh.T @ (p - self.p))
        else:
            RE = R @ Rh.T
            eE = se23_log(RE, v - RE @ self.v, p - RE @ self.p)
        if self.sym in ("DP", "G"):
            return np.r_[eE, bg - self.bg, ba - self.ba]
        return np.r_[eE, self.Ad() @ np.r_[bg - self.bg, ba - self.ba, -self.bn]]

    # --- prédiction ---
    def predict(self, acc, gyro, dt):
        c = self.cfg
        R = self.R
        Ad = se23_Ad(R, self.v, self.p)
        f, w = acc - self.ba, gyro - self.bg
        a = R @ f + self.gvec
        pdot = self.v - R @ self.bn
        # vitesse du groupe exprimée à droite, M = Ṫ̂ T̂⁻¹ (sert à la dynamique de β pour TG)
        Rw = R @ w
        M = np.r_[Rw, a - np.cross(Rw, self.v), pdot - np.cross(Rw, self.p)]

        # matrice A de l'erreur linéarisée : ε̇_E = A₀ ε_E − (terme de biais) − Ad_T̂ n
        n = self.n
        A = np.zeros((n, n))
        if self.sym != "G":
            A[3:6, 0:3] = skew(self.gvec)
            A[6:9, 3:6] = np.eye(3)
        Gn = np.zeros((n, 9 if self.sym == "TG" else 6))          # entrée du bruit de l'IMU
        if self.sym == "G":
            # ξ̇ = −ad_(ω̂, â, 0) ξ + (0, 0, ξ_v) − b̃ − n   (tout dans le repère corps)
            A[0:9, 0:9] = -se23_ad(np.r_[w, f, 0, 0, 0])
            A[6:9, 3:6] += np.eye(3)
            A[0:6, 9:15] = -np.eye(6)
            Gn[0:6, :] = -np.eye(6)
            Qimu = np.diag(np.r_[np.full(3, (2 * c.gyro_noise * dt)**2), np.full(3, (2 * c.acc_noise * dt)**2)])
            Qb = np.diag(np.r_[np.full(3, c.gyro_bias_walk**2 * dt), np.full(3, c.acc_bias_walk**2 * dt)])
            Gb = np.zeros((n, 6)); Gb[9:15, :] = np.eye(6)
        elif self.sym == "DP":
            A[0:9, 9:15] = -Ad[:, 0:6]
            Gn[0:9, :] = -Ad[:, 0:6]
            Qimu = np.diag(np.r_[np.full(3, (2 * c.gyro_noise * dt)**2), np.full(3, (2 * c.acc_noise * dt)**2)])
            Qb = np.diag(np.r_[np.full(3, c.gyro_bias_walk**2 * dt), np.full(3, c.acc_bias_walk**2 * dt)])
            Gb = np.zeros((n, 6)); Gb[9:15, :] = np.eye(6)
        else:
            A[0:9, 9:18] = -np.eye(9)
            A[9:18, 9:18] = se23_ad(M)
            Gn[0:9, :] = -Ad
            Qimu = np.diag(np.r_[np.full(3, (2 * c.gyro_noise * dt)**2), np.full(3, (2 * c.acc_noise * dt)**2),
                                 np.full(3, (self.nu_noise * dt)**2)])
            Qb = np.diag(np.r_[np.full(3, c.gyro_bias_walk**2 * dt), np.full(3, c.acc_bias_walk**2 * dt),
                               np.full(3, self.nu_bias_walk**2 * dt)])
            Gb = np.zeros((n, 9)); Gb[9:18, :] = Ad

        Ad_t = A * dt
        Phi = np.eye(n) + Ad_t + 0.5 * Ad_t @ Ad_t
        self.Phi = Phi
        self.P = Phi @ self.P @ Phi.T + Gn @ Qimu @ Gn.T + Gb @ Qb @ Gb.T

        # estimé : il suit le modèle (identique à la prédiction de l'ESKF)
        self.p = self.p + pdot * dt + 0.5 * a * dt**2
        self.v = self.v + a * dt
        self.q = quat_normalize(quat_mul(self.q, quat_exp(w * dt)))

    # --- correction ---
    def _update(self, y, H, Rm):
        S = H @ self.P @ H.T + Rm
        K = self.P @ H.T @ np.linalg.inv(S)
        d = K @ y
        IKH = np.eye(self.n) - K @ H
        self.P = IKH @ self.P @ IKH.T + K @ Rm @ K.T
        # biais d'abord (la règle TG utilise T̂ avant correction) : b̂⁺ = b̂ + Ad_T̂⁻¹ δβ
        if self.sym in ("DP", "G"):
            self.bg, self.ba = self.bg + d[9:12], self.ba + d[12:15]
        else:
            db = np.linalg.solve(self.Ad(), d[9:18])
            self.bg, self.ba, self.bn = self.bg + db[0:3], self.ba + db[3:6], self.bn + db[6:9]
        RE, vE, pE = se23_exp(d[0:9])
        if self.sym == "G":                # T̂⁺ = T̂ exp(δ^)
            R = self.R
            self.v = self.v + R @ vE
            self.p = self.p + R @ pE
            self.q = quat_normalize(quat_mul(self.q, quat_exp(d[0:3])))
            return
        # T̂⁺ = exp(δ^) T̂  (multiplication à gauche dans le groupe)
        self.v = RE @ self.v + vE
        self.p = RE @ self.p + pE
        self.q = quat_normalize(quat_mul(quat_exp(d[0:3]), self.q))

    def H_position(self):
        H = np.zeros((3, self.n))
        if self.sym == "G":
            H[:, 6:9] = self.R             # y − p̂ = R̂ ξ_p : ne dépend pas de l'erreur d'attitude
        else:
            H[:, 0:3], H[:, 6:9] = -skew(self.p), np.eye(3)
        return H

    def H_vitesse(self):
        H = np.zeros((3, self.n))
        if self.sym == "G":
            H[:, 3:6] = self.R
        else:
            H[:, 0:3], H[:, 3:6] = -skew(self.v), np.eye(3)
        return H

    def _yaw_jacobian(self):
        yaw0, H, eps = quat_to_euler(self.q)[2], np.zeros((1, self.n)), 1e-6
        for i in range(3):
            d = np.zeros(3)
            d[i] = eps
            qd = quat_mul(self.q, quat_exp(d)) if self.sym == "G" else quat_mul(quat_exp(d), self.q)
            H[0, i] = wrap(quat_to_euler(qd)[2] - yaw0) / eps
        return yaw0, H

    def correct(self, meas):
        c = self.cfg
        if "pos" in meas:
            self._update(meas["pos"] - self.p, self.H_position(), np.diag(np.square(c.pos_noise)))
        if "vel" in meas:
            self._update(meas["vel"] - self.v, self.H_vitesse(), np.eye(3) * c.vel_noise**2)
        if "baro" in meas:
            self._update(np.array([meas["baro"] - self.p[2]]), self.H_position()[2:3],
                         np.array([[c.baro_noise**2]]))
        if "yaw" in meas:
            yaw0, H = self._yaw_jacobian()
            self._update(np.array([wrap(meas["yaw"] - yaw0)]), H, np.array([[c.mag_noise**2]]))

    def step(self, meas, dt):
        self.correct(meas)
        x = self.state()
        x[10:13] = meas["gyro"] - self.bg
        self.predict(meas["acc"], meas["gyro"], dt)
        return x

    def state(self):
        x = np.zeros(17)
        x[0:3], x[3:6], x[6:10] = self.p, self.v, self.q
        return x

    def sigma(self):
        """Écarts-types (δp, δv, φ, b_a, b_g) ramenés aux coordonnées de l'ESKF, pour les tracés."""
        J = np.zeros((15, self.n))
        if self.sym == "G":                # δp = R̂ ξ_p, δv = R̂ ξ_v, δθ = ξ_φ
            J[0:3, 6:9], J[3:6, 3:6], J[6:9, 0:3] = self.R, self.R, np.eye(3)
        else:                              # δp = ε_p − [p̂]× φ, δv = ε_v − [v̂]× φ, δθ = R̂ᵀ φ
            J[0:3, 6:9], J[0:3, 0:3] = np.eye(3), -skew(self.p)
            J[3:6, 3:6], J[3:6, 0:3] = np.eye(3), -skew(self.v)
            J[6:9, 0:3] = self.R.T
        if self.sym in ("DP", "G"):
            J[9:12, 12:15], J[12:15, 9:12] = np.eye(3), np.eye(3)
        else:
            Ainv = np.linalg.inv(self.Ad())
            J[9:12, 9:18], J[12:15, 9:18] = Ainv[3:6], Ainv[0:3]
        return np.sqrt(np.diag(J @ self.P @ J.T))
