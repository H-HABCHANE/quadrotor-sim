"""Estimation d'état à partir des capteurs.

1. `Mahony` : filtre complémentaire d'attitude (gyro + accéléromètre + boussole).
   Simple et léger, mais il suppose que l'accéléromètre ne mesure que la gravité :
   il se trompe dès que le drone accélère (virages).
2. `ESKF` : filtre de Kalman étendu à état d'erreur, 15 états
   [δp, δv, δθ, δb_a, δb_g]. Il intègre l'IMU pour prédire, puis corrige avec la
   position/vitesse (GPS ou capture de mouvement), l'altitude (baro) et le cap (boussole).
   Il estime aussi les biais de l'IMU. C'est l'approche de l'EKF2 de PX4.

Convention d'erreur d'attitude locale : q_vrai = q_estimé ⊗ exp(δθ).
"""
import numpy as np

from .rotations import quat_mul, quat_normalize, quat_to_euler, quat_to_rot

E_Z = np.array([0.0, 0.0, 1.0])


def skew(w):
    return np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])


def quat_exp(theta):
    """Quaternion d'une rotation de vecteur θ (axe × angle)."""
    a = np.linalg.norm(theta)
    if a < 1e-12:
        return quat_normalize(np.array([1.0, *(theta / 2)]))
    return np.array([np.cos(a / 2), *(np.sin(a / 2) * theta / a)])


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class Mahony:
    def __init__(self, q0=(1, 0, 0, 0), kp=1.0, ki=0.1, k_yaw=1.0):
        self.q, self.b = np.array(q0, float), np.zeros(3)
        self.kp, self.ki, self.k_yaw = kp, ki, k_yaw
        self.yaw_meas = None

    def step(self, meas, dt):
        R = quat_to_rot(self.q)
        e = np.cross(meas["acc"] / np.linalg.norm(meas["acc"]), R.T @ E_Z)  # écart de direction de la gravité
        if "yaw" in meas:              # la boussole est plus lente (50 Hz) : on garde sa dernière mesure
            self.yaw_meas = meas["yaw"]
        if self.yaw_meas is not None:
            e += self.k_yaw / self.kp * R.T @ (E_Z * wrap(self.yaw_meas - quat_to_euler(self.q)[2]))
        self.b -= self.ki * e * dt
        w = meas["gyro"] - self.b + self.kp * e
        self.q = quat_normalize(quat_mul(self.q, quat_exp(w * dt)))
        return self.q


class ESKF:
    def __init__(self, cfg, p0, q0=(1, 0, 0, 0), g=9.81):
        self.cfg, self.g = cfg, g
        self.p, self.v = np.array(p0, float), np.zeros(3)
        self.q = np.array(q0, float)
        self.ba, self.bg = np.zeros(3), np.zeros(3)
        self.P = np.diag(np.r_[np.full(3, 0.5**2), np.full(3, 0.1**2), np.full(3, np.radians(5)**2),
                               np.full(3, (1.5 * cfg.acc_bias0)**2), np.full(3, (1.5 * cfg.gyro_bias0)**2)])
        self.w = np.zeros(3)

    # --- prédiction avec l'IMU ---
    def predict(self, acc, gyro, dt):
        c = self.cfg
        R = quat_to_rot(self.q)
        f, w = acc - self.ba, gyro - self.bg
        a = R @ f - self.g * E_Z
        self.p = self.p + self.v * dt + 0.5 * a * dt**2
        self.v = self.v + a * dt
        dq = quat_exp(w * dt)
        self.q = quat_normalize(quat_mul(self.q, dq))

        F = np.eye(15)
        F[0:3, 3:6] = np.eye(3) * dt
        F[3:6, 6:9] = -R @ skew(f) * dt
        F[3:6, 9:12] = -R * dt
        F[6:9, 6:9] = quat_to_rot(dq).T
        F[6:9, 12:15] = -np.eye(3) * dt
        # bruit de processus (gonflé x2 pour couvrir ce que le modèle ignore)
        Q = np.diag(np.r_[np.zeros(3), np.full(3, (2 * c.acc_noise * dt)**2),
                          np.full(3, (2 * c.gyro_noise * dt)**2),
                          np.full(3, c.acc_bias_walk**2 * dt), np.full(3, c.gyro_bias_walk**2 * dt)])
        self.P = F @ self.P @ F.T + Q

    # --- correction générique ---
    def _update(self, y, H, Rm):
        S = H @ self.P @ H.T + Rm
        K = self.P @ H.T @ np.linalg.inv(S)
        dx = K @ y
        IKH = np.eye(15) - K @ H
        self.P = IKH @ self.P @ IKH.T + K @ Rm @ K.T      # forme de Joseph (reste symétrique positive)
        self.p += dx[0:3]
        self.v += dx[3:6]
        self.q = quat_normalize(quat_mul(self.q, quat_exp(dx[6:9])))
        self.ba += dx[9:12]
        self.bg += dx[12:15]

    def _yaw_jacobian(self):
        yaw0, H, eps = quat_to_euler(self.q)[2], np.zeros((1, 15)), 1e-6
        for i in range(3):
            d = np.zeros(3)
            d[i] = eps
            H[0, 6 + i] = wrap(quat_to_euler(quat_mul(self.q, quat_exp(d)))[2] - yaw0) / eps
        return yaw0, H

    def correct(self, meas):
        c = self.cfg
        if "pos" in meas:
            H = np.zeros((3, 15)); H[:, 0:3] = np.eye(3)
            self._update(meas["pos"] - self.p, H, np.diag(np.square(c.pos_noise)))
        if "vel" in meas:
            H = np.zeros((3, 15)); H[:, 3:6] = np.eye(3)
            self._update(meas["vel"] - self.v, H, np.eye(3) * c.vel_noise**2)
        if "baro" in meas:
            H = np.zeros((1, 15)); H[0, 2] = 1.0
            self._update(np.array([meas["baro"] - self.p[2]]), H, np.array([[c.baro_noise**2]]))
        if "yaw" in meas:
            yaw0, H = self._yaw_jacobian()
            self._update(np.array([wrap(meas["yaw"] - yaw0)]), H, np.array([[c.mag_noise**2]]))

    def step(self, meas, dt):
        """Corrige avec les mesures de l'instant t, renvoie l'état estimé, puis prédit t + dt."""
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
        """Écarts-types estimés (incertitude que le filtre s'attribue)."""
        return np.sqrt(np.diag(self.P))


def replay(log, cfg, dt=0.002, p0=None):
    """Rejoue les mesures enregistrées dans ESKF, Mahony et le gyro seul.

    Renvoie les erreurs d'attitude [°] de chaque méthode et l'erreur de position de l'ESKF [m].
    """
    from .rotations import quat_conj
    ekf = ESKF(cfg, p0=log["p"][0] if p0 is None else p0, q0=log["q"][0])
    mah, q_gyro = Mahony(q0=log["q"][0]), log["q"][0].copy()
    err = {"ESKF": [], "Mahony": [], "gyro seul": []}
    pos_err = []

    def angle(qt, qe):
        return np.degrees(2 * np.arccos(min(1.0, abs(quat_mul(quat_conj(qt), qe)[0]))))

    for k, m in enumerate(log["meas"]):
        x = ekf.step(m, dt)
        q_m = mah.step(m, dt)
        q_gyro = quat_normalize(quat_mul(q_gyro, quat_exp(m["gyro"] * dt)))
        qt = log["q"][k]
        err["ESKF"].append(angle(qt, x[6:10]))
        err["Mahony"].append(angle(qt, q_m))
        err["gyro seul"].append(angle(qt, q_gyro))
        pos_err.append(np.linalg.norm(x[0:3] - log["p"][k]))
    return {k: np.array(v) for k, v in err.items()}, np.array(pos_err)
