"""Capteurs simulés : ce que le contrôleur de vol « voit » réellement.

- IMU (gyromètre + accéléromètre) à la fréquence du contrôleur : bruit blanc + biais qui dérive lentement.
- Baromètre (altitude), boussole (cap), et un capteur de position :
  GPS en extérieur (bruité, 10 Hz) ou capture de mouvement en intérieur (précise, 100 Hz).

L'accéléromètre mesure la force spécifique (accélération sans la gravité) dans le repère corps :
    f = Rᵀ (a + g e_z)      -> au repos, il « voit » +g vers le haut.
"""
from dataclasses import dataclass

import numpy as np

from .rotations import quat_to_euler, quat_to_rot


@dataclass
class SensorConfig:
    gyro_noise: float = 0.005          # écart-type par échantillon [rad/s]
    gyro_bias0: float = 0.02           # biais initial (tiré au hasard) [rad/s] (~1°/s)
    gyro_bias_walk: float = 1e-4       # dérive du biais [rad/s/√s]
    acc_noise: float = 0.05            # [m/s²]
    acc_bias0: float = 0.10            # [m/s²]
    acc_bias_walk: float = 1e-3        # [m/s²/√s]
    baro_rate: float = 50.0            # [Hz]
    baro_noise: float = 0.10           # [m]
    mag_rate: float = 50.0
    mag_noise: float = np.radians(2.0)  # bruit sur le cap [rad]
    pos_rate: float = 10.0
    pos_noise: tuple = (0.3, 0.3, 0.5)  # [m]
    vel_noise: float = 0.10             # [m/s] (None = pas de mesure de vitesse)
    name: str = "gps"


GPS = SensorConfig()
MOCAP = SensorConfig(pos_rate=100.0, pos_noise=(0.005, 0.005, 0.005), vel_noise=None, name="mocap")
# Crazyflie + Flow deck v2 : flux optique (vitesse horizontale) + capteur de distance (hauteur),
# pas de position absolue en xy (elle dérive lentement), boussole peu fiable en intérieur.
FLOW = SensorConfig(gyro_noise=0.01, acc_noise=0.1, pos_rate=100.0, pos_noise=None, vel_noise=0.05,
                    baro_rate=100.0, baro_noise=0.01, mag_noise=0.1, name="flow")


class Sensors:
    def __init__(self, config=GPS, seed=0):
        self.c = config
        self.rng = np.random.default_rng(seed)
        self.b_g = self.rng.uniform(-1, 1, 3) * config.gyro_bias0
        self.b_a = self.rng.uniform(-1, 1, 3) * config.acc_bias0
        self.next = {"baro": 0.0, "mag": 0.0, "pos": 0.0}

    def _due(self, name, t, rate):
        if t + 1e-9 >= self.next[name]:
            self.next[name] += 1.0 / rate
            return True
        return False

    def read(self, t, dt, x, accel_world, g=9.81):
        """Renvoie un dictionnaire des mesures disponibles à l'instant t."""
        c, rng = self.c, self.rng
        self.b_g += rng.normal(0, c.gyro_bias_walk * np.sqrt(dt), 3)
        self.b_a += rng.normal(0, c.acc_bias_walk * np.sqrt(dt), 3)
        R = quat_to_rot(x[6:10])
        meas = {
            "gyro": x[10:13] + self.b_g + rng.normal(0, c.gyro_noise, 3),
            "acc": R.T @ (accel_world + np.array([0, 0, g])) + self.b_a + rng.normal(0, c.acc_noise, 3),
        }
        if self._due("baro", t, c.baro_rate):
            meas["baro"] = x[2] + rng.normal(0, c.baro_noise)
        if self._due("mag", t, c.mag_rate):
            meas["yaw"] = quat_to_euler(x[6:10])[2] + rng.normal(0, c.mag_noise)
        if self._due("pos", t, c.pos_rate):
            if c.pos_noise is not None:       # None = pas de position absolue (flux optique)
                meas["pos"] = x[0:3] + rng.normal(0, 1, 3) * np.array(c.pos_noise)
            if c.vel_noise is not None:
                meas["vel"] = x[3:6] + rng.normal(0, c.vel_noise, 3)
        return meas
