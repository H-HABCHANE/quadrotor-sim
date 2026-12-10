"""Paramètres physiques d'un quadricoptère en X (ordre de grandeur : châssis 450 mm, ~1 kg).

Disposition des moteurs (vue de dessus, x vers l'avant, y vers la gauche) :

          avant (+x)
      M3 (CW)   M1 (CCW)
            \\   /
             \\ /
             / \\
            /   \\
      M2 (CCW)  M4 (CW)

CCW = rotation anti-horaire vue de dessus (vitesse angulaire du rotor selon +z).
"""
from dataclasses import dataclass, field

import numpy as np


@dataclass
class QuadParams:
    m: float = 1.0                    # masse [kg]
    g: float = 9.81                   # gravité [m/s²]
    L: float = 0.225                  # longueur de bras, centre -> moteur [m]
    J: np.ndarray = field(default_factory=lambda: np.diag([0.0095, 0.0095, 0.0186]))  # inertie [kg m²]
    kf: float = 1.0e-5                # poussée d'un moteur : f = kf * Ω² [N/(rad/s)²]
    km_ratio: float = 0.016           # couple de traînée du rotor / poussée [m]
    tau_m: float = 0.02               # constante de temps des moteurs [s]
    w_min: float = 50.0               # vitesse moteur mini (ralenti) [rad/s]
    w_max: float = 900.0              # vitesse moteur maxi [rad/s]
    kd: float = 0.10                  # traînée linéaire du corps [N/(m/s)]
    motor_eff: np.ndarray = field(default_factory=lambda: np.ones(4))  # efficacité de chaque moteur (1 = nominal)

    # position (x, y) et sens de rotation (+1 = CCW) des moteurs M1..M4
    def motor_layout(self):
        d = self.L / np.sqrt(2)
        pos = np.array([[d, -d], [-d, d], [d, d], [-d, -d]])
        spin = np.array([1, 1, -1, -1])
        return pos, spin

    @property
    def allocation(self):
        """Matrice A telle que [T, τx, τy, τz] = A @ [f1, f2, f3, f4] (f = poussées en N)."""
        pos, spin = self.motor_layout()
        return np.vstack([
            np.ones(4),
            pos[:, 1],                 # τx = Σ y_i f_i
            -pos[:, 0],                # τy = -Σ x_i f_i
            -spin * self.km_ratio,     # τz : réaction opposée au sens du rotor
        ])

    @property
    def f_min(self):
        return self.kf * self.w_min ** 2

    @property
    def f_max(self):
        return self.kf * self.w_max ** 2

    @property
    def thrust_max(self):
        return 4 * self.f_max

    @property
    def hover_speed(self):
        return np.sqrt(self.m * self.g / (4 * self.kf))
