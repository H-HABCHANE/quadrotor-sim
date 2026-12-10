"""Modèle physique 6 degrés de liberté du quadricoptère.

État x (17 valeurs) : position p (3), vitesse v (3) dans le repère monde,
quaternion q (4), vitesse angulaire ω (3) dans le repère corps, vitesses moteurs Ω (4).

Équations :
    ṗ = v
    m v̇ = R(q) [0, 0, T] - m g e_z - k_d v + F_ext
    q̇ = ½ q ⊗ [0, ω]
    J ω̇ = τ - ω × J ω
    Ω̇ = (Ω_cmd - Ω) / τ_m                      (moteurs du 1er ordre)
avec [T, τ] = A · (k_f Ω²).
"""
import numpy as np

from .rotations import quat_derivative, quat_normalize, quat_to_rot

P, V, Q, W, OM = slice(0, 3), slice(3, 6), slice(6, 10), slice(10, 13), slice(13, 17)


class Quadrotor:
    def __init__(self, params, ground=True):
        self.p = params
        self.ground = ground
        self.J_inv = np.linalg.inv(params.J)
        self.A = params.allocation          # calculée une fois (coûteuse à reconstruire)
        self.gravity = np.array([0.0, 0.0, params.g])

    def initial_state(self, position=(0.0, 0.0, 0.0), q=(1.0, 0.0, 0.0, 0.0), motors="hover"):
        x = np.zeros(17)
        x[P] = position
        x[Q] = q
        x[OM] = self.p.hover_speed if motors == "hover" else 0.0
        return x

    def forces(self, x):
        """Poussée totale T et couples τ produits par les moteurs."""
        u = self.A @ (self.p.kf * self.p.motor_eff * x[OM] ** 2)
        return u[0], u[1:]

    def derivative(self, x, w_cmd, f_ext=np.zeros(3)):
        p = self.p
        v, q, w, Om = x[V], x[Q], x[W], x[OM]
        T, tau = self.forces(x)
        R = quat_to_rot(q)

        dx = np.empty(17)
        dx[P] = v
        dx[V] = (R[:, 2] * T - p.kd * v + f_ext) / p.m - self.gravity
        dx[Q] = quat_derivative(q, w)
        dx[W] = self.J_inv @ (tau - np.cross(w, p.J @ w))
        dx[OM] = (np.clip(w_cmd, p.w_min, p.w_max) - Om) / p.tau_m
        return dx

    def step(self, x, w_cmd, dt, f_ext=np.zeros(3)):
        """Un pas de Runge-Kutta 4, puis normalisation du quaternion et contact sol."""
        k1 = self.derivative(x, w_cmd, f_ext)
        k2 = self.derivative(x + dt / 2 * k1, w_cmd, f_ext)
        k3 = self.derivative(x + dt / 2 * k2, w_cmd, f_ext)
        k4 = self.derivative(x + dt * k3, w_cmd, f_ext)
        x = x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        x[Q] = quat_normalize(x[Q])
        if self.ground and x[2] < 0.0:          # le sol bloque la descente (contact simple)
            x[2] = 0.0
            if x[5] < 0.0:
                x[V] = 0.0
                x[W] = 0.0
        return x
