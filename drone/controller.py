"""Commande en cascade, même architecture que les autopilotes PX4 / ArduPilot :

  position --P--> vitesse --PI--> accélération --> (poussée, attitude voulue)
  attitude --P--> vitesse angulaire --PID--> couples --> mixeur --> moteurs

Chaque boucle est plus rapide que celle qui l'entoure (vitesse angulaire ≈ 30 rad/s,
attitude ≈ 10 rad/s, vitesse ≈ 4 rad/s, position ≈ 1 rad/s), ce qui permet de
les régler une par une, de l'intérieur vers l'extérieur.
"""
from dataclasses import dataclass, field

import numpy as np

from .dynamics import P, Q, V, W
from .mixer import Mixer
from .rotations import quat_conj, quat_mul, quat_to_rot, rot_to_quat


def _vec(*a):
    return field(default_factory=lambda: np.array(a, dtype=float))


@dataclass
class Gains:
    kp_pos: np.ndarray = _vec(1.0, 1.0, 1.5)
    kp_vel: np.ndarray = _vec(4.0, 4.0, 4.0)
    ki_vel: np.ndarray = _vec(3.0, 3.0, 2.0)
    i_vel_max: np.ndarray = _vec(5.0, 5.0, 5.0)      # limite du terme intégral [m/s²]
    kp_att: np.ndarray = _vec(10.0, 10.0, 3.0)
    kp_rate: np.ndarray = _vec(30.0, 30.0, 10.0)
    ki_rate: np.ndarray = _vec(10.0, 10.0, 5.0)
    kd_rate: np.ndarray = _vec(0.0, 0.0, 0.0)
    i_rate_max: np.ndarray = _vec(20.0, 20.0, 10.0)  # [rad/s²]
    v_max_xy: float = 5.0          # [m/s]
    v_max_z: float = 3.0           # [m/s]
    tilt_max: float = np.radians(35)
    rate_max: np.ndarray = _vec(3.5, 3.5, 2.0)       # [rad/s]


class CascadeController:
    def __init__(self, params, gains=None, dt=0.002):
        self.p, self.k, self.dt = params, gains or Gains(), dt
        self.mixer = Mixer(params)
        self.reset()

    def reset(self):
        self.i_vel = np.zeros(3)
        self.i_rate = np.zeros(3)
        self.w_prev = None

    # --- boucles externes : position et vitesse -> poussée + attitude voulue ---
    def _position(self, p, v, ref):
        k = self.k
        v_sp = k.kp_pos * (ref.p - p) + ref.v
        n_xy = np.linalg.norm(v_sp[:2])
        if n_xy > k.v_max_xy:
            v_sp[:2] *= k.v_max_xy / n_xy
        v_sp[2] = np.clip(v_sp[2], -k.v_max_z, k.v_max_z)

        e_v = v_sp - v
        self.i_vel = np.clip(self.i_vel + k.ki_vel * e_v * self.dt, -k.i_vel_max, k.i_vel_max)
        a_sp = k.kp_vel * e_v + self.i_vel + ref.a

        F = self.p.m * (a_sp + np.array([0.0, 0.0, self.p.g])) + self.p.kd * v  # force voulue (monde)
        F[2] = max(F[2], 0.1 * self.p.m * self.p.g)
        n_xy = np.linalg.norm(F[:2])
        lim = F[2] * np.tan(k.tilt_max)
        if n_xy > lim:                       # limite d'inclinaison
            F[:2] *= lim / n_xy
        return F, v_sp

    @staticmethod
    def _attitude_from_force(F, yaw):
        z_b = F / np.linalg.norm(F)
        x_c = np.array([np.cos(yaw), np.sin(yaw), 0.0])
        y_b = np.cross(z_b, x_c)
        y_b /= np.linalg.norm(y_b)
        x_b = np.cross(y_b, z_b)
        return rot_to_quat(np.column_stack([x_b, y_b, z_b]))

    # --- boucles internes : attitude et vitesse angulaire -> couples ---
    def _attitude(self, q, q_sp):
        q_err = quat_mul(quat_conj(q), q_sp)
        if q_err[0] < 0:
            q_err = -q_err                   # chemin le plus court
        rate_sp = 2.0 * self.k.kp_att * q_err[1:]
        return np.clip(rate_sp, -self.k.rate_max, self.k.rate_max)

    def _rate(self, w, rate_sp):
        k, J = self.k, self.p.J
        e = rate_sp - w
        self.i_rate = np.clip(self.i_rate + k.ki_rate * e * self.dt, -k.i_rate_max, k.i_rate_max)
        d = np.zeros(3) if self.w_prev is None else -(w - self.w_prev) / self.dt  # D sur la mesure
        self.w_prev = w.copy()
        alpha = k.kp_rate * e + self.i_rate + k.kd_rate * d
        return J @ alpha + np.cross(w, J @ w)

    def update(self, x, ref):
        p, v, q, w = x[P], x[V], x[Q], x[W]
        F, v_sp = self._position(p, v, ref)
        R = quat_to_rot(q)
        T = np.clip(F @ R[:, 2], 0.0, 0.95 * self.p.thrust_max)
        q_sp = self._attitude_from_force(F, ref.yaw)
        rate_sp = self._attitude(q, q_sp)
        tau = self._rate(w, rate_sp)
        w_cmd = self.mixer(T, tau)
        return w_cmd, {"v_sp": v_sp, "q_sp": q_sp, "rate_sp": rate_sp, "T": T, "tau": tau}
