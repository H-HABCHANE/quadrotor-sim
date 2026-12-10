"""Test logiciel (SIL) du contrôleur C du Crazyflie dans notre simulateur.

Le fichier C exact qui sera flashé (app_cascade/src/cascade.c) est compilé en bibliothèque
partagée et appelé depuis Python. Le mixeur reproduit celui du firmware (mode force/couple).

    python -m crazyflie.sil              # scénarios + comparaison Python / C -> results/crazyflie_sil/
"""
import ctypes
import os
import subprocess
from dataclasses import replace

import numpy as np

from drone import CascadeController, QuadParams
from drone.controller import Gains
from drone.dynamics import P, Q, V, W

ICI = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(ICI, "app_cascade", "src", "cascade.c")
LIB = os.path.join(ICI, "build", "libcascade.so")

# --- Crazyflie 2.1+ (constantes de platform_defaults_cf2.h du firmware 2026.08) ---
THRUST_MAX = 0.12            # N par moteur
THRUST_MIN = 0.0128          # N par moteur (ralenti)
THRUST2TORQUE = 0.0069929    # m
ARM_LENGTH = 0.046           # m, centre -> moteur
W_MAX = 2500.0               # rad/s (choix d'échelle : seule kf·Ω² compte)
CF_MASS = 0.029 + 0.0016     # kg, Crazyflie 2.1+ avec batterie + Flow deck v2
CF_J = np.diag([16.6e-6, 16.6e-6, 29.3e-6])  # kg m² (valeurs utilisées par le firmware)

CF = QuadParams(m=CF_MASS, L=ARM_LENGTH, J=CF_J, kf=THRUST_MAX / W_MAX**2, km_ratio=THRUST2TORQUE,
                tau_m=0.03, w_min=np.sqrt(THRUST_MIN * W_MAX**2 / THRUST_MAX), w_max=W_MAX, kd=0.005)


def cf_gains():
    """Gains du simulateur, avec des limites adaptées à un drone de 30 g (poussée/poids ≈ 1,6)."""
    g = Gains()
    g.v_max_xy, g.v_max_z, g.tilt_max = 1.0, 0.5, np.radians(25)
    return g


# --- pont ctypes vers le code C ---
F3, F4 = ctypes.c_float * 3, ctypes.c_float * 4


class Params(ctypes.Structure):
    _fields_ = [("kp_pos", F3), ("kp_vel", F3), ("ki_vel", F3), ("i_vel_max", F3), ("kp_att", F3),
                ("kp_rate", F3), ("ki_rate", F3), ("kd_rate", F3), ("i_rate_max", F3),
                ("v_max_xy", ctypes.c_float), ("v_max_z", ctypes.c_float), ("tilt_max", ctypes.c_float),
                ("rate_max", F3), ("mass", ctypes.c_float), ("g", ctypes.c_float), ("drag", ctypes.c_float),
                ("J", F3), ("thrust_max", ctypes.c_float)]


class State(ctypes.Structure):
    _fields_ = [("i_vel", F3), ("i_rate", F3), ("w_prev", F3), ("has_prev", ctypes.c_int)]


class Input(ctypes.Structure):
    _fields_ = [("p", F3), ("v", F3), ("q", F4), ("w", F3)]


class Ref(ctypes.Structure):
    _fields_ = [("p", F3), ("v", F3), ("a", F3), ("yaw", ctypes.c_float)]


class Output(ctypes.Structure):
    _fields_ = [("thrust", ctypes.c_float), ("torque", F3), ("rate_sp", F3), ("q_sp", F4)]


def load_lib():
    """Compile cascade.c si besoin (gcc, avertissements stricts) et charge la bibliothèque."""
    if not os.path.exists(LIB) or os.path.getmtime(LIB) < os.path.getmtime(SRC):
        os.makedirs(os.path.dirname(LIB), exist_ok=True)
        subprocess.run(["gcc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-O2", "-fPIC", "-shared",
                        SRC, "-o", LIB, "-lm"], check=True)
    lib = ctypes.CDLL(LIB)
    lib.cascade_update.argtypes = [ctypes.POINTER(Params), ctypes.POINTER(State), ctypes.POINTER(Input),
                                   ctypes.POINTER(Ref), ctypes.c_float, ctypes.POINTER(Output)]
    lib.cascade_default_params.argtypes = [ctypes.POINTER(Params), ctypes.c_float, F3, ctypes.c_float]
    return lib


def cf_mixer(T, tau, p=CF):
    """Copie de powerDistributionForceTorque() + powerDistributionCap() du firmware.

    Moteurs du Crazyflie : m1 avant-droit, m2 arrière-droit, m3 arrière-gauche, m4 avant-gauche.
    Renvoyés dans l'ordre de notre modèle (params.py) : avant-droit, arrière-gauche, avant-gauche, arrière-droit.
    """
    arm = 0.707106781 * p.L
    r, pt, y = 0.25 / arm * tau[0], 0.25 / arm * tau[1], 0.25 * tau[2] / p.km_ratio
    t = 0.25 * T
    f = np.array([t - r - pt - y, t - r + pt + y, t + r + pt - y, t + r - pt + y])
    f = np.maximum(f, 0.0)
    f_max = p.kf * p.w_max**2
    if f.max() > f_max:                       # « capping » : on baisse tous les moteurs d'autant
        f -= f.max() - f_max
    f = np.maximum(f, p.kf * p.w_min**2)       # ralenti
    f_notre_ordre = f[[0, 2, 3, 1]]
    return np.sqrt(f_notre_ordre / p.kf)


class CController:
    """Même interface que drone.CascadeController, mais le calcul est fait par le code C."""

    def __init__(self, params=CF, gains=None, dt=0.002):
        self.lib, self.p, self.dt = load_lib(), params, dt
        g = gains or cf_gains()
        self.P = Params()
        for name in ["kp_pos", "kp_vel", "ki_vel", "i_vel_max", "kp_att", "kp_rate", "ki_rate", "kd_rate",
                     "i_rate_max", "rate_max"]:
            setattr(self.P, name, F3(*getattr(g, name)))
        self.P.v_max_xy, self.P.v_max_z, self.P.tilt_max = g.v_max_xy, g.v_max_z, g.tilt_max
        self.P.mass, self.P.g, self.P.drag = params.m, params.g, params.kd
        self.P.J = F3(*np.diag(params.J))
        self.P.thrust_max = params.thrust_max
        self.S, self.out = State(), Output()

    def compute(self, x, ref):
        inp = Input(F3(*x[P]), F3(*x[V]), F4(*x[Q]), F3(*x[W]))
        r = Ref(F3(*ref.p), F3(*ref.v), F3(*ref.a), ref.yaw)
        self.lib.cascade_update(ctypes.byref(self.P), ctypes.byref(self.S), ctypes.byref(inp),
                                ctypes.byref(r), self.dt, ctypes.byref(self.out))
        return self.out.thrust, np.array(self.out.torque[:])

    def update(self, x, ref):
        T, tau = self.compute(x, ref)
        return cf_mixer(T, tau, self.p), {"T": T, "tau": tau, "q_sp": np.array(self.out.q_sp[:]),
                                          "rate_sp": np.array(self.out.rate_sp[:]), "v_sp": np.zeros(3)}


def comparer_python_c(n=2000, seed=0):
    """Écart max entre le contrôleur Python (float64) et le C (float32) sur des états aléatoires."""
    from drone.rotations import euler_to_quat
    from drone.trajectory import Ref as PyRef
    rng = np.random.default_rng(seed)
    py, c = CascadeController(CF, cf_gains()), CController()
    err_T = err_tau = 0.0
    for _ in range(n):
        x = np.zeros(17)
        x[P], x[V] = rng.normal(0, 0.5, 3), rng.normal(0, 0.5, 3)
        x[Q] = euler_to_quat(*rng.normal(0, 0.3, 3))
        x[W] = rng.normal(0, 1.0, 3)
        ref = PyRef(rng.normal(0, 0.5, 3), rng.normal(0, 0.3, 3), rng.normal(0, 1, 3), rng.uniform(-3, 3))
        _, info = py.update(x, ref)
        T, tau = c.compute(x, ref)
        err_T = max(err_T, abs(T - info["T"]) / CF.m / CF.g)
        err_tau = max(err_tau, np.max(np.abs(tau - info["tau"]) / (np.diag(CF.J) * 30)))
    return err_T, err_tau
