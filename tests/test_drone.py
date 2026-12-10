"""Tests : python -m pytest -q"""
import numpy as np
import pytest

from drone import CascadeController, QuadParams, Quadrotor, simulate
from drone.mixer import Mixer
from drone.rotations import euler_to_quat, quat_to_euler, quat_to_rot, rot_to_quat
from drone.simulator import metrics
from drone.trajectory import Figure8, Hover, MinJerk, Sequence

P = QuadParams()


# --- rotations ---
@pytest.mark.parametrize("e", [(0.1, -0.2, 0.3), (0.0, 0.0, 3.0), (-1.0, 0.5, -2.0)])
def test_euler_quat_aller_retour(e):
    q = euler_to_quat(*e)
    assert np.allclose(quat_to_euler(q), e)
    R = quat_to_rot(q)
    assert np.allclose(R @ R.T, np.eye(3))
    assert np.allclose(quat_to_rot(rot_to_quat(R)), R)


# --- modèle physique ---
def test_vol_stationnaire_equilibre():
    quad = Quadrotor(P)
    x = quad.initial_state((0, 0, 1.0))
    for _ in range(1000):
        x = quad.step(x, np.full(4, P.hover_speed), 1e-3)
    assert np.allclose(x[:3], [0, 0, 1.0], atol=1e-9)


def test_chute_libre():
    quad = Quadrotor(QuadParams(kd=0.0, w_min=0.0), ground=False)
    x = quad.initial_state((0, 0, 10.0), motors="off")
    for _ in range(1000):
        x = quad.step(x, np.zeros(4), 1e-3)
    assert x[2] == pytest.approx(10.0 - 0.5 * P.g * 1.0**2, abs=1e-6)


def test_sol_bloque_la_chute():
    quad = Quadrotor(P)
    x = quad.initial_state(motors="off")
    for _ in range(500):
        x = quad.step(x, np.zeros(4), 1e-3)
    assert x[2] == 0.0


def test_conservation_moment_cinetique_sans_couple():
    """Sans couple, ‖J ω‖ est conservé (rotation libre)."""
    quad = Quadrotor(QuadParams(kd=0.0), ground=False)
    x = quad.initial_state((0, 0, 100.0))
    x[10:13] = [1.0, -0.5, 2.0]
    L0 = np.linalg.norm(quat_to_rot(x[6:10]) @ P.J @ x[10:13])
    for _ in range(2000):
        x = quad.step(x, np.full(4, P.hover_speed), 1e-3)
    L1 = np.linalg.norm(quat_to_rot(x[6:10]) @ P.J @ x[10:13])
    assert L1 == pytest.approx(L0, rel=1e-6)


# --- mixeur ---
def test_mixeur_inverse_allocation():
    mix = Mixer(P)
    T, tau = 12.0, np.array([0.1, -0.05, 0.01])
    w = mix(T, tau)
    assert np.allclose(P.allocation @ (P.kf * w**2), [T, *tau])


def test_mixeur_garde_roulis_si_saturation():
    """Lacet impossible : le mixeur le réduit mais garde le couple de roulis demandé."""
    mix = Mixer(P)
    T, tau = 4 * P.f_max * 0.5, np.array([0.3, 0.0, 5.0])
    u = P.allocation @ (P.kf * mix(T, tau) ** 2)
    assert u[1] == pytest.approx(0.3, rel=1e-6)
    assert 0 < u[3] < 5.0


# --- boucle fermée ---
def test_decollage():
    quad = Quadrotor(P)
    log = simulate(quad, CascadeController(P), MinJerk([0, 0, 0], [0, 0, 1.5], 0.5, 3.0), 6,
                   x0=quad.initial_state(motors="off"))
    assert np.linalg.norm(log["p"][-1] - [0, 0, 1.5]) < 0.01


def test_echelon_avec_lacet():
    quad = Quadrotor(P)
    traj = Sequence([(0, Hover([0, 0, 1.5])), (0.5, Hover([2, 1, 2], np.radians(45)))])
    log = simulate(quad, CascadeController(P), traj, 8, x0=quad.initial_state((0, 0, 1.5)))
    assert np.linalg.norm(log["p"][-1] - [2, 1, 2]) < 0.03
    assert np.degrees(log["euler"][-1, 2]) == pytest.approx(45, abs=1)


def test_rejet_du_vent():
    quad = Quadrotor(P)
    log = simulate(quad, CascadeController(P), Hover([0, 0, 1.5]), 10, x0=quad.initial_state((0, 0, 1.5)),
                   f_ext=lambda t: np.array([2.0, -1.0, 0.0]))
    assert np.linalg.norm(log["p"][-1] - [0, 0, 1.5]) < 0.05   # l'intégrale compense le vent constant


def test_suivi_du_huit():
    quad = Quadrotor(P)
    log = simulate(quad, CascadeController(P), Figure8([0, 0, 1.5], period=8.0), 12,
                   x0=quad.initial_state((0, 0, 1.5)))
    assert metrics(log, 3)["erreur_max_m"] < 0.10
