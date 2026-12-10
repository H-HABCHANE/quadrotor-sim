"""Tests de la phase 2 : capteurs et estimation."""
from dataclasses import replace

import numpy as np

from drone import CascadeController, QuadParams, Quadrotor, simulate
from drone.estimation import ESKF, Mahony
from drone.rotations import euler_to_quat, quat_to_euler, quat_to_rot
from drone.sensors import GPS, MOCAP, Sensors
from drone.trajectory import Figure8, Hover

P = QuadParams()


def test_accelerometre_au_repos_voit_g_vers_le_haut():
    cfg = replace(GPS, acc_noise=0.0, acc_bias0=0.0, acc_bias_walk=0.0)
    quad = Quadrotor(P)
    x = quad.initial_state((0, 0, 1.0))
    m = Sensors(cfg).read(0.0, 0.002, x, np.zeros(3))
    assert np.allclose(m["acc"], [0, 0, P.g])


def test_frequences_des_capteurs():
    s, x = Sensors(GPS), Quadrotor(P).initial_state()
    counts = {"pos": 0, "baro": 0, "yaw": 0}
    for k in range(500):                        # 1 s à 500 Hz
        m = s.read(k * 0.002, 0.002, x, np.zeros(3))
        for key in counts:
            counts[key] += key in m
    assert counts == {"pos": 10, "baro": 50, "yaw": 50}


def test_mahony_retrouve_l_inclinaison():
    qt = euler_to_quat(np.radians(10), np.radians(-5), 0.0)
    acc = quat_to_rot(qt).T @ [0, 0, P.g]
    f = Mahony()
    for _ in range(20000):                      # 40 s : l'intégrale de biais converge lentement (Kp/Ki = 10 s)
        f.step({"acc": acc, "gyro": np.zeros(3), "yaw": 0.0}, 0.002)
    assert np.allclose(np.degrees(quat_to_euler(f.q)), [10, -5, 0], atol=0.3)


def test_eskf_estime_le_biais_du_gyro():
    quad = Quadrotor(P)
    sensors = Sensors(GPS, seed=3)
    log = simulate(quad, CascadeController(P), Hover([0, 0, 1.5]), 15, x0=quad.initial_state((0, 0, 1.5)),
                   sensors=sensors, estimator=(ekf := ESKF(GPS, p0=[0, 0, 1.5])))
    assert np.allclose(ekf.bg, sensors.b_g, atol=0.004)        # ~0,2 °/s
    assert np.linalg.norm(log["p"][-1] - [0, 0, 1.5]) < 0.3


def test_vol_en_boucle_fermee_avec_mocap():
    quad = Quadrotor(P)
    log = simulate(quad, CascadeController(P), Figure8([0, 0, 1.5], period=8.0), 12,
                   x0=quad.initial_state((0, 0, 1.5)), sensors=Sensors(MOCAP, seed=1),
                   estimator=ESKF(MOCAP, p0=[0, 0, 1.5]))
    err = np.linalg.norm(log["p"] - log["p_ref"], axis=1)[log["t"] > 3]
    assert err.max() < 0.12


def test_robuste_a_un_drone_plus_lourd_et_un_moteur_faible():
    vrai = replace(P, m=1.2, motor_eff=np.array([1.0, 1.0, 0.85, 1.0]))
    quad = Quadrotor(vrai)
    log = simulate(quad, CascadeController(P), Hover([0, 0, 1.5]), 8, x0=quad.initial_state((0, 0, 1.5)))
    assert np.linalg.norm(log["p"][-1] - [0, 0, 1.5]) < 0.05
