"""Tests du filtre équivariant (EqF) : géométrie de SE₂(3), linéarisation de l'erreur, vol."""
from dataclasses import replace

import numpy as np
import pytest
from scipy.linalg import expm

from drone import CascadeController, QuadParams, Quadrotor, simulate
from drone.equivariant import EqF, se23_Ad, se23_ad, se23_exp, se23_hat, se23_log, se23_matrix
from drone.estimation import quat_exp
from drone.rotations import quat_mul
from drone.sensors import GPS, MOCAP, Sensors
from drone.trajectory import Figure8, Hover

P = QuadParams()
rng = np.random.default_rng(0)


def test_exp_log_adjoint_de_se23():
    for _ in range(20):
        x, y = rng.normal(size=9), rng.normal(size=9)
        R, v, p = se23_exp(x)
        T = se23_matrix(R, v, p)
        assert np.allclose(T, expm(se23_hat(x)), atol=1e-10)
        assert np.allclose(se23_hat(se23_Ad(R, v, p) @ y), T @ se23_hat(y) @ np.linalg.inv(T), atol=1e-10)
        X, Y = se23_hat(x), se23_hat(y)
        assert np.allclose(se23_hat(se23_ad(x) @ y), X @ Y - Y @ X, atol=1e-12)
    x = rng.normal(size=9) * 0.5
    assert np.allclose(se23_log(*se23_exp(x)), x, atol=1e-10)


def _compose(f, x):
    """État vrai (q, v, p) à l'erreur x ∈ se₂(3) de l'estimé f, selon la convention du filtre."""
    RE, vE, pE = se23_exp(x)
    if f.sym == "G":
        R = f.R
        return quat_mul(f.q, quat_exp(x[0:3])), f.v + R @ vE, f.p + R @ pE
    return quat_mul(quat_exp(x[0:3]), f.q), RE @ f.v + vE, RE @ f.p + pE


def _imu(k):
    """Entrées d'IMU variées (rotation et accélération) pour exciter tous les couplages."""
    t = k * 0.002
    return (np.array([0.3 * np.sin(t), 2.0 + np.cos(2 * t), 9.81 + 0.5 * np.sin(3 * t)]),
            np.array([0.4 * np.cos(t), -0.3, 0.5 * np.sin(2 * t)]))


@pytest.mark.parametrize("sym", ["DP", "G", "TG"])
def test_la_matrice_A_predit_l_erreur_exacte(sym):
    """Sans bruit, une petite erreur initiale ε₀ évolue comme Φ ε₀ (au second ordre près)."""
    cfg = replace(GPS, gyro_noise=0, acc_noise=0, gyro_bias_walk=0, acc_bias_walk=0)
    est = EqF(cfg, p0=[3.0, -2.0, 1.5], symetrie=sym, nu_noise=0, nu_bias_walk=0)
    est.v = np.array([1.0, 0.5, -0.2])
    est.q = quat_exp(np.array([0.2, -0.1, 0.7]))
    est.bg, est.ba = np.array([0.01, -0.02, 0.015]), np.array([0.05, -0.03, 0.08])
    for scale in (1e-3, 5e-4):
        e0 = rng.normal(size=est.n) * scale
        if sym == "TG":
            # le biais virtuel vrai est nul : β_ν est fixé par (b̃_ω, b̃_a) et b̂_ν = 0
            bt = np.linalg.solve(est.Ad(), e0[9:18]); bt[6:9] = 0
            e0[9:18] = est.Ad() @ bt
        # état vrai : T = exp(ε₀^) T̂ (ou T̂ exp(ξ₀^) pour l'erreur à gauche), b vrai déduit de l'erreur de biais
        vrai = EqF(cfg, p0=est.p, symetrie=sym, nu_noise=0, nu_bias_walk=0)
        vrai.q, vrai.v, vrai.p = _compose(est, e0[0:9])
        if sym in ("DP", "G"):
            vrai.bg, vrai.ba = est.bg + e0[9:12], est.ba + e0[12:15]
        else:
            db = np.linalg.solve(est.Ad(), e0[9:18])
            vrai.bg, vrai.ba = est.bg + db[0:3], est.ba + db[3:6]
        e_assert = est.erreur(vrai.R, vrai.v, vrai.p, vrai.bg, vrai.ba)
        assert np.allclose(e_assert, e0, atol=50 * scale**2)
        f = EqF(cfg, p0=est.p, symetrie=sym, nu_noise=0, nu_bias_walk=0)
        f.q, f.v, f.bg, f.ba = est.q.copy(), est.v.copy(), est.bg.copy(), est.ba.copy()
        Phi = np.eye(est.n)
        for k in range(250):                       # 0,5 s
            acc, gyro = _imu(k)
            f.predict(acc, gyro, 0.002)
            vrai.predict(acc, gyro, 0.002)
            Phi = f.Phi @ Phi
        e1 = f.erreur(vrai.R, vrai.v, vrai.p, vrai.bg, vrai.ba)
        assert np.linalg.norm(e1 - Phi @ e0) < 0.01 * np.linalg.norm(e0)   # A fausse : 18 à 290 %


@pytest.mark.parametrize("sym", ["DP", "G", "TG"])
def test_jacobiennes_de_mesure(sym):
    f = EqF(GPS, p0=[4.0, -3.0, 2.0], symetrie=sym)
    f.v, f.q = np.array([1.0, -2.0, 0.3]), quat_exp(np.array([0.1, 0.2, 1.0]))
    eps = 1e-6
    for i in range(9):
        d = np.zeros(f.n); d[i] = eps
        _, v, p = _compose(f, d[0:9])
        assert np.allclose((p - f.p) / eps, f.H_position()[:, i], atol=1e-5)
        assert np.allclose((v - f.v) / eps, f.H_vitesse()[:, i], atol=1e-5)


@pytest.mark.parametrize("sym", ["DP", "G", "TG"])
def test_eqf_estime_le_biais_du_gyro(sym):
    quad = Quadrotor(P)
    sensors = Sensors(GPS, seed=3)
    f = EqF(GPS, p0=[0, 0, 1.5], symetrie=sym)
    log = simulate(quad, CascadeController(P), Hover([0, 0, 1.5]), 15, x0=quad.initial_state((0, 0, 1.5)),
                   sensors=sensors, estimator=f)
    assert np.allclose(f.bg, sensors.b_g, atol=0.004)
    assert np.linalg.norm(log["p"][-1] - [0, 0, 1.5]) < 0.3


def test_vol_en_boucle_fermee_avec_eqf():
    quad = Quadrotor(P)
    log = simulate(quad, CascadeController(P), Figure8([0, 0, 1.5], period=8.0), 12,
                   x0=quad.initial_state((0, 0, 1.5)), sensors=Sensors(MOCAP, seed=1),
                   estimator=EqF(MOCAP, p0=[0, 0, 1.5], symetrie="TG"))
    err = np.linalg.norm(log["p"] - log["p_ref"], axis=1)[log["t"] > 3]
    assert err.max() < 0.12
