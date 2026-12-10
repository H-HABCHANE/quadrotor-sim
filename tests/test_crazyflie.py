"""Tests de la phase 4 : le contrôleur C (celui qui est flashé) dans le simulateur."""
from dataclasses import replace

import numpy as np
import pytest

from drone import Quadrotor, simulate
from drone.estimation import ESKF
from drone.sensors import FLOW, Sensors
from drone.trajectory import Figure8, MinJerk, Sequence
from crazyflie.sil import CF, CController, cf_mixer, comparer_python_c

H = 0.5
TRAJ = Sequence([(0, MinJerk([0, 0, 0], [0, 0, H], 0.5, 2.0)),
                 (3, Figure8([0, 0, H], ax=0.6, ay=0.3, period=5.0, t0=3))])


def test_c_identique_au_python():
    err_T, err_tau = comparer_python_c(n=500)
    assert err_T < 1e-5 and err_tau < 1e-4      # précision des flottants 32 bits


def test_mixeur_crazyflie_reproduit_poussee_et_couples():
    T, tau = 0.32, np.array([2e-4, -1e-4, 5e-5])
    w = cf_mixer(T, tau)
    u = CF.allocation @ (CF.kf * w**2)
    assert np.allclose(u, [T, *tau], rtol=1e-6, atol=1e-9)


def _vol(true_params=CF, sensors=None):
    quad = Quadrotor(true_params)
    kw = {}
    if sensors is not None:
        kw = dict(sensors=Sensors(sensors, seed=1), estimator=ESKF(sensors, p0=[0, 0, 0]))
    log = simulate(quad, CController(CF), TRAJ, 10, x0=quad.initial_state(motors="off"), **kw)
    return np.linalg.norm(log["p"] - log["p_ref"], axis=1)[log["t"] > 4]


@pytest.mark.parametrize("cas", ["nominal", "flow", "lourd", "moteur_faible"])
def test_vol_crazyflie_simule(cas):
    true, sensors = CF, None
    if cas == "flow":
        sensors = FLOW
    elif cas == "lourd":
        true = replace(CF, m=CF.m * 1.1)
    elif cas == "moteur_faible":
        true = replace(CF, motor_eff=np.array([1, 1, 0.9, 1.0]))
    err = _vol(true, sensors)
    assert err.max() < 0.12
