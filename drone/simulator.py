"""Boucle de simulation : physique à 1 kHz, contrôleur à 500 Hz (comme un vrai contrôleur de vol)."""
import numpy as np

from .dynamics import OM, P, Q, V, W
from .rotations import quat_to_euler


def simulate(quad, ctrl, traj, t_end, x0=None, dt=0.001, ctrl_period=0.002, f_ext=None,
             sensors=None, estimator=None):
    """Renvoie un dictionnaire de tableaux numpy (un échantillon par pas du contrôleur).

    Sans `estimator`, le contrôleur lit l'état exact (capteurs parfaits).
    Avec `sensors` + `estimator`, il ne voit que l'état estimé à partir des mesures bruitées.
    Avec `sensors` seul, les mesures sont enregistrées (log["meas"]) pour être rejouées.
    """
    x = quad.initial_state() if x0 is None else x0.copy()
    f_ext = f_ext or (lambda t: np.zeros(3))
    n_sub = int(round(ctrl_period / dt))
    n = int(round(t_end / ctrl_period))
    keys = ["t", "p", "v", "q", "euler", "w", "motors", "p_ref", "v_ref", "yaw_ref",
            "euler_sp", "rate_sp", "T", "f_ext", "p_est", "v_est", "euler_est", "sigma"]
    log = {k: [] for k in keys}
    meas_log = []
    for i in range(n + 1):
        t = i * ctrl_period
        ref = traj(t)
        fe = f_ext(t)
        x_ctrl = x
        if sensors is not None:
            acc = quad.derivative(x, x[OM], fe)[V]
            if x[2] <= 0.0 and acc[2] < 0.0:      # posé au sol : le sol porte le drone
                acc = np.zeros(3)
            meas = sensors.read(t, ctrl_period, x, acc, quad.p.g)
            meas_log.append(meas)
            if estimator is not None:
                x_ctrl = estimator.step(meas, ctrl_period)
                log["sigma"].append(estimator.sigma())
        log["p_est"].append(x_ctrl[P].copy())
        log["v_est"].append(x_ctrl[V].copy())
        log["euler_est"].append(quat_to_euler(x_ctrl[Q]))
        w_cmd, info = ctrl.update(x_ctrl, ref)
        for name, val in [("t", t), ("p", x[P]), ("v", x[V]), ("q", x[Q]), ("euler", quat_to_euler(x[Q])),
                          ("w", x[W]), ("motors", x[OM]), ("p_ref", ref.p), ("v_ref", ref.v),
                          ("yaw_ref", ref.yaw), ("euler_sp", quat_to_euler(info["q_sp"])),
                          ("rate_sp", info["rate_sp"]), ("T", info["T"]), ("f_ext", fe)]:
            log[name].append(np.copy(val))
        for _ in range(n_sub):
            x = quad.step(x, w_cmd, dt, fe)
    out = {k: np.array(v) for k, v in log.items()}
    out["meas"] = meas_log
    return out


def metrics(log, t_from=0.0, w_max=900.0):
    """Indicateurs de qualité du suivi."""
    m = log["t"] >= t_from
    err = np.linalg.norm(log["p"][m] - log["p_ref"][m], axis=1)
    tilt = np.degrees(np.arccos(np.clip(1 - 2 * (log["q"][m][:, 1]**2 + log["q"][m][:, 2]**2), -1, 1)))
    return {
        "erreur_rms_m": float(np.sqrt(np.mean(err**2))),
        "erreur_max_m": float(err.max()),
        "erreur_finale_m": float(err[-1]),
        "inclinaison_max_deg": float(tilt.max()),
        "moteurs_max_pct": float(100 * log["motors"][m].max() / w_max),
    }
