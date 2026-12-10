"""Robustesse : le contrôleur et le filtre gardent les paramètres NOMINAUX, mais chaque vol
se fait avec un drone « réel » différent, tiré au hasard. On simule ainsi les erreurs de
modèle du drone réel. Chaque vol se compose d'un décollage, d'un huit et d'une rafale de vent.

    python robustesse.py                 # 40 vols, capteurs GPS + ESKF
    python robustesse.py -n 100 --capteurs mocap
"""
import argparse
import json
import os
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace

import numpy as np

from drone import CascadeController, QuadParams, Quadrotor, simulate
from drone.estimation import ESKF
from drone.sensors import GPS, MOCAP, Sensors
from drone.trajectory import Figure8, MinJerk, Sequence

H = 1.5
T_END = 22.0
TRAJ = Sequence([(0, MinJerk([0, 0, 0], [0, 0, H], 0.5, 3.0)), (4, Figure8([0, 0, H], period=8.0, t0=4))])


def tirage(rng, nominal):
    """Un drone réel plausible autour du nominal."""
    eff = np.ones(4)
    eff[rng.integers(4)] = rng.uniform(0.85, 1.0)        # un moteur plus faible (usure, hélice abîmée)
    return replace(
        nominal,
        m=nominal.m * rng.uniform(0.8, 1.2),              # ±20 % (charge utile, batterie)
        J=nominal.J * rng.uniform(0.8, 1.2, 3),            # ±20 % par axe
        kf=nominal.kf * rng.uniform(0.9, 1.1),             # ±10 % (hélices, tension batterie)
        km_ratio=nominal.km_ratio * rng.uniform(0.8, 1.2),
        tau_m=rng.uniform(0.015, 0.04),                    # moteurs plus ou moins rapides
        kd=nominal.kd * rng.uniform(0.5, 2.0),
        motor_eff=eff,
    )


def un_vol(args):
    k, capteurs, seed = args
    rng = np.random.default_rng(seed + k)
    nominal = QuadParams()
    vrai = tirage(rng, nominal)
    quad = Quadrotor(vrai)
    cfg = {"gps": GPS, "mocap": MOCAP}[capteurs]
    t_gust = rng.uniform(8, 16)
    gust = rng.normal(0, 1, 3) * np.array([1, 1, 0.3])
    gust *= rng.uniform(1.0, 3.0) / np.linalg.norm(gust)
    f_ext = lambda t: gust if t_gust <= t < t_gust + 3 else np.zeros(3)
    log = simulate(quad, CascadeController(nominal), TRAJ, T_END, x0=quad.initial_state(motors="off"),
                   f_ext=f_ext, sensors=Sensors(cfg, seed=seed + k), estimator=ESKF(cfg, p0=[0, 0, 0]))
    m = log["t"] >= 6
    err = np.linalg.norm(log["p"][m] - log["p_ref"][m], axis=1)
    q = log["q"][m]
    tilt = np.degrees(np.arccos(np.clip(1 - 2 * (q[:, 1]**2 + q[:, 2]**2), -1, 1)))
    return {
        "masse_kg": vrai.m, "kf_rel": vrai.kf / nominal.kf, "moteur_faible": float(vrai.motor_eff.min()),
        "tau_m_s": vrai.tau_m, "rafale_N": float(np.linalg.norm(gust)),
        "erreur_rms_m": float(np.sqrt(np.mean(err**2))), "erreur_max_m": float(err.max()),
        "inclinaison_max_deg": float(tilt.max()),
        "moteurs_max_pct": float(100 * log["motors"][m].max() / vrai.w_max),
        "reussi": bool(err.max() < 0.75 and tilt.max() < 40 and np.all(np.isfinite(log["p"]))),
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-n", type=int, default=40, help="nombre de vols")
    ap.add_argument("--capteurs", choices=["gps", "mocap"], default="gps")
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()

    with ProcessPoolExecutor() as ex:
        res = list(ex.map(un_vol, [(k, args.capteurs, 1000 * args.seed) for k in range(args.n)]))

    out = os.path.join("results", f"robustesse_{args.capteurs}")
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "vols.json"), "w") as f:
        json.dump(res, f, indent=1)

    ok = sum(r["reussi"] for r in res)
    rms = np.array([r["erreur_rms_m"] for r in res])
    mx = np.array([r["erreur_max_m"] for r in res])
    print(f"{ok}/{len(res)} vols réussis (erreur max < 75 cm et inclinaison < 40°)")
    print(f"erreur de suivi RMS : médiane {100*np.median(rms):.1f} cm, pire {100*rms.max():.1f} cm")
    print(f"erreur max          : médiane {100*np.median(mx):.1f} cm, pire {100*mx.max():.1f} cm")
    pire = max(res, key=lambda r: r["erreur_max_m"])
    print("pire vol :", {k: round(v, 3) if isinstance(v, float) else v for k, v in pire.items()})

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 3, figsize=(14, 4))
    ax[0].hist(100 * rms, bins=15, color="C0")
    ax[0].set(xlabel="erreur de suivi RMS [cm]", ylabel="nombre de vols", title="Distribution de l'erreur RMS")
    c = ["C2" if r["reussi"] else "C3" for r in res]
    ax[1].scatter([r["masse_kg"] for r in res], 100 * mx, c=c)
    ax[1].set(xlabel="masse réelle [kg] (nominal 1,0)", ylabel="erreur max [cm]", title="Effet de la masse")
    ax[2].scatter([r["rafale_N"] for r in res], 100 * mx, c=c)
    ax[2].set(xlabel="force de la rafale [N]", ylabel="erreur max [cm]", title="Effet de la rafale")
    for a in ax:
        a.grid(True, alpha=0.3)
    fig.suptitle(f"Robustesse : {ok}/{len(res)} vols réussis — capteurs {args.capteurs} + ESKF, paramètres tirés au hasard")
    fig.tight_layout()
    fig.savefig(os.path.join(out, "robustesse.png"), dpi=120)
    print(f"-> résultats dans {out}/")


if __name__ == "__main__":
    main()
