"""Lance un scénario de vol simulé et enregistre les résultats dans results/<scenario>/.

Exemples :
    python main.py decollage
    python main.py huit --anim          # + animation GIF
    python main.py tous                 # tous les scénarios
    python main.py vent --show          # ouvre aussi les fenêtres de graphes
    python main.py huit --capteurs gps  # phase 2 : le contrôleur vole avec l'ESKF et des capteurs bruités
    python main.py filtres              # phase 2 : compare ESKF, Mahony et gyro seul
"""
import argparse
import json
import os

import numpy as np

from drone import CascadeController, QuadParams, Quadrotor, simulate
from drone.estimation import ESKF, replay
from drone.sensors import GPS, MOCAP, Sensors
from drone.simulator import metrics
from drone.trajectory import Figure8, Hover, MinJerk, Sequence, Waypoints

H = 1.5  # altitude de travail [m]


def scenarios(quad):
    on_ground = quad.initial_state(motors="off")
    hovering = quad.initial_state((0, 0, H))
    return {
        "decollage": dict(
            desc="Décollage depuis le sol jusqu'à 1,5 m, puis vol stationnaire",
            traj=MinJerk([0, 0, 0], [0, 0, H], t0=0.5, T=3.0), t_end=8, x0=on_ground, t_metric=5),
        "echelon": dict(
            desc="Échelon brutal de consigne : (0,0,1.5) -> (2,1,2) avec lacet de 45°",
            traj=Sequence([(0, Hover([0, 0, H])), (1, Hover([2, 1, 2], np.radians(45)))]),
            t_end=8, x0=hovering, t_metric=5),
        "vent": dict(
            desc="Vol stationnaire avec rafale de vent de 3 N selon x entre 3 s et 8 s",
            traj=Hover([0, 0, H]), t_end=14, x0=hovering, t_metric=0,
            f_ext=lambda t: np.array([3.0, 0, 0]) if 3 <= t < 8 else np.zeros(3)),
        "huit": dict(
            desc="Décollage puis deux tours de huit (4 m × 2 m, 8 s par tour)",
            traj=Sequence([(0, MinJerk([0, 0, 0], [0, 0, H], 0.5, 3.0)),
                           (4, Figure8([0, 0, H], ax=2.0, ay=1.0, period=8.0, t0=4))]),
            t_end=22, x0=on_ground, t_metric=4),
        "mission": dict(
            desc="Mission : décollage, carré de 3 m avec lacet vers chaque point, atterrissage",
            traj=Waypoints([(0, 0, 0, 0), (0, 0, H, 0), (3, 0, H, 0), (3, 3, H, np.pi / 2),
                            (0, 3, H, np.pi), (0, 0, H, 3 * np.pi / 2), (0, 0, 0, 3 * np.pi / 2)],
                           seg_time=3.0, hold=1.0, t0=0.5),
            t_end=29, x0=on_ground, t_metric=0),
        "filtres": dict(
            desc="Comparaison des estimateurs d'attitude : stationnaire 3 s puis huit",
            traj=Sequence([(0, Hover([0, 0, H])), (3, Figure8([0, 0, H], period=8.0, t0=3))]),
            t_end=20, x0=hovering, t_metric=0),
    }


def run(name, sc, params, quad, anim=False, capteurs="parfaits", seed=0):
    from drone.plots import animate, plot_3d, plot_estimation, plot_filters, plot_results
    cfg = {"gps": GPS, "mocap": MOCAP}.get(capteurs)
    if name == "filtres":
        cfg = cfg or GPS
    out = os.path.join("results", name if cfg is None or name == "filtres" else f"{name}_{cfg.name}")
    os.makedirs(out, exist_ok=True)
    ctrl = CascadeController(params)
    kw = {}
    if cfg is not None:
        kw["sensors"] = Sensors(cfg, seed=seed)
        if name != "filtres":    # "filtres" : vol avec l'état exact, mesures enregistrées puis rejouées
            kw["estimator"] = ESKF(cfg, p0=sc["x0"][:3], q0=sc["x0"][6:10])
    log = simulate(quad, ctrl, sc["traj"], sc["t_end"], x0=sc["x0"], f_ext=sc.get("f_ext"), **kw)
    m = metrics(log, sc["t_metric"], params.w_max)
    desc = sc["desc"] + (f" — capteurs {cfg.name} + ESKF" if "estimator" in kw else "")
    if "estimator" in kw:
        e = np.linalg.norm(log["p_est"] - log["p"], axis=1)[log["t"] >= sc["t_metric"]]
        m["erreur_estimation_rms_m"] = float(np.sqrt(np.mean(e**2)))
    if name == "filtres":
        att, pos = replay(log, cfg)
        for k, e in att.items():
            m[f"attitude_rms_deg_{k.replace(' ', '_')}"] = float(np.sqrt(np.mean(e**2)))
        m["position_rms_m_ESKF"] = float(np.sqrt(np.mean(pos**2)))
        plot_filters(log["t"], att, f"Erreur d'attitude des estimateurs (capteurs {cfg.name})",
                     os.path.join(out, "comparaison_filtres.png"))
    print(f"\n== {name} : {desc}")
    for k, v in m.items():
        print(f"   {k:28s} {v:8.3f}")
    with open(os.path.join(out, "metriques.json"), "w") as f:
        json.dump({"description": desc, **m}, f, indent=2, ensure_ascii=False)
    plot_results(log, desc, os.path.join(out, "courbes.png"))
    plot_3d(log, params.L, desc, os.path.join(out, "trajectoire_3d.png"))
    if "estimator" in kw:
        plot_estimation(log, desc, os.path.join(out, "estimation.png"))
    if anim:
        animate(log, os.path.join(out, "animation.gif"), params.L, title=name)
    print(f"   -> résultats dans {out}/")


def main():
    params = QuadParams()
    quad = Quadrotor(params)
    sc = scenarios(quad)
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scenario", choices=[*sc, "tous"])
    ap.add_argument("--anim", action="store_true", help="enregistrer une animation GIF")
    ap.add_argument("--show", action="store_true", help="afficher les graphes à l'écran")
    ap.add_argument("--capteurs", choices=["parfaits", "gps", "mocap"], default="parfaits",
                    help="parfaits = état exact ; gps / mocap = capteurs bruités + filtre ESKF")
    ap.add_argument("--seed", type=int, default=0, help="graine du bruit des capteurs")
    args = ap.parse_args()
    if not args.show:
        import matplotlib
        matplotlib.use("Agg")
    for name in (sc if args.scenario == "tous" else [args.scenario]):
        run(name, sc[name], params, quad, args.anim, args.capteurs, args.seed)
    if args.show:
        import matplotlib.pyplot as plt
        plt.show()


if __name__ == "__main__":
    main()
