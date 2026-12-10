"""Vol réel du Crazyflie 2.1+ (avec Flow deck v2) piloté par notre contrôleur C.

Prérequis :
  - firmware compilé (./compiler_firmware.sh) et flashé (voir docs/phase4_crazyflie.md) ;
  - Crazyradio 2.0 branchée, Crazyflie allumé, posé à plat au centre d'un espace dégagé de 2 m × 2 m.

    python -m crazyflie.vol stationnaire            # décollage à 0,5 m, 10 s, atterrissage
    python -m crazyflie.vol huit                    # huit de 1,2 m × 0,6 m
    python -m crazyflie.vol huit --controleur pid   # même vol avec le contrôleur PID de Bitcraze

Ctrl+C à tout moment : coupure des moteurs (le drone tombe de 50 cm au maximum).
"""
import argparse
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from drone.trajectory import Figure8, Hover, MinJerk, Sequence  # noqa: E402

H = 0.5            # hauteur de vol [m]
RATE_HZ = 50
CONTROLEURS = {"pid": 1, "mellinger": 2, "cascade": 6}   # 6 = notre contrôleur (out of tree)


def trajectoires():
    return {
        "stationnaire": dict(traj=Hover([0, 0, H]), duree=10.0),
        "huit": dict(traj=Sequence([(0, Hover([0, 0, H])), (2, Figure8([0, 0, H], ax=0.6, ay=0.3, period=5.0, t0=2))]),
                     duree=17.0),
    }


def attendre_estimateur(scf, seuil=0.001):
    """Attend que le filtre de Kalman du Crazyflie ait convergé (exemple officiel de Bitcraze)."""
    from cflib.crazyflie.log import LogConfig
    from cflib.crazyflie.syncLogger import SyncLogger
    cfg = LogConfig(name="Kalman", period_in_ms=100)
    for v in ("kalman.varPX", "kalman.varPY", "kalman.varPZ"):
        cfg.add_variable(v, "float")
    hist = {v: [1000.0] * 10 for v in ("kalman.varPX", "kalman.varPY", "kalman.varPZ")}
    with SyncLogger(scf, cfg) as logger:
        for entry in logger:
            for v in hist:
                hist[v] = hist[v][1:] + [entry[1][v]]
            if all(max(h) - min(h) < seuil for h in hist.values()):
                return


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scenario", choices=list(trajectoires()))
    ap.add_argument("--uri", default="radio://0/80/2M/E7E7E7E7E7")
    ap.add_argument("--controleur", choices=list(CONTROLEURS), default="cascade")
    args = ap.parse_args()

    import cflib.crtp
    from cflib.crazyflie import Crazyflie
    from cflib.crazyflie.log import LogConfig
    from cflib.crazyflie.syncCrazyflie import SyncCrazyflie

    sc = trajectoires()[args.scenario]
    traj, duree = sc["traj"], sc["duree"]
    log = {"t": [], "p": [], "t_ref": [], "p_ref": []}
    t0 = [time.monotonic()]

    cflib.crtp.init_drivers()
    with SyncCrazyflie(args.uri, cf=Crazyflie(rw_cache=os.path.expanduser("~/.cache/cflib"))) as scf:
        cf = scf.cf
        print(f"Connecté à {args.uri}")
        cf.param.set_value("stabilizer.estimator", "2")                 # filtre de Kalman (Flow deck)
        cf.param.set_value("stabilizer.controller", str(CONTROLEURS[args.controleur]))
        cf.param.set_value("kalman.resetEstimation", "1")
        time.sleep(0.1)
        cf.param.set_value("kalman.resetEstimation", "0")
        print("Attente de la convergence de l'estimateur ...")
        attendre_estimateur(scf)

        cfg = LogConfig(name="Etat", period_in_ms=20)
        for v in ("stateEstimate.x", "stateEstimate.y", "stateEstimate.z"):
            cfg.add_variable(v, "float")

        def on_log(_ts, data, _cfg):
            log["t"].append(time.monotonic() - t0[0])
            log["p"].append([data["stateEstimate.x"], data["stateEstimate.y"], data["stateEstimate.z"]])

        cf.log.add_config(cfg)
        cfg.data_received_cb.add_callback(on_log)
        cfg.start()

        cmd = cf.commander
        try:
            cf.platform.send_arming_request(True)
            time.sleep(1.0)
            print(f"Décollage à {H} m (contrôleur : {args.controleur})")
            montee = MinJerk([0, 0, 0], [0, 0, H], 0.0, 2.5)
            t_start = time.monotonic()
            while (t := time.monotonic() - t_start) < 4.0:
                cmd.send_position_setpoint(*montee(t).p, 0.0)
                time.sleep(1 / RATE_HZ)

            print(f"Trajectoire « {args.scenario} » ({duree:.0f} s)")
            t0[0] = time.monotonic()
            while (t := time.monotonic() - t0[0]) < duree:
                r = traj(t)
                quat = [0.0, 0.0, np.sin(r.yaw / 2), np.cos(r.yaw / 2)]
                cmd.send_full_state_setpoint(r.p, r.v, r.a, quat, 0.0, 0.0, 0.0)
                log["t_ref"].append(t)
                log["p_ref"].append(r.p)
                time.sleep(1 / RATE_HZ)

            print("Atterrissage")
            descente = MinJerk(traj(duree).p, [traj(duree).p[0], traj(duree).p[1], 0.05], 0.0, 2.5)
            t_start = time.monotonic()
            while (t := time.monotonic() - t_start) < 3.0:
                cmd.send_position_setpoint(*descente(t).p, 0.0)
                time.sleep(1 / RATE_HZ)
        except KeyboardInterrupt:
            print("\nArrêt d'urgence demandé")
        finally:
            cmd.send_stop_setpoint()
            cmd.send_notify_setpoint_stop()
            cf.platform.send_arming_request(False)
            cfg.stop()

    out = os.path.join("results", f"crazyflie_vol_{args.scenario}_{args.controleur}")
    os.makedirs(out, exist_ok=True)
    np.savez(os.path.join(out, "vol.npz"), **{k: np.array(v) for k, v in log.items()})
    if log["t_ref"]:
        t, p = np.array(log["t"]), np.array(log["p"])
        k = (t >= 2) & (t <= duree)
        ref = np.array([traj(ti).p for ti in t[k]])
        err = np.linalg.norm(p[k] - ref, axis=1)
        print(f"Erreur de suivi (position estimée par le drone) : RMS {100*np.sqrt(np.mean(err**2)):.1f} cm, "
              f"max {100*err.max():.1f} cm")
    print(f"-> journal dans {out}/vol.npz")


if __name__ == "__main__":
    main()
