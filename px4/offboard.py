"""Phase 3 : pilote le vrai logiciel de vol PX4 (simulé dans Gazebo) avec nos trajectoires.

Ce code est celui qui pilotera le drone réel : seule l'adresse de connexion change.

Prérequis : PX4 lancé avec ./lancer_px4.sh (dans un autre terminal).

    python px4/offboard.py huit          # ou : stationnaire, mission
    python px4/offboard.py huit --url udpin://0.0.0.0:14540

Repères : notre monde est (x avant, y gauche, z haut) ; PX4 utilise NED (Nord, Est, Bas).
On pose Nord = x, Est = −y, Bas = −z, et lacet_NED = −lacet.
"""
import argparse
import asyncio
import json
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from mavsdk_grpc import System  # noqa: E402   (API classique de MAVSDK-Python : pip install mavsdk-grpc)
from mavsdk_grpc.offboard import AccelerationNed, OffboardError, PositionNedYaw, VelocityNedYaw  # noqa: E402

from drone import QuadParams, Quadrotor  # noqa: E402
from drone.trajectory import Figure8, Hover, Sequence, Waypoints  # noqa: E402

RATE_HZ = 50
H = 1.5


def scenarios():
    """Trajectoires lancées depuis le vol stationnaire à 1,5 m. Le décollage est laissé à PX4,
    qui a ses propres sécurités au sol (détection d'atterrissage, montée progressive)."""
    return {
        "stationnaire": dict(desc="Vol stationnaire à 1,5 m", traj=Hover([0, 0, H]), t_end=10, t_metric=2),
        "huit": dict(desc="Deux tours de huit (4 m × 2 m, 8 s par tour)",
                     traj=Sequence([(0, Hover([0, 0, H])), (2, Figure8([0, 0, H], ax=2.0, ay=1.0, period=8.0, t0=2))]),
                     t_end=20, t_metric=4),
        "mission": dict(desc="Carré de 3 m avec lacet vers chaque point",
                        traj=Waypoints([(0, 0, H, 0), (3, 0, H, 0), (3, 3, H, np.pi / 2), (0, 3, H, np.pi),
                                        (0, 0, H, 3 * np.pi / 2)], seg_time=3.0, hold=1.0, t0=1.0),
                        t_end=19, t_metric=0),
    }


def to_ned(v):
    return np.array([v[0], -v[1], -v[2]])


def from_ned(v):
    return np.array([v[0], -v[1], -v[2]])


async def wait_ready(drone, url):
    print(f"Connexion à {url} ...")
    await drone.connect(system_address=url)
    async for state in drone.core.connection_state():
        if state.is_connected:
            print("  drone connecté")
            break
    print("Attente de l'estimation de position de PX4 (EKF2) ...")
    async for h in drone.telemetry.health():
        if h.is_local_position_ok and h.is_home_position_ok:
            print("  position OK")
            break


async def record(drone, log, t0):
    async for pv in drone.telemetry.position_velocity_ned():
        log["t"].append(time.monotonic() - t0[0])
        log["p"].append(from_ned([pv.position.north_m, pv.position.east_m, pv.position.down_m]))
        log["v"].append(from_ned([pv.velocity.north_m_s, pv.velocity.east_m_s, pv.velocity.down_m_s]))


async def record_attitude(drone, log, t0):
    async for e in drone.telemetry.attitude_euler():
        log["t_att"].append(time.monotonic() - t0[0])
        # roulis et tangage restent identiques au passage FRD -> FLU à un signe près sur tangage et lacet
        log["euler"].append([e.roll_deg, -e.pitch_deg, -e.yaw_deg])


async def fly(name, url, feedforward=True):
    sc = scenarios()[name]
    traj, t_end = sc["traj"], sc["t_end"]

    drone = System()
    await wait_ready(drone, url)
    await drone.telemetry.set_rate_position_velocity_ned(RATE_HZ)
    await drone.telemetry.set_rate_attitude_euler(RATE_HZ)

    log = {"t": [], "p": [], "v": [], "t_att": [], "euler": [], "t_ref": [], "p_ref": []}
    t0 = [time.monotonic()]
    rec = [asyncio.ensure_future(record(drone, log, t0)), asyncio.ensure_future(record_attitude(drone, log, t0))]

    offset = np.zeros(3)      # les trajectoires sont relatives au point où commence le vol offboard

    def setpoint(t):
        r = traj(t)
        p, v, a = to_ned(r.p + offset), to_ned(r.v), to_ned(r.a)
        if not feedforward:                  # position seule : PX4 doit tout corriger après coup
            v = a = np.full(3, np.nan)
        yaw = -np.degrees(r.yaw)
        return (PositionNedYaw(*p, yaw), VelocityNedYaw(*v, yaw), AccelerationNed(*a)), r

    print(f"Armement et décollage PX4 jusqu'à {H} m ...")
    await drone.action.set_takeoff_altitude(H)
    await drone.action.arm()
    await drone.action.takeoff()
    async for pv in drone.telemetry.position_velocity_ned():
        if -pv.position.down_m > H - 0.1 and abs(pv.velocity.down_m_s) < 0.1:
            break
    await asyncio.sleep(3)                   # laisser le drone se stabiliser
    print("Passage en mode offboard ...")
    async for pv in drone.telemetry.position_velocity_ned():
        here = from_ned([pv.position.north_m, pv.position.east_m, pv.position.down_m])
        offset[:] = here - traj(0.0).p
        offset[2] = 0.0       # l'altitude reste absolue (par rapport au point de départ du drone)
        break
    await drone.offboard.set_position_velocity_acceleration_ned(*setpoint(0.0)[0])
    try:
        await drone.offboard.start()
    except OffboardError as err:
        print(f"  refus du mode offboard : {err._result.result}")
        await drone.action.disarm()
        return

    print(f"Vol « {name} » : {sc['desc']} ({t_end:.0f} s)")
    t0[0] = time.monotonic()
    log["t"].clear(); log["p"].clear(); log["v"].clear(); log["t_att"].clear(); log["euler"].clear()
    while (t := time.monotonic() - t0[0]) < t_end:
        sp, r = setpoint(t)
        await drone.offboard.set_position_velocity_acceleration_ned(*sp)
        log["t_ref"].append(t)
        log["p_ref"].append(r.p)
        await asyncio.sleep(1 / RATE_HZ)

    print("Atterrissage ...")
    await drone.offboard.stop()
    await drone.action.land()
    async for armed in drone.telemetry.armed():
        if not armed:
            break
    for task in rec:
        task.cancel()
    print("  posé et désarmé")
    out = {k: np.array(v) for k, v in log.items()}
    out["p"] = out["p"] - offset            # on revient dans le repère de la trajectoire
    return out, sc


def compare(log, sc, name):
    """Compare PX4+Gazebo avec notre simulateur sur la même trajectoire."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    from drone import CascadeController, simulate

    t_end = min(log["t"][-1], sc["t_end"])
    m = log["t"] <= t_end
    t, p = log["t"][m], log["p"][m]
    p_ref = np.array([sc["traj"](ti).p for ti in t])
    err_px4 = np.linalg.norm(p - p_ref, axis=1)

    params = QuadParams()
    quad = Quadrotor(params)
    sim = simulate(quad, CascadeController(params), sc["traj"], sc["t_end"], x0=quad.initial_state((0, 0, H)))
    err_sim = np.linalg.norm(sim["p"] - sim["p_ref"], axis=1)

    k = t >= sc["t_metric"]
    ks = sim["t"] >= sc["t_metric"]
    res = {
        "scenario": name,
        "px4_erreur_rms_m": float(np.sqrt(np.mean(err_px4[k] ** 2))),
        "px4_erreur_max_m": float(err_px4[k].max()),
        "notre_sim_erreur_rms_m": float(np.sqrt(np.mean(err_sim[ks] ** 2))),
        "notre_sim_erreur_max_m": float(err_sim[ks].max()),
    }

    out = os.path.join("results", f"px4_{name}")
    os.makedirs(out, exist_ok=True)
    np.savez(os.path.join(out, "vol_px4.npz"), **log)
    with open(os.path.join(out, "comparaison.json"), "w") as f:
        json.dump(res, f, indent=2, ensure_ascii=False)

    fig = plt.figure(figsize=(13, 5))
    ax = fig.add_subplot(1, 2, 1)
    ax.plot(p_ref[:, 0], p_ref[:, 1], "k--", lw=1, label="consigne")
    ax.plot(sim["p"][:, 0], sim["p"][:, 1], "C0", label="notre simulateur")
    ax.plot(p[:, 0], p[:, 1], "C3", label="PX4 + Gazebo (x500)")
    ax.set(xlabel="x [m]", ylabel="y [m]", title="Vue de dessus", aspect="equal")
    ax.legend()
    ax.grid(True, alpha=0.3)
    ax = fig.add_subplot(1, 2, 2)
    ax.plot(sim["t"], 100 * err_sim, "C0", label=f"notre simulateur (RMS {100*res['notre_sim_erreur_rms_m']:.1f} cm)")
    ax.plot(t, 100 * err_px4, "C3", label=f"PX4 + Gazebo (RMS {100*res['px4_erreur_rms_m']:.1f} cm)")
    ax.set(xlabel="temps [s]", ylabel="erreur de suivi [cm]", title="Erreur ‖p − p_ref‖")
    ax.legend()
    ax.grid(True, alpha=0.3)
    fig.suptitle(f"{sc['desc']} — même trajectoire, deux autopilotes")
    fig.tight_layout()
    fig.savefig(os.path.join(out, "comparaison.png"), dpi=120)

    for key, val in res.items():
        print(f"   {key:26s} {val}")
    print(f"   -> résultats dans {out}/")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scenario", choices=list(scenarios()))
    ap.add_argument("--url", default="udpin://0.0.0.0:14540", help="adresse MAVLink du drone")
    ap.add_argument("--sans-anticipation", action="store_true",
                    help="n'envoyer que la position (pas la vitesse ni l'accélération voulues)")
    args = ap.parse_args()
    out = asyncio.run(fly(args.scenario, args.url, not args.sans_anticipation))
    if out:
        compare(*out, args.scenario + ("_sans_anticipation" if args.sans_anticipation else ""))


if __name__ == "__main__":
    main()
