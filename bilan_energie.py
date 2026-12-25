"""Comparaison hors ligne de batteries fictives sur un circuit intérieur fermé."""

import argparse
import csv
import multiprocessing as mp
import subprocess
import tempfile
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from pathlib import Path

import numpy as np

from drone import CascadeController, QuadParams, Quadrotor, simulate
from drone.energy import Battery, power, split_energy
from drone.trajectory import Figure8

ROOT = Path(__file__).resolve().parent
RAMP = 2.0
FRAME_KG = 0.76
PACKS = (0.16, 0.24, 0.32)
PAYLOADS = (0.0, 0.10, 0.20)
PERIODS = (5.0, 7.0, 9.0)


def flight(case):
    pack, payload, period, binary = case
    b = Battery(pack)
    # Masses ajoutées au centre. Les inerties restent identiques par hypothèse.
    p = QuadParams(m=FRAME_KG + pack + payload)
    model = Quadrotor(p)
    path = Figure8([0.0, 0.0, 1.5], ax=1.0, ay=0.5, period=period, ramp=RAMP)
    x0 = model.initial_state((0.0, 0.0, 1.5))
    log = simulate(model, CascadeController(p), path, RAMP + period, x0=x0)
    # Une période complète après la rampe. Ne pas facturer la mise en vitesse à chaque tour.
    keep = log["t"] >= RAMP
    t, motors = log["t"][keep], log["motors"][keep]
    all_watts = power(p, b, log["motors"])
    watts = all_watts[keep]
    ramp_wh, wh = split_energy(log["t"], all_watts, RAMP)
    error = np.linalg.norm(log["p"][keep] - log["p_ref"][keep], axis=1)
    if not np.isfinite(error).all() or not np.isclose(t[-1] - t[0], period):
        raise RuntimeError("trajectoire invalide")
    # Le C++ reçoit les vitesses brutes et les constantes, jamais la puissance calculée.
    params = [
        p.kf,
        p.km_ratio,
        p.w_max,
        b.efficiency,
        b.aux_w,
        b.budget_wh,
        *p.motor_eff,
    ]
    stream = " ".join(map(str, params)) + "\n"
    stream += "".join(
        " ".join(map(str, row)) + "\n" for row in np.column_stack((t, motors))
    )
    result = subprocess.run(
        [binary], input=stream, text=True, capture_output=True, check=True
    )
    count, wh_cpp, peak_cpp, remaining = map(float, result.stdout.split())
    if count != len(t) or not np.allclose(
        [wh_cpp, peak_cpp, remaining],
        [wh, watts.max(), b.budget_wh - wh],
        rtol=1e-11,
        atol=1e-12,
    ):
        raise RuntimeError("écart avec la relecture C++")
    return {
        "pack_g": round(pack * 1000),
        "payload_g": round(payload * 1000),
        "period_s": period,
        "mass_kg": round(p.m, 3),
        "samples": len(t),
        "ramp_wh": ramp_wh,
        "energy_wh": wh,
        "peak_w": float(watts.max()),
        "rms_m": float(np.sqrt(np.mean(error**2))),
        "budget_wh": b.budget_wh,
        "cycles_equivalent": b.budget_wh / wh,
        "abs_delta_wh": abs(wh_cpp - wh),
    }


def run(workers=1):
    if workers < 1:
        raise ValueError("le nombre de processus doit être positif")
    with tempfile.TemporaryDirectory() as work:
        binary = Path(work) / "replay"
        subprocess.run(
            [
                "c++",
                "-std=c++17",
                "-Wall",
                "-Wextra",
                "-O2",
                ROOT / "validation/energy/replay.cpp",
                "-o",
                binary,
            ],
            check=True,
        )
        cases = product(PACKS, PAYLOADS, PERIODS, (binary,))
        if workers == 1:
            return list(map(flight, cases))
        with ProcessPoolExecutor(
            max_workers=workers, mp_context=mp.get_context("spawn")
        ) as pool:
            rows = list(pool.map(flight, cases))
    return rows


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs", type=int, default=1)
    parser.add_argument("--out", type=Path, default=ROOT / "results/energy.csv")
    args = parser.parse_args()
    rows = run(args.jobs)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    print(f"{len(rows)} trajectoires, {sum(r['samples'] for r in rows)} échantillons")
    print("Écart maximal C++/Python (Wh)", max(r["abs_delta_wh"] for r in rows))
    print("Erreur RMS de suivi maximale (m)", max(r["rms_m"] for r in rows))
