"""Front masse/autonomie d'un quadricoptère : GEMSEO et OpenMDAO sur le même problème.

Une autonomie minimale est imposée (epsilon-contrainte), le nombre d'éléments de la
batterie est énuméré, le diamètre et la capacité sont optimisés par SLSQP.
"""

import argparse
import csv
import json
import multiprocessing as mp
import os
import warnings
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from pathlib import Path

# Un fil par processus : sinon les bibliothèques de calcul se disputent les cœurs.
for _name in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_name, "1")

import numpy as np

from drone import CascadeController, QuadParams, Quadrotor, simulate
from drone.energy import Battery, power, split_energy
from drone.trajectory import Figure8
from mdo.modele import BAT, BOUNDS, CELLS, REF, V_CELL, calibrer, current, equilibre, rotor

ROOT = Path(__file__).resolve().parent
TARGETS_MIN = (10, 12, 14, 16, 18, 20)
TOOLS = ("GEMSEO", "OpenMDAO")
FORMS = ("MDF", "IDF")
RELIABILITY = 0.95
N_MC = 20_000


def solve(case):
    tool, form, minutes, cells = case
    warnings.filterwarnings("ignore")
    if tool == "GEMSEO":
        from mdo.avec_gemseo import resoudre
    else:
        from mdo.avec_openmdao import resoudre
    row = {"tool": tool, "form": form, "minutes": minutes, "cells": cells}
    try:
        row |= resoudre(minutes, cells, form)
    except Exception as error:  # l'échec est écrit dans le CSV, pas masqué
        return row | {"ok": False, "error": type(error).__name__}
    # Contrôle par le point fixe indépendant : le succès annoncé ne suffit pas.
    y = equilibre(row["d"], row["cap"], cells)
    feasible = (
        y["endurance"] >= minutes - 1e-4 and y["g_current"] <= 1e-5 and y["g_speed"] <= 1e-5
    )
    row["ok"] = bool(row["ok"] and feasible and abs(y["m_tot"] - row["m_tot"]) < 1e-5)
    return row | {"error": "" if row["ok"] else "solution non admissible"}


def grid(minutes, cells, n=(601, 1801)):
    """Recherche exhaustive, sans gradient ni outil MDO."""
    d, cap = np.meshgrid(np.linspace(*BOUNDS["d"], n[0]), np.linspace(*BOUNDS["cap"], n[1]))
    y = equilibre(d, cap, cells, tol=1e-8)
    ok = (y["endurance"] >= minutes) & (y["g_current"] <= 0) & (y["g_speed"] <= 0)
    return float(y["m_tot"][ok].min()) if ok.any() else None


def check_grid(case):
    return (*case, grid(*case))


def draw(seed, n=N_MC):
    """Incertitudes supposées indépendantes et normales (écarts-types arbitraires)."""
    rng = np.random.default_rng(seed)
    return {
        "cap": rng.normal(1, 0.05, n),
        "km": rng.normal(1, 0.05, n),
        "kf": rng.normal(1, 0.03, n),
        "eff": rng.normal(BAT.efficiency, 0.02, n),
    }


def endurance(design, u):
    """Autonomie d'un drone déjà construit : les masses ne changent plus."""
    d, cap, cells = design["d"], design["cap"], design["cells"]
    kf, km = rotor(d)
    weight = design["m_tot"] * REF.g
    watts = weight * km * u["km"] * np.sqrt(weight / (4 * kf * u["kf"]))
    v0, c = cells * V_CELL, cap * u["cap"]
    amps = current(watts / u["eff"] + BAT.aux_w, v0, cells * calibrer().r_ohm_ah / cap)
    return 60 * BAT.usable * c / amps


def best(minutes):
    rows = [solve(("OpenMDAO", "IDF", minutes, c)) for c in CELLS]
    rows = [r for r in rows if r["ok"]]
    return min(rows, key=lambda r: r["m_tot"]) if rows else None


def robust(minutes):
    """Plus petite marge d'autonomie donnant 95 % de réussite, puis contrôle à part."""
    train, test = draw(1), draw(2)

    def success(design, u):
        return float(np.mean(endurance(design, u) >= minutes))

    base = best(minutes)
    row = {"minutes": minutes, "m_det": base["m_tot"], "success_det": success(base, test)}
    low, high, found = 0.0, 0.4, None
    for _ in range(12):
        mid = (low + high) / 2
        design = best(minutes * (1 + mid))
        if design and success(design, train) >= RELIABILITY:
            high, found = mid, design
        elif design:
            low = mid
        else:
            high = mid
    if not found:
        return row | {"m_rob": None, "success_rob": None, "extra_pct": None, "cells_rob": None}
    return row | {
        "m_rob": found["m_tot"],
        "success_rob": success(found, test),
        "extra_pct": 100 * (found["m_tot"] / base["m_tot"] - 1),
        "cells_rob": found["cells"],
    }


def fly(design, period=5.0, ramp=2.0):
    """Autonomie équivalente du drone optimisé sur le huit simulé à six degrés de liberté."""
    kf, km = rotor(design["d"])
    s, m = design["d"] / 0.254, design["m_tot"]
    v0 = design["cells"] * V_CELL
    p = QuadParams(m=m, L=REF.L * s, J=REF.J * m * s**2, kf=kf, km_ratio=km,
                   w_max=REF.w_max * v0 / 14.8)
    model = Quadrotor(p)
    path = Figure8([0.0, 0.0, 1.5], ax=1.0, ay=0.5, period=period, ramp=ramp)
    x0 = model.initial_state((0.0, 0.0, 1.5))
    log = simulate(model, CascadeController(p), path, ramp + period, x0=x0)
    watts = power(p, Battery(0.24), log["motors"])
    r = design["cells"] * calibrer().r_ohm_ah / design["cap"]
    battery_w = v0 * current(watts, v0, r)
    _, wh = split_energy(log["t"], battery_w, ramp)
    keep = log["t"] >= ramp
    error = np.linalg.norm(log["p"][keep] - log["p_ref"][keep], axis=1)
    budget = BAT.usable * v0 * design["cap"]
    return {
        "minutes": design["minutes"],
        "sim_min": budget * period / (60 * wh),
        "rms_m": float(np.sqrt(np.mean(error**2))),
    }


def plot(front, robusts, rows, path):
    import matplotlib.pyplot as plt

    fig, (a, b) = plt.subplots(1, 2, figsize=(11, 4.2), layout="constrained")
    for cells, color in zip(CELLS, ("#ba4f22", "#126259", "#245f9f", "#7a4b9a")):
        g = [r for r in rows if r["cells"] == cells and r["ok"]
             and (r["tool"], r["form"]) == ("OpenMDAO", "IDF")]
        a.plot([r["m_tot"] for r in g], [r["minutes"] for r in g], "o-", ms=4, lw=1,
               color=color, label=f"{cells} éléments")
    a.plot([r["m_tot"] for r in front], [r["minutes"] for r in front], "k--", lw=2,
           alpha=0.5, label="front retenu")
    rob = [r for r in robusts if r["m_rob"]]
    b.plot([r["m_det"] for r in robusts], [r["minutes"] for r in robusts], "ko-",
           label="sans incertitude")
    b.plot([r["m_rob"] for r in rob], [r["minutes"] for r in rob], "s-", color="#ba4f22",
           label="95 % de réussite")
    for ax in (a, b):
        ax.set_xlabel("Masse totale (kg)")
        ax.set_ylabel("Autonomie garantie en stationnaire (min)")
        ax.grid(alpha=0.25)
        ax.legend(fontsize=8)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--out", type=Path, default=ROOT / "results")
    args = parser.parse_args()
    pairs = list(product(TARGETS_MIN, CELLS))
    with ProcessPoolExecutor(args.jobs, mp_context=mp.get_context("spawn")) as pool:
        rows = list(pool.map(solve, [(t, f, m, c) for t, f in product(TOOLS, FORMS) for m, c in pairs]))
        grids = {(m, c): v for m, c, v in pool.map(check_grid, pairs)}
        front = []
        for m in TARGETS_MIN:
            ok = [r for r in rows if r["ok"] and r["minutes"] == m]
            front.append(min(ok, key=lambda r: r["m_tot"]))
        flights = pool.map(fly, front)
        robusts = list(pool.map(robust, TARGETS_MIN))
        flights = list(flights)

    keys = ["tool", "form", "minutes", "cells", "ok", "d", "cap", "m_tot", "n_eval", "n_jac", "error"]
    with (args.out / "mdo.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, keys, lineterminator="\n")
        w.writeheader()
        w.writerows(rows)

    # On ne compare les coûts que sur les cas résolus par les quatre combinaisons.
    group = {k: [r for r in rows if (r["minutes"], r["cells"]) == k] for k in pairs}
    common = [k for k, g in group.items() if all(r["ok"] for r in g)]
    spread = max(max(r["m_tot"] for r in group[k]) - min(r["m_tot"] for r in group[k]) for k in common)
    gap = [1000 * (grids[k] - min(r["m_tot"] for r in group[k])) for k in common]
    cost = {
        f"{t} {f}": {
            "solved": sum(r["ok"] for r in rows if (r["tool"], r["form"]) == (t, f)),
            "median_eval": float(np.median([r["n_eval"] for k in common for r in group[k]
                                            if (r["tool"], r["form"]) == (t, f)])),
            "median_jac": float(np.median([r["n_jac"] for k in common for r in group[k]
                                           if (r["tool"], r["form"]) == (t, f)])),
        }
        for t, f in product(TOOLS, FORMS)
    }
    summary = {
        "cases": len(pairs),
        "feasible_on_grid": sum(v is not None for v in grids.values()),
        "solved_by_all": len(common),
        "max_mass_spread_g": 1000 * spread,
        "grid_minus_optimum_g": [min(gap), max(gap)],
        "cost": cost,
        "front": [{k: r[k] for k in ("minutes", "cells", "d", "cap", "m_tot")} for r in front],
        "robust": robusts,
        "flights_5s": flights,
    }
    (args.out / "mdo.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n")
    plot(front, robusts, rows, args.out / "mdo.png")
    print(json.dumps(summary, indent=1, ensure_ascii=False))


if __name__ == "__main__":
    main()
