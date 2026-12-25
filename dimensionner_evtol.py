"""Démonstrateur : une mission en entrée, un eVTOL à voilure fixe dimensionné en sortie.

    python dimensionner_evtol.py --charge 0.5 --distance 30 --stationnaire 90
    python dimensionner_evtol.py --etude      # validation, balayage, sensibilités, figures
"""

import argparse
import json
import warnings
from dataclasses import replace
from itertools import product
from pathlib import Path

import numpy as np

from evtol.aero import Wing, lifting_line, trapeze, vlm
from evtol.centrage import balance, vn
from evtol.modele import BOUNDS, Hyp, Mission, equilibre, multirotor, optimiser

OUT = Path(__file__).resolve().parent / "results"
WARREN = {"cla": 2.743, "cma": -3.10}  # Mason, Virginia Tech, fig. 6-33


def warren12(nx=8, ny=24):
    wing = Wing(2 * 2**0.5, 1.5, 0.5, np.radians(53.54))
    return vlm([wing], nx, ny, x_ref=0.0, c_ref=1.0)


def fiche(mission):
    y = optimiser(mission)
    if y is None:
        return None
    return y | {
        "span": (y["area"] * y["ar"]) ** 0.5,
        "lift_to_drag": y["mtow"] * 9.81 / y["drag"],
        **{k: vn(y)[k] for k in ("v_stall", "v_a")},
        **balance(y, mission),
    }


def grid(mission, n=(15, 11, 24)):
    """Recherche exhaustive sans OpenMDAO : majore l'optimum."""
    best = None
    for x in product(*(np.linspace(*BOUNDS[k], m) for k, m in zip(BOUNDS, n))):
        y = equilibre(dict(zip(BOUNDS, x)), mission, tol=1e-8)
        if y and y["g_stall"] <= 0 and y["g_re"] <= 0 and (best is None or y["mtow"] < best):
            best = float(y["mtow"])
    return best


def etude():
    mission = Mission()
    ref = fiche(mission)
    high = optimiser(mission, fidelity="VLM")
    r = warren12()
    rows = []
    for ar in (6, 8, 10, 12, 16):
        w = trapeze(0.13, ar)
        (cla, e), v = lifting_line(w), vlm([w])
        rows.append({"ar": ar, "ll_cla": cla, "vlm_cla": v["cla"], "ll_e": e, "vlm_e": v["e"]})
    distances = (2, 5, 8, 10, 12, 15, 20, 25, 30, 40, 50, 60)
    sweep = []
    for d in distances:
        m = Mission(distance=d * 1e3)
        y = optimiser(m)
        sweep.append({"km": d, "evtol": y and y["mtow"], "multirotor": multirotor(m)})
    sens = {}
    for name in ("wh_kg", "airframe", "eta_cruise", "parasite", "cl_max", "skin", "fom", "re_min"):
        value = getattr(Hyp(), name)
        pair = [optimiser(mission, replace(Hyp(), **{name: value * f})) for f in (0.8, 1.2)]
        sens[name] = [p and 100 * (p["mtow"] / ref["mtow"] - 1) for p in pair]
    result = {
        "warren12": {
            "cla": r["cla"], "cma": r["cma"],
            "err_cla_pct": 100 * (r["cla"] / WARREN["cla"] - 1),
            "err_cma_pct": 100 * (r["cma"] / WARREN["cma"] - 1),
        },
        "two_fidelities": rows,
        "design": ref,
        "margin_empty_bay_at_0.45_m": balance(ref, mission, x_payload=0.45)["margin_empty"],
        "mtow_vlm": high["mtow"],
        "mtow_grid": grid(mission),
        "sweep": sweep,
        "sensitivity_pct_minus20_plus20": sens,
    }
    (OUT / "evtol.json").write_text(
        json.dumps(result, indent=2, ensure_ascii=False, default=float) + "\n"
    )
    plot(ref, sweep, sens)
    print(json.dumps(result, indent=1, ensure_ascii=False, default=float))


def plot(y, sweep, sens):
    import matplotlib.pyplot as plt

    fig, (a, b, c) = plt.subplots(1, 3, figsize=(14, 4.2), layout="constrained")
    e = [(s["km"], s["evtol"]) for s in sweep if s["evtol"]]
    m = [(s["km"], s["multirotor"]) for s in sweep if s["multirotor"]]
    a.plot(*zip(*e), "o-", color="#245f9f", label="eVTOL à voilure fixe")
    a.plot(*zip(*m), "s-", color="#ba4f22", label="multirotor")
    a.set(xlabel="Distance (km)", ylabel="Masse au décollage (kg)", ylim=(1, 6))
    a.legend(fontsize=8)
    d = vn(y)
    b.plot(d["v"], d["man"], color="#245f9f", label="manoeuvre")
    b.plot(d["v"], 1 + d["gust"], "--", color="#ba4f22", label="rafale 7,5 m/s")
    b.plot(d["v"], 1 - d["gust"], "--", color="#ba4f22")
    b.axvline(y["v"], color="k", lw=0.8, ls=":", label="croisière")
    b.set(xlabel="Vitesse (m/s)", ylabel="Facteur de charge")
    b.legend(fontsize=8)
    names = {"wh_kg": "énergie massique", "airframe": "masse de cellule", "eta_cruise": "rendement croisière",
             "parasite": "traînée des rotors", "cl_max": "CL max", "skin": "revêtement",
             "fom": "rendement des rotors", "re_min": "Reynolds minimal"}
    items = sorted(sens.items(), key=lambda kv: max(abs(v) for v in kv[1] if v is not None))
    for i, (_, (lo, hi)) in enumerate(items):
        c.barh(i, lo or 0, color="#ba4f22", label="-20 %" if i == 0 else None)
        c.barh(i, hi or 0, color="#245f9f", label="+20 %" if i == 0 else None, alpha=0.8)
    c.set_yticks(range(len(items)), [names[k] for k, _ in items], fontsize=8)
    c.set_xlabel("Effet sur la masse (%)")
    c.legend(fontsize=8)
    for ax in (a, b, c):
        ax.grid(alpha=0.25)
    fig.savefig(OUT / "evtol.png", dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    warnings.filterwarnings("ignore")
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--charge", type=float, default=0.5, help="kg")
    p.add_argument("--distance", type=float, default=30.0, help="km")
    p.add_argument("--stationnaire", type=float, default=90.0, help="s")
    p.add_argument("--etude", action="store_true")
    a = p.parse_args()
    if a.etude:
        etude()
    else:
        y = fiche(Mission(a.charge, 1000 * a.distance, a.stationnaire))
        if y is None:
            raise SystemExit("Aucune solution trouvée dans les bornes pour cette mission.")
        for label, key, scale, unit in (
            ("Masse au décollage", "mtow", 1, "kg"), ("Batterie", "m_battery", 1, "kg"),
            ("Envergure", "span", 1, "m"), ("Surface d'aile", "area", 1, "m²"),
            ("Allongement", "ar", 1, ""), ("Croisière", "v", 1, "m/s"),
            ("Décrochage", "v_stall", 1, "m/s"), ("Finesse", "lift_to_drag", 1, ""),
            ("Puissance en stationnaire", "p_hover", 1, "W"),
            ("Puissance en croisière", "p_cruise", 1, "W"),
            ("Facteur de charge limite", "n_limit", 1, ""),
            ("Batterie depuis le nez", "x_battery", 1, "m"),
            ("Charge utile depuis le nez", "x_payload", 1, "m"),
            ("Marge statique", "margin_full", 100, "%"),
            ("Marge statique sans charge utile", "margin_empty", 100, "%"),
        ):
            print(f"{label:34s} {scale * y[key]:8.3f} {unit}")
