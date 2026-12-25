"""Comparer le pré-dimensionnement en stationnaire aux journaux 6 DDL."""

import argparse
import csv
from itertools import product
from pathlib import Path

import numpy as np

from bilan_energie import FRAME_KG, PACKS, PAYLOADS, PERIODS, ROOT
from drone import QuadParams
from drone.energy import Battery


def assess(rows):
    expected = {
        (round(b * 1000), round(m * 1000), s)
        for b, m, s in product(PACKS, PAYLOADS, PERIODS)
    }
    cases = []
    for row in rows:
        key = tuple(float(row[k]) for k in ("pack_g", "payload_g", "period_s"))
        if key not in expected:
            raise ValueError(f"configuration répétée ou inconnue {key}")
        expected.remove(key)
        pack, payload, seconds = key
        p = QuadParams(m=FRAME_KG + (pack + payload) / 1000)
        wh, budget = (float(row[k]) for k in ("energy_wh", "budget_wh"))
        if not (np.isfinite(wh) and np.isfinite(budget) and wh > 0 and budget > 0):
            raise ValueError("bilan non physique")
        # Approximation basse fidélité : vol stationnaire pendant la durée du circuit.
        b = Battery(pack / 1000)
        hover_w = p.m * p.g * p.km_ratio * p.hover_speed / b.efficiency + b.aux_w
        cases.append(
            {
                "pack_g": int(pack),
                "payload_g": int(payload),
                "period_s": int(seconds),
                "avg_w": 3600 * wh / seconds,
                "usable_min": budget * seconds / (60 * wh),
                "hover_bias_pct": 100 * (hover_w * seconds / (3600 * wh) - 1),
            }
        )
    if expected:
        raise ValueError("campagne incomplète")
    return cases


def choose(cases, minutes):
    """Plus petite masse satisfaisant le budget dans les neuf scénarios de chaque pack."""
    if not np.isfinite(minutes) or minutes <= 0:
        raise ValueError("durée cible invalide")
    for mass in sorted({c["pack_g"] for c in cases}):
        if min(c["usable_min"] for c in cases if c["pack_g"] == mass) >= minutes:
            return mass
    return None


def plot(rows, path):
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 2, figsize=(10, 4), layout="constrained")
    for pack, color in zip(PACKS, ["#126259", "#245f9f", "#ba4f22"]):
        group = [r for r in rows if r["pack_g"] == round(pack * 1000)]
        for ax, metric in zip(axes, ("avg_w", "usable_min")):
            x = sorted({r["payload_g"] for r in group})
            y = [[r[metric] for r in group if r["payload_g"] == m] for m in x]
            ax.plot(
                x, np.mean(y, axis=1), "o-", label=f"{pack * 1000:.0f} g", color=color
            )
            ax.fill_between(
                x, np.min(y, axis=1), np.max(y, axis=1), color=color, alpha=0.16
            )
            ax.set_xticks(x)
            ax.set_xlabel("Masse ajoutée (g)")
            ax.grid(axis="y", alpha=0.25)
    axes[0].set_ylabel("Puissance électrique modélisée (W)")
    axes[1].set_ylabel("Durée équivalente (min)")
    axes[0].legend(title="Batterie fictive", fontsize=8)
    fig.suptitle("Circuit simulé en huit | Moyenne de trois périodes (5, 7 et 9 s)")
    fig.savefig(path, dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--minutes", type=float, default=10.0)
    parser.add_argument("--dir", type=Path, default=ROOT / "results")
    args = parser.parse_args()
    with (args.dir / "energy.csv").open() as f:
        rows = assess(csv.DictReader(f))
    with (args.dir / "energy_design.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=rows[0].keys(), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    print(
        "Masse minimale parmi les packs satisfaisant tous les scénarios (g) :",
        choose(rows, args.minutes),
    )
    for pack in PACKS:
        group = [r for r in rows if r["pack_g"] == round(pack * 1000)]
        print(
            f"{pack * 1000:.0f} g, minimum {min(c['usable_min'] for c in group):.3f} min"
        )
    print(
        "Écart maximal de l'approximation stationnaire (%)",
        max(abs(c["hover_bias_pct"]) for c in rows),
    )
    plot(rows, args.dir / "energy.png")
