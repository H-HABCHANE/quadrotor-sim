"""Lance les exercices de panne de la centrale C++ et trace ce que lirait le pilote."""

import json
import subprocess
import tempfile
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).parent
SRC, RES = ROOT / "avionique", ROOT / "results"
TITLES = {
    "pitot_montee": "Pitot et drain bouchés, montée",
    "pitot_draine": "Pitot bouché, drain ouvert, palier",
    "statique_descente": "Prise statique bouchée, descente",
}


def main():
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / "scenarios"
        subprocess.run(["g++", "-std=c++17", "-O2", f"-I{SRC}/include", f"{SRC}/src/centrale.cpp",
                        f"{SRC}/src/scenarios.cpp", "-o", exe], check=True)
        subprocess.run([exe, RES], check=True)
    summary = {}
    fig, axes = plt.subplots(2, 3, figsize=(13, 6.2), sharex=True, layout="constrained")
    for j, (name, title) in enumerate(TITLES.items()):
        d = np.genfromtxt(RES / f"avionique_{name}.csv", delimiter=",", names=True)
        end = d[-1]
        alerts = {c: d["t"][d[c] == 1] for c in ("alerte_vitesse", "alerte_altitude")}
        delay = {c: float(t[0] - 60) if t.size else None for c, t in alerts.items()}
        summary[name] = {
            "cas_vraie_kt": float(end["cas_vraie_kt"]),
            "cas_lue_fin_kt": round(float(end["cas1_kt"]), 1) if end["cas1_statut"] == 3 else None,
            "altitude_vraie_fin_ft": float(end["altitude_vraie_ft"]),
            "altitude_lue_fin_ft": round(float(end["altitude1_ft"]), 1),
            "alerte_vitesse_s": delay["alerte_vitesse"],
            "alerte_altitude_s": delay["alerte_altitude"],
        }
        shown = np.where(d["cas1_statut"] == 3, d["cas1_kt"], np.nan)
        for ax, true, read in ((axes[0, j], d["cas2_kt"], shown), (axes[1, j], d["altitude2_ft"], d["altitude1_ft"])):
            ax.plot(d["t"], true, color="#1f5fa8", lw=2, label="voie 2, saine")
            ax.plot(d["t"], read, color="#c8501e", lw=2, ls="--", label="voie 1, en panne")
            ax.axvline(60, color="0.6", lw=1)
            ax.grid(alpha=0.25)
        for ax, c in ((axes[0, j], "alerte_vitesse"), (axes[1, j], "alerte_altitude")):
            if alerts[c].size:
                ax.axvline(alerts[c][0], color="black", lw=1, ls=":", label="alerte")
        axes[0, j].set_title(title, fontsize=11)
        axes[0, j].set_ylim(0, 460)
        axes[1, j].set_ylim(8000, 22000)
        axes[1, j].set_xlabel("temps (s), panne à 60 s")
    axes[0, 0].set_ylabel("vitesse conventionnelle (kt)")
    axes[1, 0].set_ylabel("altitude-pression (ft)")
    axes[0, 0].legend(loc="lower right", fontsize=9)
    fig.savefig(RES / "avionique.png", dpi=130)
    (RES / "avionique.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n")
    print(json.dumps(summary, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
