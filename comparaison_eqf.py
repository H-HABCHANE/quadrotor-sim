"""Banc d'essai commun : ESKF contre filtre équivariant (EqF), deux symétries.

Les trois filtres reçoivent exactement les mêmes mesures (IMU biaisée 500 Hz, GPS 10 Hz,
baromètre, compas) et la même erreur initiale. Seule change la représentation de l'erreur :

    ESKF     erreur locale : (δp, δv, δθ corps, δb)          ~ symétrie SO(3) × ℝ¹²
    EqF-DP   SE₂(3) × ℝ⁶ : erreur de navigation invariante, biais dans le repère corps
    EqF-TG   SE₂(3) ⋉ se₂(3) : erreur de biais elle aussi transportée par la géométrie
    EqF-G    SE₂(3) × ℝ⁶ avec l'action T ↦ C⁻¹T : erreur à gauche T̂⁻¹T (repère corps)

Deux cas :
  A. « nominal »  : erreurs initiales tirées dans la covariance initiale (0,5 m, 0,1 m/s, 5°), avec compas.
  B. « alignement » : SANS compas, erreur de cap initiale de 30° à 170° ; le cap n'est observable
     que par le GPS pendant que le drone accélère (alignement en mouvement).

    python comparaison_eqf.py            # ~3 min sur 8 cœurs
    python comparaison_eqf.py -n 5       # rapide
"""
import argparse
import json
import os
from concurrent.futures import ProcessPoolExecutor

import numpy as np

from drone import CascadeController, QuadParams, Quadrotor, simulate
from drone.equivariant import EqF, so3_exp, so3_log
from drone.estimation import ESKF
from drone.rotations import quat_to_rot, rot_to_quat
from drone.sensors import GPS, Sensors
from drone.trajectory import Figure8, Hover, Sequence

H, DT, T_END = 1.5, 0.002, 30.0
TRAJ = Sequence([(0, Hover([0, 0, H])), (3, Figure8([0, 0, H], ax=2.0, ay=1.0, period=8.0, t0=3))])
FILTRES = ["ESKF", "EqF-DP", "EqF-TG", "EqF-G"]
CAPS = [30, 60, 90, 135, 170]
SIG_NAV = np.r_[np.full(3, 0.5), np.full(3, 0.1)]


class CapteursEnregistres(Sensors):
    """Capteurs qui gardent aussi la valeur vraie des biais (pour mesurer l'erreur d'estimation)."""

    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.biais = []

    def read(self, *a, **k):
        m = super().read(*a, **k)
        self.biais.append((self.b_g.copy(), self.b_a.copy()))
        return m


def vol(seed):
    p = QuadParams()
    quad = Quadrotor(p)
    s = CapteursEnregistres(GPS, seed=seed)
    log = simulate(quad, CascadeController(p), TRAJ, T_END, x0=quad.initial_state((0, 0, H)), sensors=s)
    log["bg"] = np.array([b[0] for b in s.biais])
    log["ba"] = np.array([b[1] for b in s.biais])
    return log


def creer(nom, cfg, p0, v0, R0, P_nav):
    """Même état initial et même covariance initiale (exprimée en (δp, δv, φ monde)) pour tous."""
    q0 = rot_to_quat(R0)
    if nom == "ESKF":
        f = ESKF(cfg, p0=p0, q0=q0)
        J = np.zeros((9, 9)); J[0:6, 0:6] = np.eye(6); J[6:9, 6:9] = R0.T       # δθ = R̂ᵀ φ
        f.P[0:9, 0:9] = J @ P_nav @ J.T
    else:
        f = EqF(cfg, p0=p0, q0=q0, symetrie=nom.split("-")[1], P0_nav=np.eye(9))
        f.v = np.array(v0, float)
        f.P = f._P_depuis_navigation(P_nav, f._Pb)
    f.v = np.array(v0, float)
    return f


def erreur_et_nees(nom, f, R, v, p, bg, ba):
    if nom == "ESKF":
        e = np.r_[p - f.p, v - f.v, so3_log(quat_to_rot(f.q).T @ R), ba - f.ba, bg - f.bg]
        return float(e @ np.linalg.solve(f.P, e)) / 15
    e, P = f.erreur_physique(R, v, p, bg, ba)
    return float(e @ np.linalg.solve(P, e)) / 15


def rejouer_vol(seed):
    """Simule un vol, puis rejoue ses mesures dans tous les cas (mêmes mesures pour tous les filtres)."""
    log = vol(seed)
    return [rejouer(log, "nominal", seed, 0)] + [rejouer(log, "alignement", seed, c) for c in CAPS]


def rejouer(log, cas, seed, cap):
    rng = np.random.default_rng(1000 * seed + cap)
    meas = log["meas"]
    if cas == "alignement":
        meas = [{k: v for k, v in m.items() if k != "yaw"} for m in meas]
        sig_att = np.radians([5, 5, 90])
        phi0 = np.r_[rng.normal(0, np.radians(3), 2), np.radians(cap) * rng.choice([-1, 1])]
    else:
        sig_att = np.radians([5, 5, 5])
        phi0 = rng.normal(0, 1, 3) * sig_att
    P_nav = np.diag(np.r_[SIG_NAV, sig_att]**2)
    d = rng.normal(0, 1, 6) * SIG_NAV
    Rt0 = quat_to_rot(log["q"][0])
    R0 = so3_exp(-phi0) @ Rt0                       # R_vrai = exp(φ) R̂  =>  R̂ = exp(−φ) R_vrai
    p0, v0 = log["p"][0] - d[:3], log["v"][0] - d[3:]
    filtres = {n: creer(n, GPS, p0, v0, R0, P_nav) for n in FILTRES}
    out = {n: {"att": [], "pos": [], "bg": [], "nees": []} for n in FILTRES}
    for k, m in enumerate(meas):
        R, v, p = quat_to_rot(log["q"][k]), log["v"][k], log["p"][k]
        for n, f in filtres.items():
            f.correct(m)
            if k % 5 == 0:
                o = out[n]
                o["att"].append(np.degrees(np.linalg.norm(so3_log(R @ quat_to_rot(f.q).T))))
                o["pos"].append(np.linalg.norm(p - f.p))
                o["bg"].append(np.degrees(np.linalg.norm(log["bg"][k] - f.bg)))
                o["nees"].append(erreur_et_nees(n, f, R, v, p, log["bg"][k], log["ba"][k]))
            f.predict(m["acc"], m["gyro"], DT)
    return cas, seed, cap, {n: {k: np.array(v) for k, v in o.items()} for n, o in out.items()}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-n", type=int, default=20, help="vols par cas")
    args = ap.parse_args()
    out_dir = os.path.join("results", "eqf")
    os.makedirs(out_dir, exist_ok=True)
    with ProcessPoolExecutor() as ex:
        res = [r for rr in ex.map(rejouer_vol, range(args.n)) for r in rr]
    t = np.arange(len(res[0][3]["ESKF"]["att"])) * 5 * DT

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    couleurs = {"ESKF": "#c0504d", "EqF-DP": "#4f81bd", "EqF-TG": "#2a9d4b", "EqF-G": "#8e44ad"}
    bilan = {}

    # --- cas A : nominal ---
    nom = [r for r in res if r[0] == "nominal"]
    fig, ax = plt.subplots(1, 3, figsize=(15, 4))
    bilan["nominal"] = {}
    for n in FILTRES:
        att = np.array([r[3][n]["att"] for r in nom]); pos = np.array([r[3][n]["pos"] for r in nom])
        bg = np.array([r[3][n]["bg"] for r in nom]); nees = np.array([r[3][n]["nees"] for r in nom])
        reg = t >= 5
        bilan["nominal"][n] = dict(
            attitude_rms_deg=float(np.sqrt(np.mean(att[:, reg]**2))),
            position_rms_m=float(np.sqrt(np.mean(pos[:, reg]**2))),
            biais_gyro_final_deg_s=float(np.mean(bg[:, -1])),
            nees_moyen_par_dimension=float(np.mean(nees[:, reg])))
        ax[0].plot(t, np.median(att, 0), color=couleurs[n], label=n)
        ax[1].plot(t, np.median(bg, 0), color=couleurs[n], label=n)
        ax[2].plot(t, np.mean(nees, 0), color=couleurs[n], label=n)
    ax[0].set(title="Erreur d'attitude (médiane)", xlabel="t [s]", ylabel="°", yscale="log")
    ax[1].set(title="Erreur sur le biais du gyromètre (médiane)", xlabel="t [s]", ylabel="°/s", yscale="log")
    ax[2].axhline(1, color="k", ls="--", lw=0.8)
    ax[2].set(title="NEES moyen / dimension (1 = cohérent)", xlabel="t [s]", yscale="log")
    for a in ax:
        a.grid(alpha=0.3); a.legend()
    fig.suptitle(f"Cas A — initialisation nominale, avec compas ({len(nom)} vols, mêmes mesures pour les 4 filtres)")
    fig.tight_layout(); fig.savefig(os.path.join(out_dir, "nominal.png"), dpi=120); plt.close(fig)

    # --- cas B : alignement sans compas ---
    fig, ax = plt.subplots(2, len(CAPS), figsize=(4 * len(CAPS), 7), sharex=True)
    bilan["alignement"] = {}
    for j, c in enumerate(CAPS):
        rr = [r for r in res if r[0] == "alignement" and r[2] == c]
        bilan["alignement"][c] = {}
        for n in FILTRES:
            att = np.array([r[3][n]["att"] for r in rr]); nees = np.array([r[3][n]["nees"] for r in rr])
            conv = att < 2.0
            # temps de convergence : premier instant après lequel l'erreur reste sous 2°
            tc = []
            for a in conv:
                if not a[-1]:
                    tc.append(np.inf)
                else:
                    ko = np.flatnonzero(~a)
                    tc.append(0.0 if len(ko) == 0 else t[ko[-1] + 1])
            bilan["alignement"][c][n] = dict(
                attitude_finale_mediane_deg=float(np.median(att[:, -1])),
                vols_convergés=int(np.sum(att[:, -1] < 2.0)), vols=len(rr),
                temps_convergence_median_s=float(np.median(tc)),
                nees_moyen_par_dimension=float(np.mean(nees[:, t >= 20])))
            ax[0, j].plot(t, np.median(att, 0), color=couleurs[n], label=n)
            ax[0, j].fill_between(t, np.percentile(att, 10, 0), np.percentile(att, 90, 0), color=couleurs[n], alpha=0.12)
            ax[1, j].plot(t, np.mean(nees, 0), color=couleurs[n], label=n)
        ax[0, j].set(title=f"Erreur de cap initiale {c}°", yscale="log", ylabel="erreur d'attitude [°]")
        ax[1, j].axhline(1, color="k", ls="--", lw=0.8)
        ax[1, j].set(yscale="log", xlabel="t [s]", ylabel="NEES / dim")
        for a in ax[:, j]:
            a.axvline(3, color="gray", ls=":", lw=0.8); a.grid(alpha=0.3)
    ax[0, 0].legend()
    fig.suptitle("Cas B — alignement en mouvement SANS compas (GPS + baromètre) : médiane et 10–90 %")
    fig.tight_layout(); fig.savefig(os.path.join(out_dir, "alignement.png"), dpi=120); plt.close(fig)

    json.dump(bilan, open(os.path.join(out_dir, "bilan.json"), "w"), indent=2, ensure_ascii=False)
    print("Cas A (nominal) :")
    for n, d in bilan["nominal"].items():
        print(f"  {n:7s} attitude {d['attitude_rms_deg']:.3f}°  position {d['position_rms_m']:.3f} m  "
              f"biais gyro {d['biais_gyro_final_deg_s']:.3f} °/s  NEES/dim {d['nees_moyen_par_dimension']:.2f}")
    print("Cas B (alignement sans compas) : vols convergés (< 2°) / temps médian / attitude finale médiane / NEES")
    for c, dd in bilan["alignement"].items():
        print(f"  cap {c:3d}° : " + " | ".join(
            f"{n} {d['vols_convergés']}/{d['vols']} {d['temps_convergence_median_s']:.1f} s {d['attitude_finale_mediane_deg']:.2f}° "
            f"{d['nees_moyen_par_dimension']:.1f}" for n, d in dd.items()))


if __name__ == "__main__":
    main()
