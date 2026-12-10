"""Graphes et animation 3D à partir du journal renvoyé par simulate()."""

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter

from .rotations import quat_to_rot

def plot_results(log, title="", path=None):
    t = log["t"]
    fig, ax = plt.subplots(2, 2, figsize=(12, 7.5), sharex=True)
    fig.suptitle(title)
    for i, (name, c) in enumerate(zip("xyz", ["C0", "C1", "C2"])):
        ax[0, 0].plot(t, log["p"][:, i], c, label=f"{name}")
        ax[0, 0].plot(t, log["p_ref"][:, i], c + "--", lw=1)
    ax[0, 0].set(ylabel="position [m]", title="Position (tirets = consigne)")
    ax[0, 0].legend(loc="best")

    err = np.linalg.norm(log["p"] - log["p_ref"], axis=1)
    ax[0, 1].plot(t, 100 * err, "C3")
    ax[0, 1].set(ylabel="erreur [cm]", title="Erreur de position ‖p − p_ref‖")
    if np.any(np.linalg.norm(log["f_ext"], axis=1) > 0):
        ax2 = ax[0, 1].twinx()
        ax2.plot(t, log["f_ext"][:, 0], "k:", lw=1, label="vent Fx [N]")
        ax2.set_ylabel("force du vent [N]")
        ax2.legend(loc="upper right")

    for i, (name, c) in enumerate(zip(["roulis", "tangage", "lacet"], ["C0", "C1", "C2"])):
        ax[1, 0].plot(t, np.degrees(log["euler"][:, i]), c, label=name)
        ax[1, 0].plot(t, np.degrees(log["euler_sp"][:, i]), c + "--", lw=1)
    ax[1, 0].set(xlabel="temps [s]", ylabel="angle [°]", title="Attitude (tirets = consigne)")
    ax[1, 0].legend(loc="best")

    for i in range(4):
        ax[1, 1].plot(t, log["motors"][:, i], label=f"M{i + 1}")
    ax[1, 1].set(xlabel="temps [s]", ylabel="Ω [rad/s]", title="Vitesses des moteurs")
    ax[1, 1].legend(loc="best")
    for a in ax.flat:
        a.grid(True, alpha=0.3)
    fig.tight_layout()
    if path:
        fig.savefig(path, dpi=120)
    return fig

def _arms(p, q, L):
    """Extrémités des deux bras du X dans le repère monde."""
    R = quat_to_rot(q)
    d = L / np.sqrt(2)
    ends = np.array([[d, -d, 0], [-d, d, 0], [d, d, 0], [-d, -d, 0]]) @ R.T + p
    return ends, p + R[:, 0] * L * 0.8

def plot_3d(log, L=0.225, title="", path=None, n_drones=8):
    fig = plt.figure(figsize=(8, 7))
    ax = fig.add_subplot(projection="3d")
    ax.plot(*log["p_ref"].T, "k--", lw=1, label="consigne")
    ax.plot(*log["p"].T, "C0", lw=1.5, label="trajectoire")
    for k in np.linspace(0, len(log["t"]) - 1, n_drones).astype(int):
        ends, nose = _arms(log["p"][k], log["q"][k], L * 2)
        ax.plot(*ends[[0, 1]].T, "C3", lw=2)
        ax.plot(*ends[[2, 3]].T, "C3", lw=2)
        ax.plot(*np.array([log["p"][k], nose]).T, "C2", lw=2)
    _equal_axes(ax, np.vstack([log["p"], log["p_ref"]]))
    ax.set(xlabel="x [m]", ylabel="y [m]", zlabel="z [m]", title=title)
    ax.legend()
    if path:
        fig.savefig(path, dpi=120)
    return fig

def _equal_axes(ax, pts):
    c = (pts.max(0) + pts.min(0)) / 2
    r = max((pts.max(0) - pts.min(0)).max() / 2, 0.5) + 0.3
    ax.set_xlim(c[0] - r, c[0] + r)
    ax.set_ylim(c[1] - r, c[1] + r)
    ax.set_zlim(max(c[2] - r, 0), c[2] + r)

def animate(log, path, L=0.225, fps=20, title=""):
    """Animation 3D enregistrée en GIF (bras rouges, nez vert, traînée bleue)."""
    t = log["t"]
    idx = np.searchsorted(t, np.arange(0, t[-1], 1 / fps))
    fig = plt.figure(figsize=(6.5, 6))
    ax = fig.add_subplot(projection="3d")
    ax.plot(*log["p_ref"].T, "k--", lw=0.8)
    _equal_axes(ax, np.vstack([log["p"], log["p_ref"]]))
    ax.set(xlabel="x [m]", ylabel="y [m]", zlabel="z [m]")
    arm1, = ax.plot([], [], [], "C3", lw=3)
    arm2, = ax.plot([], [], [], "C3", lw=3)
    nose, = ax.plot([], [], [], "C2", lw=3)
    trail, = ax.plot([], [], [], "C0", lw=1.2)
    label = ax.set_title("")

    def update(j):
        k = idx[j]
        ends, n = _arms(log["p"][k], log["q"][k], L * 2)
        for line, seg in [(arm1, ends[[0, 1]]), (arm2, ends[[2, 3]]), (nose, np.array([log["p"][k], n])),
                          (trail, log["p"][max(0, k - 1500):k + 1])]:
            line.set_data(seg[:, 0], seg[:, 1])
            line.set_3d_properties(seg[:, 2])
        label.set_text(f"{title}   t = {t[k]:.1f} s")
        return arm1, arm2, nose, trail

    anim = FuncAnimation(fig, update, frames=len(idx), interval=1000 / fps)
    anim.save(path, writer=PillowWriter(fps=fps))
    plt.close(fig)


def plot_estimation(log, title="", path=None):
    """Vrai état vs état estimé par le filtre, avec la bande d'incertitude ±2σ du filtre."""
    t = log["t"]
    fig, ax = plt.subplots(2, 2, figsize=(12, 7.5), sharex=True)
    fig.suptitle(title)
    for i, (name, c) in enumerate(zip("xyz", ["C0", "C1", "C2"])):
        e = log["p_est"][:, i] - log["p"][:, i]
        ax[0, 0].plot(t, 100 * e, c, lw=0.8, label=f"{name}")
        if len(log["sigma"]):
            ax[0, 0].fill_between(t, -200 * log["sigma"][:, i], 200 * log["sigma"][:, i], color=c, alpha=0.12)
    ax[0, 0].set(ylabel="erreur [cm]", title="Erreur d'estimation de position (bande = ±2σ du filtre)")
    ax[0, 0].legend(loc="upper right")
    for i, (name, c) in enumerate(zip("xyz", ["C0", "C1", "C2"])):
        ax[0, 1].plot(t, 100 * (log["v_est"][:, i] - log["v"][:, i]), c, lw=0.8, label=name)
    ax[0, 1].set(ylabel="erreur [cm/s]", title="Erreur d'estimation de vitesse")
    ax[0, 1].legend(loc="upper right")
    for i, (name, c) in enumerate(zip(["roulis", "tangage", "lacet"], ["C0", "C1", "C2"])):
        d = np.degrees((log["euler_est"][:, i] - log["euler"][:, i] + np.pi) % (2 * np.pi) - np.pi)
        ax[1, 0].plot(t, d, c, lw=0.8, label=name)
    ax[1, 0].set(xlabel="temps [s]", ylabel="erreur [°]", title="Erreur d'estimation d'attitude")
    ax[1, 0].legend(loc="upper right")
    err = np.linalg.norm(log["p"] - log["p_ref"], axis=1)
    est = np.linalg.norm(log["p_est"] - log["p"], axis=1)
    ax[1, 1].plot(t, 100 * err, "C3", label="suivi : ‖p_vrai − p_ref‖")
    ax[1, 1].plot(t, 100 * est, "C7", lw=0.8, label="estimation : ‖p_estimé − p_vrai‖")
    ax[1, 1].set(xlabel="temps [s]", ylabel="[cm]", title="Erreur de suivi et part due à l'estimation")
    ax[1, 1].legend(loc="upper right")
    for a in ax.flat:
        a.grid(True, alpha=0.3)
    fig.tight_layout()
    if path:
        fig.savefig(path, dpi=120)
    return fig


def plot_filters(t, att_err, title="", path=None):
    fig, ax = plt.subplots(figsize=(10, 4.5))
    for (name, e), c in zip(att_err.items(), ["C2", "C1", "C7"]):
        ax.plot(t, e, c, lw=1, label=f"{name} (RMS {np.sqrt(np.mean(e**2)):.1f}°)")
    ax.set(xlabel="temps [s]", ylabel="erreur d'attitude [°]", title=title, yscale="log")
    ax.grid(True, which="both", alpha=0.3)
    ax.legend()
    fig.tight_layout()
    if path:
        fig.savefig(path, dpi=120)
    return fig
