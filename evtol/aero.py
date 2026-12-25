"""Aile en incompressible : ligne portante (basse fidélité) et réseau de tourbillons (VLM).

Profils minces, fluide parfait, écoulement attaché. Compatible avec le pas complexe.
"""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Wing:
    span: float
    root: float
    tip: float
    sweep_le: float = 0.0  # flèche du bord d'attaque [rad]
    x: float = 0.0  # bord d'attaque à l'emplanture [m]
    z: float = 0.0

    @property
    def area(self):
        return self.span * (self.root + self.tip) / 2

    @property
    def mac(self):
        t = self.tip / self.root
        return 2 / 3 * self.root * (1 + t + t**2) / (1 + t)


def trapeze(area, ar, taper=0.6, **kw):
    """Aile sans flèche au quart de corde."""
    span = (area * ar) ** 0.5
    root = 2 * area / (span * (1 + taper))
    sweep = np.arctan(0.25 * root * (1 - taper) / (span / 2))
    return Wing(span, root, taper * root, sweep, **kw)


def lifting_line(wing, n=40, chord=None):
    """Série de Glauert. Renvoie la pente de portance (1/rad) et le facteur d'Oswald e."""
    k = np.arange(1, 2 * n, 2)  # répartition symétrique : termes impairs
    th = (np.arange(n) + 0.5) * np.pi / (2 * n)
    y = np.cos(th)
    c = wing.root + (wing.tip - wing.root) * y if chord is None else chord(y)
    mu = c * 2 * np.pi / (4 * wing.span)
    s = np.sin(np.outer(th, k))
    a = np.linalg.solve(s * (np.outer(mu, k) + np.sin(th)[:, None]), mu * np.sin(th))
    area = wing.area if chord is None else wing.span * np.pi / 4 * chord(0.0)
    cla = np.pi * wing.span**2 / area * a[0]
    return cla, 1 / np.sum(k * (a / a[0]) ** 2)


def _mesh(w, nx, ny):
    """Panneaux de -b/2 à b/2, resserrés vers les extrémités."""
    th = np.linspace(0, np.pi, 4 * ny + 1)
    eta = -np.cos(th[::2])
    mid = -np.cos(th[1::2])  # milieu en angle, pas en envergure : évite e > 1

    def section(t):
        t = np.sqrt(t**2)
        return w.x + t * w.span / 2 * np.tan(w.sweep_le), w.root + (w.tip - w.root) * t

    y, (le, c), (le_c, c_c) = eta * w.span / 2, section(eta), section(mid)
    row = np.arange(nx)[:, None]
    xb = le + (row + 0.25) * c / nx  # tourbillon lié au quart de chaque panneau
    a = np.stack([xb[:, :-1], np.broadcast_to(y[:-1], xb[:, :-1].shape), w.z + 0 * xb[:, :-1]], -1)
    b = np.stack([xb[:, 1:], np.broadcast_to(y[1:], xb[:, 1:].shape), w.z + 0 * xb[:, 1:]], -1)
    xc = le_c + (row + 0.75) * c_c / nx  # condition de glissement aux trois quarts
    ctrl = np.stack([xc, np.broadcast_to(mid * w.span / 2, xc.shape), w.z + 0 * xc], -1)
    return a.reshape(-1, 3), b.reshape(-1, 3), ctrl.reshape(-1, 3)


def _downwash(p, a, b):
    """Vitesse verticale en p de fers à cheval unitaires a -> b, sillage selon +x."""
    r1, r2 = p[:, None] - a, p[:, None] - b
    n1, n2 = np.sqrt((r1**2).sum(-1)), np.sqrt((r2**2).sum(-1))
    dot = (r1 * r2).sum(-1)
    cz = r1[..., 0] * r2[..., 1] - r1[..., 1] * r2[..., 0]
    bound = cz * (n1 + n2) / (n1 * n2 * (n1 * n2 + dot))

    def leg(r, n):
        return -r[..., 1] / (n * (n - r[..., 0]))

    return (bound + leg(r1, n1) - leg(r2, n2)) / (4 * np.pi)


def vlm(wings, nx=6, ny=16, x_ref=0.0, c_ref=None):
    """Réponse à une incidence unitaire. Coefficients rapportés à la première surface."""
    parts = [_mesh(w, nx, ny) for w in wings]
    a, b, ctrl = (np.concatenate([p[i] for p in parts]) for i in range(3))
    # Signe : une circulation positive porte vers le haut et crée une déflexion négative.
    gamma = np.linalg.solve(-_downwash(ctrl, a, b), np.ones(len(a)))
    dy = b[:, 1] - a[:, 1]
    s, c_ref = wings[0].area, c_ref or wings[0].mac
    lift = 2 * gamma * dy / s
    cla = lift.sum()
    cma = -(lift * ((a[:, 0] + b[:, 0]) / 2 - x_ref)).sum() / c_ref
    out = {"cla": cla, "cma": cma, "x_np": x_ref - c_ref * cma / cla}
    if len(wings) == 1:  # traînée induite dans le plan de Trefftz
        g = gamma.reshape(nx, -1).sum(0)
        y1, y2, d = a[: 2 * ny, 1], b[: 2 * ny, 1], dy[: 2 * ny]
        yc = ctrl[: 2 * ny, 1][:, None]
        w = ((1 / (yc - y1) - 1 / (yc - y2)) * g).sum(1) / (2 * np.pi)
        cdi = (g * w * d).sum() / s
        out["e"] = cla**2 / (np.pi * wings[0].span ** 2 / s * cdi)
    return out
