"""Trajectoires de référence : chaque objet appelé en t renvoie Ref(p, v, a, yaw).

Donner aussi v et a (et pas seulement la position) permet au contrôleur
d'anticiper (« feedforward ») au lieu de seulement corriger l'erreur.
"""
from dataclasses import dataclass, field

import numpy as np


@dataclass
class Ref:
    p: np.ndarray
    v: np.ndarray = field(default_factory=lambda: np.zeros(3))
    a: np.ndarray = field(default_factory=lambda: np.zeros(3))
    yaw: float = 0.0


class Hover:
    """Point fixe (ou échelon si on change de point en cours de route)."""
    def __init__(self, point, yaw=0.0):
        self.point, self.yaw = np.asarray(point, float), yaw

    def __call__(self, t):
        return Ref(self.point.copy(), yaw=self.yaw)


class MinJerk:
    """Segment p0 -> p1 entre t0 et t0+T, à secousse minimale (polynôme de degré 5)."""
    def __init__(self, p0, p1, t0, T, yaw0=0.0, yaw1=0.0):
        self.p0, self.p1 = np.asarray(p0, float), np.asarray(p1, float)
        self.t0, self.T, self.yaw0, self.yaw1 = t0, T, yaw0, yaw1

    def __call__(self, t):
        tau = np.clip((t - self.t0) / self.T, 0.0, 1.0)
        s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
        ds = (30 * tau**2 - 60 * tau**3 + 30 * tau**4) / self.T
        dds = (60 * tau - 180 * tau**2 + 120 * tau**3) / self.T**2
        d = self.p1 - self.p0
        return Ref(self.p0 + s * d, ds * d, dds * d, self.yaw0 + s * (self.yaw1 - self.yaw0))


class Waypoints:
    """Mission : suite de points (x, y, z, lacet) reliés par des segments MinJerk, avec pause à chaque point."""
    def __init__(self, points, seg_time=3.0, hold=1.0, t0=0.0):
        self.segments = []
        t = t0
        for a, b in zip(points[:-1], points[1:]):
            self.segments.append(MinJerk(a[:3], b[:3], t, seg_time, a[3], b[3]))
            t += seg_time + hold
        self.t_end = t

    def __call__(self, t):
        for seg in self.segments:
            if t < seg.t0 + seg.T:
                return seg(t)
        return self.segments[-1](t)


class Figure8:
    """Huit (lemniscate de Gerono) : x = ax·sin φ, y = ay·sin 2φ, à hauteur constante.

    La vitesse de phase φ̇ monte progressivement de 0 à ω pendant `ramp` secondes
    pour éviter un saut de vitesse au départ.
    """
    def __init__(self, center, ax=2.0, ay=1.0, period=8.0, t0=0.0, ramp=2.0):
        self.c, self.ax, self.ay = np.asarray(center, float), ax, ay
        self.w, self.t0, self.ramp = 2 * np.pi / period, t0, ramp

    def _phase(self, t):
        t = t - self.t0
        if t <= 0:
            return 0.0, 0.0, 0.0
        if t < self.ramp:
            u = t / self.ramp
            return (self.w * self.ramp * (u**3 - u**4 / 2),
                    self.w * (3 * u**2 - 2 * u**3),
                    self.w * (6 * u - 6 * u**2) / self.ramp)
        return self.w * self.ramp / 2 + self.w * (t - self.ramp), self.w, 0.0

    def __call__(self, t):
        ph, dph, ddph = self._phase(t)
        s1, c1, s2, c2 = np.sin(ph), np.cos(ph), np.sin(2 * ph), np.cos(2 * ph)
        p = self.c + np.array([self.ax * s1, self.ay * s2, 0.0])
        v = np.array([self.ax * c1 * dph, 2 * self.ay * c2 * dph, 0.0])
        a = np.array([-self.ax * s1 * dph**2 + self.ax * c1 * ddph,
                      -4 * self.ay * s2 * dph**2 + 2 * self.ay * c2 * ddph, 0.0])
        return Ref(p, v, a)


class Sequence:
    """Enchaîne des trajectoires : [(t_debut, traj), ...]."""
    def __init__(self, parts):
        self.parts = sorted(parts, key=lambda x: x[0])

    def __call__(self, t):
        current = self.parts[0][1]
        for t_start, traj in self.parts:
            if t >= t_start:
                current = traj
        return current(t)
