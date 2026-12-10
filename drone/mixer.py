"""Mixeur : (poussée totale, couples) -> vitesses de consigne des 4 moteurs.

En cas de saturation, on garde en priorité les couples de roulis/tangage
(c'est ce qui empêche le drone de se retourner) : on décale d'abord la poussée,
puis on réduit le couple de lacet juste ce qu'il faut, et en dernier recours
on réduit roulis/tangage.
"""
import numpy as np


class Mixer:
    def __init__(self, params):
        self.p = params
        self.A_inv = np.linalg.inv(params.allocation)
        self.fmin, self.fmax = params.f_min, params.f_max

    def __call__(self, T, tau):
        f = self.A_inv @ np.array([T, tau[0], tau[1], tau[2]])
        if f.min() < self.fmin or f.max() > self.fmax:
            f = self._desaturate(T, tau)
        f = np.clip(f, self.fmin, self.fmax)
        return np.sqrt(f / self.p.kf)

    def _desaturate(self, T, tau):
        rng = self.fmax - self.fmin
        f_rp = self.A_inv @ np.array([0.0, tau[0], tau[1], 0.0])    # part roulis/tangage
        f_y = self.A_inv @ np.array([0.0, 0.0, 0.0, tau[2]])        # part lacet
        span = lambda f: f.max() - f.min()
        if span(f_rp) > rng:
            f_tau = f_rp * rng / span(f_rp)                          # dernier recours
        elif span(f_rp + f_y) > rng:
            lo, hi = 0.0, 1.0                                        # plus grand k tel que ça tienne
            for _ in range(20):
                k = (lo + hi) / 2
                lo, hi = (k, hi) if span(f_rp + k * f_y) <= rng else (lo, k)
            f_tau = f_rp + lo * f_y
        else:
            f_tau = f_rp + f_y
        base = np.clip(T / 4, self.fmin - f_tau.min(), self.fmax - f_tau.max())
        return base + f_tau
