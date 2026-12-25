"""Bilans sur journaux du simulateur uniquement (unités SI, énergie en Wh)."""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Battery:
    mass_kg: float
    specific_wh_kg: float = 160.0
    usable: float = 0.80
    efficiency: float = 0.80
    aux_w: float = 4.0

    def __post_init__(self):
        if not all(np.isfinite(v) for v in vars(self).values()):
            raise ValueError("paramètre non fini")
        if min(self.mass_kg, self.specific_wh_kg) <= 0 or self.aux_w < 0:
            raise ValueError("masse, énergie ou puissance invalide")
        if not 0 < self.efficiency <= 1 or not 0 < self.usable <= 1:
            raise ValueError("rendement et fraction utilisable dans ]0, 1]")

    @property
    def budget_wh(self):
        return self.mass_kg * self.specific_wh_kg * self.usable


def power(params, battery, omega_rad_s):
    """Chaque moteur consomme même si les couples de lacet se compensent."""
    omega = np.asarray(omega_rad_s, dtype=float)
    if omega.ndim != 2 or omega.shape[1] != 4 or not np.isfinite(omega).all():
        raise ValueError("on attend quatre vitesses finies par instant")
    if np.any(omega < 0) or np.any(omega > params.w_max + 1e-8):
        raise ValueError("vitesse moteur hors enveloppe")
    torque = params.km_ratio * params.kf * params.motor_eff * omega**2
    return (torque * omega).sum(axis=1) / battery.efficiency + battery.aux_w


def integrate(t, watts):
    """Intégrale trapézoïdale sur instants éventuellement non uniformes."""
    t, watts = np.asarray(t, dtype=float), np.asarray(watts, dtype=float)
    if t.ndim != 1 or watts.shape != t.shape or len(t) < 2:
        raise ValueError("série incomplète")
    if not np.isfinite(t).all() or not np.isfinite(watts).all():
        raise ValueError("échantillon non fini")
    dt = np.diff(t)
    if (dt <= 0).any() or (watts < 0).any():
        raise ValueError("temps non croissant ou puissance négative")
    return float(np.dot(dt, watts[1:] + watts[:-1]) / 7200)


def split_energy(times, watts, boundary):
    """Ventiler l'énergie sans perdre le pas qui traverse la fin de rampe."""
    times = np.asarray(times, dtype=float)
    watts = np.asarray(watts, dtype=float)
    total = integrate(times, watts)
    if not times[0] < boundary < times[-1]:
        raise ValueError("frontière de phase hors du journal")
    left = times < boundary
    right = times > boundary
    p = np.interp(boundary, times, watts)
    ramp_wh = integrate(np.append(times[left], boundary), np.append(watts[left], p))
    tour_wh = integrate(
        np.insert(times[right], 0, boundary), np.insert(watts[right], 0, p)
    )
    if not np.isclose(ramp_wh + tour_wh, total, atol=1e-12, rtol=1e-11):
        raise ArithmeticError("bilan des phases incohérent")
    return ramp_wh, tour_wh
