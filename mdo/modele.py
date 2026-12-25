"""Quatre disciplines couplées, indépendantes de GEMSEO et d'OpenMDAO.

Unités SI, sauf la capacité (Ah), l'autonomie (min) et l'énergie (Wh).
Le point de référence reprend le dépôt : 1 kg, 760 g sans batterie, kf = 1e-5,
km_ratio = 0,016, 900 rad/s. Les lois de masse sont des hypothèses.
"""

from abc import ABC, abstractmethod
from dataclasses import dataclass

import numpy as np

from drone import QuadParams
from drone.energy import Battery

REF, BAT = QuadParams(), Battery(0.24)
D_REF, CELLS_REF, V_CELL = 0.254, 4, 3.7
BOUNDS = {"d": (0.18, 0.33), "cap": (1.0, 10.0)}
CELLS = (3, 4, 5, 6)
START = {"d": 0.254, "cap": 4.0}
COUPLINGS = ("m_struct", "m_motors", "m_esc", "m_pack", "m_tot")


@dataclass(frozen=True)
class Hypotheses:
    fixed_kg: float = 0.0  # calculé par calibrer()
    struct_kg: float = 0.28  # structure au point de référence
    motor_kg: float = 0.055  # un moteur au couple de référence
    esc_kg_a: float = 0.0015  # variateurs, par ampère maximal
    cell_kg: float = 0.008  # boîtier et connexions, par élément
    r_ohm_ah: float = 0.015  # résistance d'un élément x capacité
    c_rate: float = 20.0  # courant maximal / capacité
    thrust_ratio: float = 2.0  # poussée maximale / poids


def rotor(d):
    """Similitude à coefficients constants : kf en D^4, km/kf en D."""
    s = d / D_REF
    return REF.kf * s**4, REF.km_ratio * s


def current(p, v0, r):
    """Plus petite solution de p = v0 i - r i^2."""
    return 2 * p / (v0 + np.sqrt(v0**2 - 4 * r * p))


class Discipline(ABC):
    """Fonction explicite et sa jacobienne par pas complexe."""

    inputs: tuple
    outputs: tuple

    def __init__(self, cells, hyp):
        self.cells, self.hyp = cells, hyp
        self.n_eval = self.n_jac = 0

    @abstractmethod
    def model(self, **x):
        """Renvoie les sorties dans l'ordre de `outputs`."""

    def compute(self, x):
        self.n_eval += 1
        return dict(zip(self.outputs, self.model(**{k: x[k] for k in self.inputs})))

    def jacobian(self, x):
        self.n_jac += 1
        x = {k: complex(x[k]) for k in self.inputs}
        jac = {}
        for name in self.inputs:
            y = self.model(**(x | {name: x[name] + 1e-30j}))
            for out, value in zip(self.outputs, y):
                jac[out, name] = np.imag(value) / 1e-30
        return jac


class Structure(Discipline):
    inputs, outputs = ("d", "m_tot"), ("m_struct",)

    def model(self, d, m_tot):
        return (self.hyp.struct_kg * d / D_REF * m_tot / REF.m,)


class Propulsion(Discipline):
    inputs = ("d", "m_tot")
    outputs = ("m_motors", "p_hover", "p_max", "w_req")

    def model(self, d, m_tot):
        kf, km = rotor(d)
        n, weight = self.hyp.thrust_ratio, m_tot * REF.g
        omega = np.sqrt(weight / (4 * kf))
        torque_ref = REF.km_ratio * REF.f_max
        motors = 4 * self.hyp.motor_kg * (km * n * weight / 4) / torque_ref
        shaft = weight * km * omega
        return (
            motors,
            shaft / BAT.efficiency + BAT.aux_w,
            n**1.5 * shaft / BAT.efficiency + BAT.aux_w,
            np.sqrt(n) * omega,
        )


class Energie(Discipline):
    inputs = ("cap", "p_hover", "p_max", "w_req")
    outputs = ("m_pack", "m_esc", "endurance", "g_current", "g_speed")

    def model(self, cap, p_hover, p_max, w_req):
        h, v0 = self.hyp, self.cells * V_CELL
        r = self.cells * h.r_ohm_ah / cap
        i_hover, i_max = current(p_hover, v0, r), current(p_max, v0, r)
        w_max = REF.w_max * (v0 - r * i_max) / (CELLS_REF * V_CELL)
        return (
            v0 * cap / BAT.specific_wh_kg + self.cells * h.cell_kg,
            h.esc_kg_a * i_max,
            60 * BAT.usable * cap / i_hover,
            i_max / (h.c_rate * cap) - 1,  # <= 0
            w_req / w_max - 1,  # <= 0
        )


class Masse(Discipline):
    inputs = ("m_struct", "m_motors", "m_esc", "m_pack")
    outputs = ("m_tot",)

    def model(self, m_struct, m_motors, m_esc, m_pack):
        return (self.hyp.fixed_kg + m_struct + m_motors + m_esc + m_pack,)


def calibrer(**kw):
    """Masse fixe telle que le drone de 1 kg pèse 760 g sans sa batterie."""
    h = Hypotheses(**kw)
    prop = Propulsion(CELLS_REF, h).compute({"d": D_REF, "m_tot": REF.m})
    cap = 0.24 * BAT.specific_wh_kg / (CELLS_REF * V_CELL)
    esc = Energie(CELLS_REF, h).compute({"cap": cap} | prop)["m_esc"]
    fixed = 0.76 - h.struct_kg - prop["m_motors"] - esc
    return Hypotheses(**(kw | {"fixed_kg": float(fixed)}))


def disciplines(cells, hyp=None):
    hyp = hyp or calibrer()
    return [c(cells, hyp) for c in (Structure, Propulsion, Energie, Masse)]


def equilibre(d, cap, cells, hyp=None, tol=1e-13):
    """Point fixe sur la masse, sans GEMSEO ni OpenMDAO. Accepte des tableaux."""
    x = {"d": d, "cap": cap, "m_tot": REF.m + 0 * d * cap}
    chain = disciplines(cells, hyp)
    for _ in range(500):
        old = x["m_tot"]
        for disc in chain:
            x |= disc.compute(x)
        if not np.all(np.isfinite(x["m_tot"])):
            raise ArithmeticError("masse non finie")
        if np.max(np.abs(x["m_tot"] - old)) < tol:
            return x
    raise ArithmeticError("point fixe non convergé")
