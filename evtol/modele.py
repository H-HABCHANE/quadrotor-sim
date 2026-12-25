"""Disciplines couplées d'un eVTOL « lift + cruise » : quatre rotors, une hélice, une aile.

Unités SI. Les constantes de masse et de rendement sont des hypothèses de
prédimensionnement, pas des mesures.
"""

from dataclasses import dataclass

import numpy as np

import mdo.modele

from .aero import lifting_line, trapeze, vlm

RHO, G, NU = 1.225, 9.81, 1.48e-5
BOUNDS = {"area": (0.10, 1.0), "ar": (6.0, 16.0), "v": (12.0, 35.0)}
START = {"area": 0.35, "ar": 10.0, "v": 20.0}


@dataclass(frozen=True)
class Mission:
    payload: float = 0.5  # kg
    distance: float = 30e3  # m
    hover: float = 90.0  # s, décollage, transitions et atterrissage


@dataclass(frozen=True)
class Hyp:
    avionics: float = 0.35  # kg
    avionics_w: float = 10.0
    airframe: float = 0.14  # fuselage, poutres, empennage / masse totale
    skin: float = 0.9  # kg par m² d'aile
    # Longeron en carbone : contrainte admissible, masse volumique, section minimale
    sigma: float = 400e6
    rho_spar: float = 1600.0
    cap_min: float = 6e-6
    thickness: float = 0.10  # hauteur utile du longeron / corde
    cl_max: float = 1.3
    re_min: float = 150e3  # en dessous, cl_max et la plaque turbulente ne tiennent plus
    n_man: float = 3.8  # facteur de charge de manoeuvre
    gust: float = 7.5  # rafale verticale [m/s]
    disk_loading: float = 120.0  # N/m²
    fom: float = 0.65
    eta_lift: float = 0.80
    eta_cruise: float = 0.60  # hélice, moteur et variateur
    lift_kw_kg: float = 4.0
    cruise_kw_kg: float = 2.0
    wh_kg: float = 180.0
    usable: float = 0.80
    reserve: float = 0.15
    w_kg_max: float = 1500.0  # puissance massique maximale de la batterie
    parasite: float = 0.004  # rotors arrêtés et poutres, S.Cd [m²]
    wet_body: float = 0.30  # m²


def smooth_max(a, b, k=40.0):
    return (a + b + np.sqrt((a - b) ** 2 + 1 / k**2)) / 2


class Discipline(mdo.modele.Discipline):
    """Même interface que l'étude du quadricoptère, avec une mission en paramètre."""

    def __init__(self, mission, hyp):
        super().__init__(None, hyp)
        self.mission = mission


class Aerodynamique(Discipline):
    inputs = ("area", "ar", "v", "mtow")
    outputs = ("cla", "drag", "cl", "g_stall", "g_re")
    fidelity = "ligne portante"

    def model(self, area, ar, v, mtow):
        h = self.hyp
        wing = trapeze(area, ar)
        if self.fidelity == "VLM":
            r = vlm([wing], nx=3, ny=10)
            cla, e = r["cla"], r["e"]
        else:
            cla, e = lifting_line(wing, n=20)
        q = RHO * v**2 / 2
        cl = mtow * G / (q * area)

        def cf(length):  # plaque plane turbulente
            return 0.074 / (v * length / NU) ** 0.2

        # Aile et empennage (25 % de l'aile) : surface mouillée 2,04 S, forme 1,25.
        zero = 1.25 * area * 2.04 * 1.25 * cf(wing.mac) + 1.2 * h.wet_body * cf(1.0) + h.parasite
        drag = q * (zero + area * cl**2 / (np.pi * ar * e))
        # Vitesse de croisière supérieure à 1,3 fois la vitesse de décrochage.
        return cla, drag, cl, 1.3**2 * cl / h.cl_max - 1, 1 - v * wing.mac / NU / h.re_min


class Charges(Discipline):
    inputs = ("area", "ar", "v", "mtow", "cla")
    outputs = ("n_limit",)

    def model(self, area, ar, v, mtow, cla):
        """Manoeuvre ou rafale, avec le facteur d'atténuation de Pratt."""
        ws = mtow * G / area
        mu = 2 * ws / (RHO * (area / ar) ** 0.5 * cla * G)
        gust = 1 + 0.88 * mu / (5.3 + mu) * RHO * v * cla * self.hyp.gust / (2 * ws)
        return (smooth_max(gust, self.hyp.n_man),)


class Structure(Discipline):
    inputs = ("area", "ar", "mtow", "n_limit")
    outputs = ("m_wing",)

    def model(self, area, ar, mtow, n_limit):
        """Semelles calculées pour une portance elliptique et un coefficient de 1,5."""
        h, wing = self.hyp, trapeze(area, ar)
        t = np.linspace(0, 1, 41)
        half = wing.span / 2
        # Moment en t : intégrale de l(s)(s - t) pour l(s) elliptique, L/2 par demi-aile.
        shape = (2 + t**2) * np.sqrt(1 - t**2) / 3 - t * np.arccos(t)
        moment = 1.5 * n_limit * mtow * G / 2 * half * (4 / np.pi) * shape / 2
        height = h.thickness * (wing.root + (wing.tip - wing.root) * t)
        cap = h.cap_min + moment / (h.sigma * height)
        integral = ((cap[1:] + cap[:-1]) / 2).sum() * (t[1] - t[0]) * half
        return (h.skin * area + 4 * h.rho_spar * integral,)


class Propulsion(Discipline):
    inputs = ("v", "mtow", "drag")
    outputs = ("p_hover", "p_cruise", "m_motors")

    def model(self, v, mtow, drag):
        h, w = self.hyp, mtow * G
        hover = w * np.sqrt(h.disk_loading / (2 * RHO)) / (h.fom * h.eta_lift)
        cruise = drag * v / h.eta_cruise + h.avionics_w
        # Rotors dimensionnés pour deux fois le poids, hélice pour 1,5 fois la croisière.
        motors = 2**1.5 * hover / (1000 * h.lift_kw_kg) + 1.5 * cruise / (1000 * h.cruise_kw_kg)
        return hover + h.avionics_w, cruise, motors


class Energie(Discipline):
    inputs = ("v", "p_hover", "p_cruise")
    outputs = ("m_battery",)

    def model(self, v, p_hover, p_cruise):
        h, m = self.hyp, self.mission
        wh = (p_hover * m.hover + p_cruise * m.distance / v) / 3600
        energy = wh * (1 + h.reserve) / (h.usable * h.wh_kg)
        return (smooth_max(energy, p_hover / h.w_kg_max, k=400.0),)


class Masse(Discipline):
    inputs = ("m_wing", "m_motors", "m_battery")
    outputs = ("mtow",)

    def model(self, m_wing, m_motors, m_battery):
        # La cellule est une fraction de la masse totale : boucle résolue à la main.
        fixed = self.mission.payload + self.hyp.avionics
        return ((fixed + m_wing + m_motors + m_battery) / (1 - self.hyp.airframe),)


CHAIN = (Aerodynamique, Charges, Structure, Propulsion, Energie, Masse)


def disciplines(mission, hyp=None, fidelity="ligne portante"):
    chain = [c(mission, hyp or Hyp()) for c in CHAIN]
    chain[0].fidelity = fidelity
    return chain


def equilibre(x, mission, hyp=None, fidelity="ligne portante", tol=1e-11):
    """Point fixe sur la masse, sans OpenMDAO. Renvoie None s'il diverge."""
    y = dict(x) | {"mtow": 3.0}
    chain = disciplines(mission, hyp, fidelity)
    for _ in range(300):
        old = y["mtow"]
        for d in chain:
            y |= d.compute(y)
        if not np.isfinite(y["mtow"]) or y["mtow"] > 100:
            return None
        if abs(y["mtow"] - old) < tol:
            return y
    return None


def optimiser(mission, hyp=None, fidelity="ligne portante"):
    """Masse minimale au décollage avec OpenMDAO (MDF, SLSQP)."""
    import openmdao.api as om

    from mdo.avec_openmdao import Composant

    chain = disciplines(mission, hyp, fidelity)
    prob = om.Problem(reports=False)
    model = prob.model
    for name, (low, up) in BOUNDS.items():
        model.set_input_defaults(name, START[name])
        model.add_design_var(name, low, up, ref0=low, ref=up)
    for d in chain:
        model.add_subsystem(type(d).__name__.lower(), Composant(disc=d),
                            promotes_inputs=d.inputs, promotes_outputs=d.outputs)
    model.nonlinear_solver = om.NonlinearBlockGS(
        maxiter=300, atol=1e-10, rtol=1e-10, iprint=-1, err_on_non_converge=True
    )
    model.linear_solver = om.DirectSolver()
    model.add_objective("mtow")
    model.add_constraint("g_stall", upper=0.0)
    model.add_constraint("g_re", upper=0.0)
    prob.driver = om.ScipyOptimizeDriver(optimizer="SLSQP", tol=1e-9, maxiter=100, disp=False)
    prob.setup()
    prob.set_val("mtow", 3.0)
    ok = prob.run_driver().success
    x = {k: float(prob.get_val(k)[0]) for k in BOUNDS}
    y = equilibre(x, mission, hyp, fidelity)
    if not ok or y is None or max(y["g_stall"], y["g_re"]) > 1e-6 or abs(y["mtow"] - prob.get_val("mtow")[0]) > 1e-6:
        return None
    return {k: float(v) for k, v in y.items()}


def multirotor(mission, hyp=None, v=15.0):
    """Même mission sans aile. Puissance d'avancement prise égale au stationnaire."""
    h, m = hyp or Hyp(), 2.0
    for _ in range(2000):
        hover = m * G * np.sqrt(h.disk_loading / (2 * RHO)) / (h.fom * h.eta_lift) + h.avionics_w
        wh = hover * (mission.hover + mission.distance / v) / 3600
        battery = max(wh * (1 + h.reserve) / (h.usable * h.wh_kg), hover / h.w_kg_max)
        new = mission.payload + h.avionics + h.airframe * m + 2**1.5 * hover / (1000 * h.lift_kw_kg) + battery
        if new > 100:
            return None
        if abs(new - m) < 1e-10:
            return float(new)
        m = new
    return None
