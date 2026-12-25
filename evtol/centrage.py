"""Centrage et charges du drone dimensionné."""

import numpy as np

from .aero import trapeze, vlm
from .modele import G, RHO, Hyp

# Abscisses depuis le nez [m], choisies à la main pour un fuselage de 1 m.
X_WING, X_AVIONICS, X_AIRFRAME = 0.42, 0.25, 0.55
TAIL_AREA, TAIL_ARM, TAIL_Z = 0.25, 0.60, 0.10


def neutral_point(y):
    """Point neutre aile + empennage par VLM. Le fuselage, déstabilisant, est négligé."""
    wing = trapeze(y["area"], y["ar"], x=X_WING)
    tail = trapeze(TAIL_AREA * y["area"], 4.0, x=X_WING + TAIL_ARM, z=TAIL_Z)
    return vlm([wing, tail])["x_np"], wing


def balance(y, mission, margin=0.15, hyp=None, x_payload=None):
    """Place la batterie pour la marge statique voulue, puis teste d'autres chargements.

    Par défaut la soute est au centre de gravité : livrer la charge ne le déplace pas.
    """
    h = hyp or Hyp()
    x_np, wing = neutral_point(y)
    fixed = {
        "avionique": (h.avionics, X_AVIONICS),
        "cellule": (h.airframe * y["mtow"], X_AIRFRAME),
        "aile": (y["m_wing"], X_WING + 0.4 * wing.mac),
        "moteurs": (y["m_motors"], X_WING + 0.25 * wing.mac),
    }
    m0 = sum(m for m, _ in fixed.values())
    s0 = sum(m * x for m, x in fixed.values())
    target = x_np - margin * wing.mac
    bay = target if x_payload is None else x_payload
    battery = (target * y["mtow"] - s0 - mission.payload * bay) / y["m_battery"]

    def static_margin(payload, x):
        m = m0 + y["m_battery"] + payload
        cg = (s0 + y["m_battery"] * battery + payload * x) / m
        return float((x_np - cg) / wing.mac)

    return {
        "x_neutral": float(x_np),
        "x_battery": float(battery),
        "x_payload": float(bay),
        "mass_check": float(m0 + y["m_battery"] + mission.payload - y["mtow"]),
        "margin_full": static_margin(mission.payload, bay),
        "margin_empty": static_margin(0.0, bay),
        "margin_payload_2cm_aft": static_margin(mission.payload, bay + 0.02),
    }


def vn(y, hyp=None, n=120):
    """Enveloppe de manoeuvre et droites de rafale."""
    h, ws = hyp or Hyp(), y["mtow"] * G / y["area"]
    v = np.linspace(0, 1.8 * y["v"], n)
    stall = RHO * v**2 * h.cl_max / (2 * ws)
    mu = 2 * ws / (RHO * (y["area"] / y["ar"]) ** 0.5 * y["cla"] * G)
    gust = 0.88 * mu / (5.3 + mu) * RHO * v * y["cla"] * h.gust / (2 * ws)
    v_stall = (2 * ws / (RHO * h.cl_max)) ** 0.5
    return {"v": v, "man": np.minimum(stall, h.n_man), "gust": gust,
            "v_stall": float(v_stall), "v_a": float(v_stall * h.n_man**0.5)}
