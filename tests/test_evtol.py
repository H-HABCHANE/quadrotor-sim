"""eVTOL : référence publiée, solutions exactes, dérivées et contrôle de l'optimum."""

import numpy as np
import pytest

from evtol.aero import Wing, lifting_line, trapeze, vlm
from evtol.centrage import balance
from evtol.modele import START, Mission, Structure, Hyp, disciplines, equilibre


def test_warren12():
    """Valeurs de référence de Mason (Virginia Tech), figure 6-33."""
    from dimensionner_evtol import WARREN, warren12

    r = warren12()
    assert r["cla"] == pytest.approx(WARREN["cla"], rel=0.005)
    assert r["cma"] == pytest.approx(WARREN["cma"], rel=0.005)


def test_aile_elliptique():
    """Ligne portante : solution exacte de Prandtl, e = 1."""
    ar = 10 / (np.pi / 4)
    cla, e = lifting_line(Wing(10, 1, 1), chord=lambda y: np.sqrt(1 - np.asarray(y) ** 2))
    assert cla == pytest.approx(2 * np.pi / (1 + 2 / ar), rel=1e-9)
    assert e == pytest.approx(1, rel=1e-9)


@pytest.mark.parametrize("ar", [8, 16])
def test_deux_fidelites(ar):
    w = trapeze(0.13, ar)
    v = vlm([w])
    assert v["cla"] == pytest.approx(lifting_line(w)[0], rel=0.06)
    assert 0.9 < v["e"] <= 1


def test_vlm_invariances():
    w = trapeze(0.3, 9)
    moved = trapeze(0.3, 9, x=0.7)
    assert vlm([moved])["x_np"] - vlm([w])["x_np"] == pytest.approx(0.7, abs=1e-9)
    big = vlm([trapeze(1.2, 9)])
    assert big["cla"] == pytest.approx(vlm([w])["cla"], rel=1e-9)


def test_moment_de_flexion():
    """Longeron : sans section minimale, la masse suit le facteur de charge."""
    x = {"area": 0.3, "ar": 10.0, "mtow": 2.0}
    s = Structure(Mission(), Hyp(cap_min=0.0, skin=0.0))
    one, two = (s.compute(x | {"n_limit": n})["m_wing"] for n in (2.0, 4.0))
    assert two == pytest.approx(2 * one)
    # Intégrale directe avec le moment elliptique, corde constante remplacée par la vraie.
    t = np.linspace(0, 1, 2001)
    lift = 1.5 * 2.0 * 2.0 * 9.81 / 2
    w = trapeze(0.3, 10.0)
    half = w.span / 2
    load = 4 / np.pi * np.sqrt(1 - t**2) * lift / half
    dx = half * (t[1] - t[0])
    moment = np.array([(load[i:] * (t[i:] - t[i]) * half).sum() * dx for i in range(len(t))])
    area = moment / (400e6 * 0.10 * (w.root + (w.tip - w.root) * t))
    assert one == pytest.approx(4 * 1600 * area.sum() * dx, rel=0.01)


@pytest.mark.parametrize("fidelity", ["ligne portante", "VLM"])
def test_jacobiennes(fidelity):
    m = Mission()
    x = equilibre(START, m)
    for disc in disciplines(m, fidelity=fidelity):
        jac = disc.jacobian(x)
        for name in disc.inputs:
            h = 1e-6 * x[name]
            up, down = disc.compute(x | {name: x[name] + h}), disc.compute(x | {name: x[name] - h})
            for out in disc.outputs:
                assert jac[out, name] == pytest.approx((up[out] - down[out]) / (2 * h), rel=1e-4, abs=1e-5)


def test_optimum_et_centrage():
    pytest.importorskip("openmdao")
    from dimensionner_evtol import grid
    from evtol.modele import optimiser

    m = Mission()
    y = optimiser(m)
    coarse = grid(m, n=(10, 6, 12))
    assert y["mtow"] <= coarse + 1e-6
    b = balance(y, m)
    assert b["mass_check"] == pytest.approx(0, abs=1e-6)
    assert b["margin_full"] == pytest.approx(0.15)
    assert b["margin_empty"] == pytest.approx(0.15)
    # Soute 6 cm trop en avant : le drone vide devient instable.
    assert balance(y, m, x_payload=0.45)["margin_empty"] < 0


def test_mission_infaisable():
    pytest.importorskip("openmdao")
    from evtol.modele import multirotor

    assert multirotor(Mission(distance=100e3)) is None
