"""Modèle MDO : cohérence avec le dépôt, dérivées, accord des outils et de la grille."""

import numpy as np
import pytest

from drone import QuadParams
from drone.energy import Battery, power
from mdo.modele import CELLS_REF, D_REF, Propulsion, calibrer, disciplines, equilibre


def test_reference_du_depot():
    """Même puissance en stationnaire que drone.energy et 760 g sans batterie."""
    p = QuadParams()
    y = Propulsion(CELLS_REF, calibrer()).compute({"d": D_REF, "m_tot": p.m})
    watts = power(p, Battery(0.24), np.full((1, 4), p.hover_speed))[0]
    assert y["p_hover"] == pytest.approx(watts, rel=1e-12)
    cap = 0.24 * 160 / (4 * 3.7)
    x = equilibre(D_REF, cap, 4, calibrer(cell_kg=0.0))
    assert x["m_tot"] - x["m_pack"] == pytest.approx(0.76, abs=1e-9)


@pytest.mark.parametrize("cells", [3, 6])
def test_jacobiennes(cells):
    x = equilibre(0.22, 3.0, cells)
    for disc in disciplines(cells):
        jac = disc.jacobian(x)
        for name in disc.inputs:
            h = 1e-6 * x[name]
            up, down = disc.compute(x | {name: x[name] + h}), disc.compute(x | {name: x[name] - h})
            for out in disc.outputs:
                fd = (up[out] - down[out]) / (2 * h)
                assert jac[out, name] == pytest.approx(fd, rel=1e-5, abs=1e-7)


@pytest.mark.parametrize("form", ["MDF", "IDF"])
@pytest.mark.parametrize("tool", ["gemseo", "openmdao"])
def test_optimum_commun(tool, form):
    pytest.importorskip(tool)
    import importlib

    from etude_mdo import grid

    r = importlib.import_module(f"mdo.avec_{tool}").resoudre(15, 4, form)
    y = equilibre(r["d"], r["cap"], 4)
    assert r["ok"] and y["endurance"] >= 15 - 1e-4
    assert y["m_tot"] == pytest.approx(r["m_tot"], abs=1e-6)
    # La grille ne contient que des points admissibles : elle majore l'optimum.
    coarse = grid(15, 4, n=(301, 901))
    assert r["m_tot"] - 1e-6 <= coarse <= r["m_tot"] + 0.005


def test_cas_infaisable():
    from etude_mdo import grid

    assert grid(25, 3, n=(151, 451)) is None
