"""Contrôle croisé de la centrale C++ : pressions calculées ici sans les formules du C++."""

import re
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("scipy")
from scipy.integrate import solve_ivp  # noqa: E402
from scipy.optimize import brentq  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "avionique"
FT, KT = 0.3048, 1852 / 3600
G0, R, P0, T0 = 9.80665, 287.05287, 101325.0, 288.15

pytestmark = pytest.mark.skipif(shutil.which("g++") is None, reason="g++ absent")


def temperature(h):
    return T0 - 0.0065 * min(h, 11000.0)


def pressures(altitudes):
    """Équilibre hydrostatique dp/dh = -p g/(R T), intégré numériquement."""

    def slope(h, y):
        return [-G0 / (R * temperature(h))]

    out = np.empty(len(altitudes))
    low = solve_ivp(slope, (0, -700), [0], rtol=1e-11, atol=1e-13, dense_output=True)
    mid = solve_ivp(slope, (0, 11000), [0], rtol=1e-11, atol=1e-13, dense_output=True)
    top = solve_ivp(slope, (11000, 16000), [mid.y[0, -1]], rtol=1e-11, atol=1e-13, dense_output=True)
    for i, h in enumerate(altitudes):
        out[i] = P0 * np.exp((low if h < 0 else mid if h <= 11000 else top).sol(h)[0])
    return out


def total_pressure(p, mach):
    """Compression isentropique : même enthalpie totale et même entropie que l'air libre."""
    return p * (1 + 0.2 * mach**2) ** 3.5


def test_against_independent_reference(tmp_path):
    exe = tmp_path / "rejeu"
    subprocess.run(["g++", "-std=c++17", "-O2", f"-I{SRC}/include", f"{SRC}/src/centrale.cpp",
                    f"{SRC}/src/rejeu.cpp", "-o", exe], check=True)
    rng = np.random.default_rng(0)
    n = 5000
    h_ft = rng.uniform(-1900, 49900, n)
    mach = rng.uniform(0.2, 0.95, n)
    sat = np.array([temperature(h * FT) for h in h_ft]) + rng.uniform(-30, 30, n)
    ps = pressures(h_ft * FT)
    pt = total_pressure(ps, mach)
    tat = sat * (1 + 0.2 * mach**2)
    text = "\n".join(" ".join(f"{x:.17g}" for x in row) for row in zip(ps, pt, tat, np.full(n, P0)))
    run = subprocess.run([exe], input=text, text=True, capture_output=True, check=True)
    res = np.array([line.split() for line in run.stdout.splitlines()], float)
    assert res.shape == (n, 12)
    # CAS : vitesse qui donnerait la même pression d'impact au niveau de la mer (résolution numérique).
    a0 = np.sqrt(1.4 * R * T0)
    cas = np.array([brentq(lambda v: total_pressure(P0, v / a0) - P0 - q, 0, 700, xtol=1e-10)
                    for q in pt - ps]) / KT
    valid = cas >= 30
    assert valid.sum() > 0.95 * n
    assert np.all(res[:, 1::2][valid] == 3)
    errors = {
        "altitude_ft": np.abs(res[:, 0] - h_ft)[valid].max(),
        "cas_kt": np.abs(res[:, 4] - cas)[valid].max(),
        "mach": np.abs(res[:, 6] - mach)[valid].max(),
        "tas_kt": np.abs(res[:, 10] - mach * np.sqrt(1.4 * R * sat) / KT)[valid].max(),
    }
    print(errors)
    assert errors["altitude_ft"] < 0.01
    assert errors["cas_kt"] < 0.001
    assert errors["mach"] < 1e-6
    assert errors["tas_kt"] < 0.001


def test_every_requirement_has_a_test():
    doc = set(re.findall(r"\| (EXG-ADC-\d\d) \|", (ROOT / "docs/phase10_avionique.md").read_text()))
    code = set(re.findall(r'\{"(EXG-ADC-\d\d)"', (SRC / "tests/test_centrale.cpp").read_text()))
    assert doc == code and len(doc) == 12
