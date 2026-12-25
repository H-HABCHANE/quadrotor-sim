"""Oracles analytiques et tests du protocole de rejeu C++ sur le poste de simulation."""

import subprocess
from pathlib import Path

import numpy as np
import pytest

from drone import QuadParams
from drone.energy import Battery, integrate, power

ROOT = Path(__file__).resolve().parents[1]


def test_hover():
    p, b = QuadParams(), Battery(0.24)
    thrust = p.m * p.g
    expected = p.km_ratio * thrust * p.hover_speed / b.efficiency + b.aux_w
    signal = power(p, b, np.full((3, 4), p.hover_speed))
    assert np.allclose(signal, expected)
    assert integrate([0, 5, 3600], signal) == pytest.approx(expected)


def test_ramp_and_nonuniform_steps():
    assert integrate([0, 3, 10], [0, 30, 100]) == pytest.approx(500 / 3600)


@pytest.mark.parametrize("bad", [0, -1, float("nan"), float("inf")])
def test_bad_mass(bad):
    with pytest.raises(ValueError):
        Battery(bad)


@pytest.mark.parametrize(
    "t,p",
    [
        ([0], [1]),
        ([0, 1], [1]),
        ([0, 0], [1, 1]),
        ([1, 0], [3, 4]),
        ([0, 1], [-1, 0]),
        ([0, 1], [0, np.nan]),
    ],
)
def test_bad_trace(t, p):
    with pytest.raises(ValueError):
        integrate(t, p)


@pytest.fixture(scope="module")
def binary(tmp_path_factory):
    target = tmp_path_factory.mktemp("cpp") / "monitor"
    subprocess.run(
        [
            "c++",
            "-std=c++17",
            "-Wall",
            "-Wextra",
            "-Werror",
            ROOT / "validation/energy/replay.cpp",
            "-o",
            target,
        ],
        check=True,
    )
    return target


HEADER = "1 1 5 1 2 50 1 1 1 1\n"


def test_cpp_known_integral(binary):
    # Deux intervalles successifs, 6 W puis 34 W puis 6 W, soit 20 Wh en une heure.
    rows = "0 1 1 1 1\n900 2 2 2 2\n3600 1 1 1 1\n"
    response = subprocess.run(
        [binary], input=HEADER + rows, text=True, capture_output=True, check=True
    )
    assert list(map(float, response.stdout.split())) == [3, 20, 34, 30]


@pytest.mark.parametrize(
    "tail",
    [
        "",
        "0 1 1 1 1",
        "-1 1 1 1 1",
        "1 1 1 1",
        "1 1 1 1 1 0",
        "1 1 1 1 -1",
        "1 6 1 1 1",
        "1 1 1 1 nan",
    ],
)
def test_cpp_faults(binary, tail):
    r = subprocess.run(
        [binary],
        check=False,
        input=HEADER + "0 1 1 1 1\n" + tail,
        text=True,
        capture_output=True,
    )
    assert r.returncode != 0 and not r.stdout


def test_sweep_coverage_and_mass_choice():
    from itertools import product

    from comparer_energie import PACKS, PAYLOADS, PERIODS, assess, choose

    rows = [
        {
            "pack_g": round(b * 1000),
            "payload_g": round(m * 1000),
            "period_s": t,
            "energy_wh": t / 60,
            "budget_wh": 100 * b,
        }
        for b, m, t in product(PACKS, PAYLOADS, PERIODS)
    ]
    for bad in (rows[1:], rows + [rows[0]]):
        with pytest.raises(ValueError):
            assess(bad)
    cases = assess(rows)
    assert choose(cases, 20.0) == 240
    assert choose(cases, 35.0) is None
    cases[9]["usable_min"] = 15.0
    assert choose(cases, 20.0) == 320


@pytest.mark.parametrize("cut", [1.0, 3.0, 6.5])
def test_phase_split_linear(cut):
    from drone.energy import split_energy

    # P = 10 t, primitive en joules 5 t². Le point 3 est déjà échantillonné.
    first, second = split_energy([0, 3, 10], [0, 30, 100], cut)
    assert first == pytest.approx(5 * cut**2 / 3600)
    assert second == pytest.approx((500 - 5 * cut**2) / 3600)


def test_invalid_phase():
    from drone.energy import split_energy

    with pytest.raises(ValueError):
        split_energy([0, 3, 10], [0, 30, 100], 10)
