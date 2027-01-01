"""Known-answer tests for the trim, power and section models (ADR-0035, ADR-0036).  No CadQuery needed."""
import copy
import json
import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from conceptual_design.detail.power import Drive, mission
from conceptual_design.detail.section import camber, coordinates
from conceptual_design.detail.stand_calcs import run, shaft_speeds
from conceptual_design.detail.stand import limits, predicted, table, torque_gap, uncapped, updated
from conceptual_design.detail.trim import loads, ring_grid, wing_grid

ROOT = Path(__file__).resolve().parents[1]
CFG = yaml.safe_load((ROOT / "config/detail_design.yaml").read_text())
Q = .5 * 1.225 * 400


def test_flat_wing_lift_slope():
    """Aspect ratio 6: lifting-surface theory gives 4.2 to 4.3 per radian."""
    L = loads([wing_grid(0, 1, 6, lambda f: 0.0, nc=8)], .02, .25)[0, 0]
    assert L / (Q * 6 * .02) == pytest.approx(4.25, abs=.1)


def test_ring_wing_carries_twice_a_flat_ellipse():
    """Ribner: an annular wing lifts like two elliptical wings of its own diameter and chord."""
    d, c = 1.0, .3
    L = loads([ring_grid(0, c, d / 2)], .02, 0)[0, 0] / (Q * .02)
    assert L == pytest.approx(2 * math.pi / 4 * d * c * 2 * math.pi / (1 + math.pi * c / (2 * d)), rel=.1)


@pytest.mark.parametrize("name, cm", [("4412", -.106), ("33112", 0.0), ("23112", 0.0)])
def test_pitching_moment_of_the_camber_line(name, cm):
    """Thin-aerofoil values about the quarter chord: -0.106 for the 4412, zero for reflex camber by design."""
    L, M = loads([wing_grid(0, 1, 200, lambda f: camber(name, f)[0], nc=24, ns=60)], 0, .25)[0]
    assert M / (Q * 200) == pytest.approx(cm, abs=.008)


def test_naca_4412_coordinates_are_unchanged():
    from conceptual_design.airfoil_selection import naca4_coordinates
    for a, b in zip(coordinates("4412", 70), naca4_coordinates(.04, .4, .12, n=70)):
        assert np.allclose(a, b)


def test_reflex_section_is_12_percent_thick_and_closes():
    xu, yu, xl, yl = coordinates("33112", 400)
    assert max(a - b for a, b in zip(yu, yl)) == pytest.approx(.12, abs=.002)
    assert abs(yu[-1] - yl[-1]) < .004


def test_power_model_never_flatters_the_bench_table():
    """Same motor and propeller as the vendor: thrust within 6 %, power 0 to 12 % above the measurement."""
    d, t = Drive(CFG), CFG["power"]["test_motor"]
    for g, P, n in CFG["power"]["prop_test"]:
        i, v = d.motor(n, t["KV"], t["I0"], t["R"] * d.loss_ratio)
        assert d.kT * n * n == pytest.approx(g, rel=.06)
        assert -.001 < i * v / P - 1 < .13, g


def test_old_battery_would_fail_at_landing():
    """The check must be able to fail: six P50B cells cannot land this aircraft."""
    import copy
    c = copy.deepcopy(CFG)
    c["power"]["battery"].update(V_nom=3.6, R_cell=.0128, R_leads=.010, T_amb=40.0)
    c["cots"]["battery"]["mass"] = 450.0
    r = mission(c, 2.42)
    assert r["TW_land"] < 1.3 and r["T_batt"] > 70


M_STAND = json.loads((ROOT / "out/detail/summary.json").read_text())["M"]


def test_stand_results_rebuild_the_drive_they_came_from():
    """Readings made with a known motor and pack must come back as that motor and pack."""
    true = copy.deepcopy(CFG)
    true["power"]["motor"]["R"] *= 1.2
    true["power"]["battery"]["R_cell"] = .006
    rows = predicted(true, M_STAND)
    rows.pop(-2)                        # the capped step is not full throttle
    d = Drive(true)
    k = updated(CFG, rows)
    got = Drive(k)
    assert k["power"]["battery"]["R_cell"] == pytest.approx(.006, rel=.02)
    assert got.kT == pytest.approx(d.kT, rel=.01)
    assert got.R == pytest.approx(d.R, rel=.03)
    assert got.full(.3)["T"] == pytest.approx(d.full(.3)["T"], rel=.01)
    assert torque_gap(k, rows) == pytest.approx(1, abs=.02)
    rows[0]["Q"] *= 3
    assert torque_gap(k, rows) > 1.1


def test_full_throttle_on_a_full_pack_needs_a_cap():
    """The speed cap of the 4-cell motor sets the thrust of a full pack; at landing it is the voltage."""
    d = Drive(CFG)
    top, low = d.full(1.0), d.full(CFG["stand"]["soc_low"])
    mo, rat = CFG["power"]["motor"], CFG["power"]["motor_rating"]
    assert top["rpm"] == pytest.approx(mo["rpm_max"], rel=1e-3)
    assert mo["rpm_max"] <= rat["cells"] * 4.2 * mo["KV"]
    assert d.motor(low["rpm"])[1] == pytest.approx(low["V"], rel=.01)
    assert uncapped(CFG)["I_motor"] > d.I_max


def test_thrust_stand_howto_shows_the_current_predictions():
    text = (ROOT / "docs/detail-design/how-to-test-thrust.md").read_text(encoding="utf-8")
    lim = limits(CFG, M_STAND)
    assert table(CFG, M_STAND) in text
    assert f"{lim['T_land']:.1f} N at the landing charge" in text and f"at most {lim['P_hover']:.0f} W" in text


def test_shaft_speeds_match_a_cantilever_when_the_first_bearing_is_far_stiffer():
    """A point mass on an overhang with a vanishing span behind it is a cantilever: w2 = 3EI / (M L3)."""
    E, d, L, M = 205e9, .008, .1, .5
    f = shaft_speeds(E, d, 1e-6, L, M, 1e-9)[0]
    assert f == pytest.approx(math.sqrt(3 * E * math.pi / 64 * d ** 4 / (M * L ** 3)) / 2 / math.pi, rel=.01)


def test_stand_reads_every_planned_step():
    """Both cells carry the largest load, and no planned step lies at a speed where the shaft shakes."""
    g = CFG["rig"]
    r = run(CFG, {"bare": (323, 573, 3.0e5), "duct": (784, 600, 3.1e6)})
    assert all(c.ok for c in r["checks"])
    rpm = [q["rpm"] for q in predicted(CFG, M_STAND)]
    assert min(rpm) > g["rpm_min"]["bare"] and sorted(rpm)[1] > g["rpm_min"]["duct"]


def test_plain_models_import_without_cadquery():
    """GitHub runs the plain models without CadQuery, so none of them may pull it in."""
    import subprocess
    import sys
    code = ("import sys; sys.modules['cadquery'] = None; "
            "from conceptual_design.detail import power, trim, stand, stand_calcs, check")
    subprocess.run([sys.executable, "-c", code], check=True)
