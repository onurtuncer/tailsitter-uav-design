"""Detail mechanical design (ADR-0020..0022): fit, strength and load-path guards."""
from pathlib import Path

import pytest
import yaml

pytest.importorskip("cadquery")

from conceptual_design.detail.analysis import interferences, motion_clashes, solve_wing_station, withdraw_clashes  # noqa: E402
from conceptual_design.detail.calcs import run_checks  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="module")
def built():
    cfg = yaml.safe_load((ROOT / "config/detail_design.yaml").read_text())
    m, tab = solve_wing_station(cfg, 266.0)
    return cfg, m, run_checks(m, tab)


def test_every_part_is_one_valid_solid(built):
    _, m, _ = built
    assert [n for n, p in m.parts.items() if p.solid.solids().size() != 1 or not p.solid.val().isValid()] == []


def test_no_interference(built):
    assert interferences(built[1]) == []


def test_control_surfaces_sweep_freely(built):
    """Vanes, ailerons, horns, rods and hinges through +/-20 degrees."""
    assert motion_clashes(built[1]) == []


def test_vane_cartridge_slides_out_with_tubes_in_place(built):
    assert withdraw_clashes(built[1]) == []


def test_fins_cancel_the_propeller_reaction(built):
    """Without fins the vanes cannot stop the airframe spinning; with them they barely move."""
    h = built[2]["hover"]
    assert h["bare_have"] < 0.7 * h["Q"]
    assert h["trim_deg"] < 5.0


def test_fin_nose_follows_the_propeller_swirl(built):
    """On the +z fin air arrives moving toward -y (the way that blade moves), so the nose is at +y."""
    import cadquery as cq
    _, m, _ = built
    x0, x1 = m.c["tail"]["fins"]["x"]
    cb = m.parts["centerbody"].solid.val()

    def y_at(st):
        s = cb.intersect(cq.Solid.makeBox(0.4, 14, 0.4, cq.Vector(-st - 0.2, -7, 60)))
        return s.Center().y
    assert y_at(x0 + 1) > y_at((x0 + x1) / 2) + 1.0


def test_propeller_matches_vendor_envelope(built):
    cfg, m, _ = built
    p = cfg["cots"]["prop"]
    bb = m.parts["propeller"].solid.val().BoundingBox()
    assert bb.zmax <= p["d"] / 2 + 0.01 or -bb.zmin <= p["d"] / 2 + 0.01
    assert max(m.blade_station(r)[0] for r in range(14, 100)) == pytest.approx(20.0, abs=0.1)
    # constant geometric pitch outboard, washed out toward the tip
    for r in (40, 60, 80):
        assert 2 * 3.14159265 * r * __import__("math").tan(m.blade_station(r)[1]) == pytest.approx(p["pitch"], rel=1e-3)


def test_propeller_pushes_forward_when_turning_as_adr_0017_says(built):
    """Leading (blunt) edge must lead AND point forward, or the thrust reverses."""
    import cadquery as cq
    _, m, _ = built
    # blade at azimuth 60: bring it to +z, then cut at 60 % radius
    s = m.parts["propeller"].solid.val().rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), -60)
    v, _ = s.intersect(cq.Solid.makeBox(60, 60, 0.4, cq.Vector(-m.x_prop - 30, -30, 60))).tessellate(0.01, 0.05)
    a, b = min(v, key=lambda p: p.y), max(v, key=lambda p: p.y)

    def thick(edge, sign):
        x = [p.x for p in v if abs(p.y - edge.y - sign * 1.2) < 0.4]
        return max(x) - min(x)

    assert thick(a, 1) > thick(b, -1)      # blunt edge at -y: omega = +x moves the +z blade toward -y
    assert a.x > b.x + 3                   # and it sits forward of the trailing edge


def test_all_strength_checks_pass(built):
    assert [(c.item, c.case, round(c.margin, 2)) for c in built[2]["checks"] if not c.ok] == []


def test_every_joint_is_checked(built):
    _, m, r = built
    joints = {f.joint.split()[0] for f in m.fasteners}
    assert joints <= {c.item.split()[0] for c in r["checks"]}


def test_every_nut_is_fully_engaged(built):
    cfg, m, _ = built
    for f in m.fasteners:
        if f.anchor == "nut":
            assert f.L >= f.grip + cfg["fasteners"][f.size]["nut_h"] - 1e-6, f.joint


def test_battery_lifts_out_between_longerons(built):
    cfg, m, _ = built
    clear = 2 * (cfg["frame"]["y_lon"] - cfg["frame"]["side"] / 2)
    assert clear >= cfg["cots"]["battery"]["dims"][1] + 6


def test_nothing_fixed_spans_the_propeller_hub(built):
    """The vane group must hang on the duct, not on the fuselage through the prop."""
    _, m, _ = built
    prop = m.parts["propeller"].solid.val().BoundingBox()
    cb = m.parts["centerbody"].solid.val().BoundingBox()
    tail = m.parts["tailcone"].solid.val().BoundingBox()
    assert cb.xmax < -m.x_prop - 4 and tail.xmin > -m.x_prop + 4
    assert prop.xmin < -m.x_prop < prop.xmax


def test_modes_clear_the_shaft_speed(built):
    v = built[2]["vib"]
    assert v["f_centerbody"][0] > 1.1 * v["f_1rev_max"]
    assert v["f_duct"][0] > 1.1 * v["f_1rev_max"]


def test_regression_pins(built):
    _, m, r = built
    assert r["M"] == pytest.approx(2.58, abs=0.03)
    assert r["cg"] == pytest.approx(309.0, abs=3.0)
    assert r["prop"]["TW"] == pytest.approx(1.12, abs=0.03)
