"""Detail mechanical design (ADR-0020..0022): fit, strength and load-path guards."""
import math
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


def test_vanes_cannot_hold_the_propeller_reaction(built):
    """Open finding of ADR-0023, pinned: change it on purpose, not by accident."""
    h = built[2]["hover"]
    assert h["vane_roll"] == pytest.approx(0.22, abs=0.03)
    assert h["Q"] == pytest.approx(0.45, abs=0.01)


def test_cartridge_bosses_grow_out_of_the_shell(built):
    """Solid across the full boss width up to the wall, and ramped from below: nothing hangs free."""
    import cadquery as cq

    from conceptual_design.detail.cad import radial
    cfg, m, _ = built
    cb, b = m.parts["centerbody"].solid.val(), cfg["tail"]["x_cb"][1]
    for az in (45, 135, 225, 315):
        u, w = radial(az + cfg["tail"]["boss_turn"]), radial(az + cfg["tail"]["boss_turn"] + 90)
        for st, r in ((b - 5, 38.5), (b - 10, 38.5), (b - 12.5, 32.0), (b - 16, 36.0)):
            for s in (-5.0, 5.0) if r > 38 else (0.0,):
                assert cb.isInside(cq.Vector(-st, r * u[1] + s * w[1], r * u[2] + s * w[2])), (az, st, r, s)


def test_nothing_pokes_out_of_the_centerbody(built):
    import cadquery as cq

    from conceptual_design.detail.cad import revolve
    cfg, m, _ = built
    (a, b), R = cfg["tail"]["x_cb"], cfg["hull"]["r_end"]
    hull = revolve([(a, 0), (a, R - 3), (a + 3, R), (b, R), (b, 0)])
    assert cq.Workplane(obj=m.parts["centerbody"].solid.val()).cut(hull).val().Volume() < 0.1


def test_screwdriver_reaches_the_centerbody_screws(built):
    """J20 goes in from aft before the cartridge: a 3.8 mm path must be open."""
    import cadquery as cq
    _, m, _ = built
    cb = m.parts["centerbody"].solid.val()
    for n in [f"J20_{k}_screw" for k in (1, 2, 3, 4)]:
        bb = m.parts[n].solid.val().BoundingBox()
        path = cq.Solid.makeCylinder(1.9, 60, cq.Vector(bb.xmin - .05, bb.center.y, bb.center.z), cq.Vector(-1, 0, 0))
        assert cb.intersect(path).Volume() < 1e-6, n


def test_vane_drive_can_be_put_together(built):
    """Lever in from the open side with both bearings seated; servo and shaft in from outside."""
    import cadquery as cq
    _, m, _ = built
    P = {n: p.solid.val() for n, p in m.parts.items()}
    for part, d, L, fixed in (("vane_lever_T", (0, -1, 0), 20, ("vane_cartridge", "bearing_T1", "bearing_T2")),
                              ("servo_vane_T", (0, 0, 1), 24, ("vane_cartridge",)),
                              ("vane_shaft_T", (0, 0, 1), 36, ("vane_cartridge",))):
        for i in range(1, 11):
            s = P[part].translate(cq.Vector(*d) * (L * i / 10))
            assert all(s.intersect(P[f]).Volume() < 0.05 for f in fixed), (part, i)


def test_servo_wires_reach_every_stator_tube(built):
    """A 6 mm bundle runs from between the servos straight into each tube mouth."""
    import cadquery as cq

    from conceptual_design.detail.cad import radial
    cfg, m, _ = built
    q = cfg["tail"]
    fixed = [n for n in m.parts if n.startswith(("centerbody", "stator", "vane_cartridge", "servo_vane", "servo_strap"))]
    for i, az in enumerate((45, 135, 225, 315)):
        u = cq.Vector(*radial(az))
        probe = cq.Solid.makeCylinder(3, 16, cq.Vector(-q["x_stator"][i % 2], 0, 0) + u * 13, u)
        assert all(m.parts[n].solid.val().intersect(probe).Volume() < 0.05 for n in fixed), i


def test_pushrods_hook_through_both_holes(built):
    """Wire passes through the arm hole at each end, sticks out behind it and does not touch the arm."""
    import cadquery as cq

    from conceptual_design.detail.cad import VANE_AZ, radial
    cfg, m, _ = built
    q, rt = cfg["tail"], cfg["tail"]["r_servo_top"]
    for k, az in VANE_AZ.items():
        u, w = radial(az), radial(az + 90)
        rod = m.parts[f"vane_pushrod_{k}"].solid.val()
        for st in (q["x_servo"][1] - 5.5, q["x_vane_hinge"]):
            for r in (rt + 1.2, rt + 2.6, rt + 4.4):
                assert rod.isInside(cq.Vector(-st, r * u[1] + 10 * w[1], r * u[2] + 10 * w[2])), (k, st, r)
    for s in ("L", "R"):
        rod, arm, horn = (m.parts[n + s].solid.val().BoundingBox() for n in ("aileron_pushrod_", "servo_arm_aileron_", "aileron_horn_"))
        for o in (arm, horn):
            assert rod.ymin < o.ymin or rod.ymax > o.ymax
            assert rod.ymin < o.ymin + 0.1 if s == "R" else rod.ymax > o.ymax - 0.1


def test_rod_and_its_screws_are_reachable_on_the_bench(built):
    """Servo arm screw from outside, lever set screw under the fitted rod, rod straight in from outside."""
    import cadquery as cq
    _, m, _ = built
    q = m.c["tail"]
    P = {n: p.solid.val() for n, p in m.parts.items() if n.startswith(
        ("vane", "servo_vane", "servo_strap", "servo_horn", "bearing", "J22", "J23", "J26"))}
    rt, xs, xv = q["r_servo_top"], q["x_servo"][1] - 5.5, q["x_vane_hinge"]
    tools = {"arm screw": cq.Solid.makeCylinder(2.5, 60, cq.Vector(-xs, 0, rt + 3.6), cq.Vector(0, 0, 1)),
             "hex key": cq.Solid.makeCylinder(0.87, 60, cq.Vector(-xv, -5.3, 27.6), cq.Vector(0, -1, 0))}
    for t, c in tools.items():
        assert [n for n, s in P.items() if s.intersect(c).Volume() > 0.05] == [], t
    rest = {n: s for n, s in P.items() if not n.startswith(("vane_pushrod_T", "vane_keeper_T"))}
    for k in range(1, 9):
        rod = P["vane_pushrod_T"].translate(cq.Vector(0, 0, k))
        assert [n for n, s in rest.items() if s.intersect(rod).Volume() > 0.05] == [], k


def test_vanes_stay_inside_the_duct(built):
    """Ducted fan: no vane or fairing edge past the outlet, and tip clearance over the whole travel."""
    from conceptual_design.detail.cad import VANE_AZ, radial
    cfg, m, _ = built
    q = cfg["tail"]
    a, b = q["x_duct"]
    ax = (q["x_vane_hinge"], 0, 0)
    import cadquery as cq
    p0 = cq.Vector(-ax[0], 0, 0)
    for k, az in VANE_AZ.items():
        for th in (-25, 0, 25):
            s = m.parts[f"vane_{k}"].solid.val().rotate(p0, p0 + cq.Vector(*radial(az)), th)
            bb = s.BoundingBox()
            assert a < -bb.xmax and -bb.xmin < b - 3, (k, th)
            assert max((v.Y ** 2 + v.Z ** 2) ** .5 for v in s.Vertices()) < q["r_duct_in"] - 1.5, (k, th)
    assert -m.parts["tail_fairing"].solid.val().BoundingBox().xmin < b
    assert q["leg_foot"][1] - b > 80        # room for the jet to leave above the ground


def test_printed_clamp_locks_on_the_shaft_without_screws(built):
    """Turn or pull the shaft in the closed clamp: the flats must block it."""
    import cadquery as cq
    cfg, m, _ = built
    x = cfg["tail"]["x_vane_hinge"]
    sh = m.parts["vane_shaft_T"].solid.val()
    halves = [m.parts[f"vane_root_{k}_T"].solid.val() for k in "ab"]
    assert m.parts["vane_root_a_T"].kind == "print"
    p = cq.Vector(-x, 0, 0)
    assert all(h.intersect(sh).Volume() < 0.01 for h in halves)
    assert all(h.intersect(sh.rotate(p, p + cq.Vector(0, 0, 1), a)).Volume() > 0.05 for h in halves for a in (8, -8))
    assert all(h.intersect(sh.translate(cq.Vector(0, 0, d))).Volume() > 0.05 for h in halves for d in (0.6, -0.6))


def test_payload_screws_fit_the_universal_pattern(built):
    """M3 screw with its 5.7 mm head from the ribbed side, at every end of the pattern, clear of ribs and isolators."""
    import cadquery as cq
    cfg, m, _ = built
    f = cfg["frame"]
    s, h = f["payload_slot"], f["payload_square"] / 2
    pts = [(h, h)] + [(y, s["offset"]) for y in (s["y0"], 25.0, s["y1"])]
    pts += [(b, a) for a, b in pts]
    near = [m.parts["payload_plate"]] + [m.parts[f"isolator_payload_{i}"] for i in range(1, 5)]
    for y, z in [(a * y, b * z) for y, z in pts for a in (-1, 1) for b in (-1, 1)]:
        screw = cq.Solid.makeCylinder(1.5, 12, cq.Vector(-139.5, y, z), cq.Vector(1, 0, 0)).fuse(
            cq.Solid.makeCylinder(2.85, 5, cq.Vector(-139.55, y, z), cq.Vector(-1, 0, 0)))
        assert all(p.solid.val().intersect(screw).Volume() < 0.01 for p in near), (y, z)


def _hits(m, moving, shift, ignore=()):
    """Names of fixed parts that a moved group touches; `ignore` lists parts taken off first."""
    import cadquery as cq
    out = set()
    fixed = {n: p.solid.val() for n, p in m.parts.items() if n not in moving and not n.startswith(tuple(ignore) or ("?",))}
    boxes = {n: s.BoundingBox() for n, s in fixed.items()}
    for n in moving:
        s = m.parts[n].solid.val().translate(cq.Vector(*shift))
        b = s.BoundingBox()
        for o, q in boxes.items():
            if (b.xmin < q.xmax and q.xmin < b.xmax and b.ymin < q.ymax and q.ymin < b.ymax and b.zmin < q.zmax
                    and q.zmin < b.zmax and s.intersect(fixed[o]).Volume() > 0.5):
                out.add((n, o))
    return out


def test_fuselage_parts_print_without_inner_support(built):
    from conceptual_design.detail.printing import check_fuselage
    bad = {k: v for k, v in check_fuselage(built[1]).items() if not v["ok"]}
    assert not bad


def test_camera_tilts_from_forward_to_down_without_contact(built):
    from conceptual_design.detail.analysis import camera_clashes, camera_group
    _, m, _ = built
    assert not camera_clashes(m, 10.0)
    lens = [camera_group(m, t)["camera_module"].BoundingBox() for t in (0, 90)]
    assert lens[0].xmax > -m.c["camera"]["x_pivot"] + 6 and lens[1].zmax > 6     # lens leads forward, then down


def test_camera_view_is_clear_forward_to_nearly_down(built):
    """Upper and lower edge of the picture: only the clear dome in the way, up to 80 deg down."""
    import cadquery as cq
    from conceptual_design.detail.analysis import camera_group
    _, m, _ = built
    q = m.c["camera"]
    for tilt in (0, 30, 60, 80):
        own = camera_group(m, tilt)
        near = [p.solid.val() for n, p in m.parts.items() if n != "nose_dome" and n not in own]
        a = math.radians(tilt)
        eye = cq.Vector(-q["x_pivot"], 0, 0) + cq.Vector(math.cos(a), 0, math.sin(a)) * (q["lens"][1] + 1)
        for e in (-q["half_view"], 0, q["half_view"]):
            b = math.radians(tilt + e)
            ray = cq.Solid.makeCylinder(.5, 200, eye, cq.Vector(math.cos(b), 0, math.sin(b)))
            assert not [s for s in near if s.intersect(ray).Volume() > 0.01], (tilt, e)


def test_payload_lifts_out_without_taking_the_frame_apart(built):
    """Lid, battery and the two upper J08 screws off; up 8, forward 8, then out."""
    _, m, _ = built
    top = [n for n in m.parts if n.startswith("J08") and -m.parts[n].solid.val().Center().x > 147
           and m.parts[n].solid.val().Center().z < 0]
    assert len(top) == 2
    group = [n for n in m.parts if n not in top and n.startswith(
        ("payload_env", "payload_plate", "payload_spacer", "payload_washer", "isolator_payload", "J08"))]
    off = ["lid", "J06", "J27", "battery", "strap"] + top
    assert {b for _, b in _hits(m, group, (0, 0, -4), off)} == set()
    for shift in ((0, 0, -8), (4, 0, -8), (8, 0, -8), (8, 0, -20), (8, 0, -40)):
        assert not _hits(m, group, shift, off), shift
    assert _hits(m, group, (3, 0, 0), off)            # and it is locked while it sits in the slots


def test_battery_cannot_reach_the_screw_heads(built):
    _, m, _ = built
    b = m.parts["battery"].solid.val()
    assert {o for _, o in _hits(m, ["battery"], (1.0, 0, 0))} >= {"battery_tray"}
    for n, p in m.parts.items():
        if n.startswith(("J02", "J08")):
            assert -p.solid.val().BoundingBox().xmin < -b.BoundingBox().xmax - 2.6, n


def test_electronics_sit_on_tape_and_tape_on_a_shelf(built):
    _, m, _ = built
    S = {n: p.solid.val() for n, p in m.parts.items()}
    for n, on in (("radio", "avionics_shelf"), ("pm", "avionics_shelf"), ("rx", "avionics_shelf"),
                  ("airspeed", "avionics_shelf"), ("flight_controller", "fc_tray")):
        assert S[n].distance(S[f"tape_{n}"]) < 0.05 and S[f"tape_{n}"].distance(S[on]) < 0.05, n


def test_frame_drops_into_the_lower_shell(built):
    _, m, _ = built
    group = [n for n in m.parts if n.startswith(("longeron", "crossbeam", "payload_bulkhead", "battery_tray", "avionics_shelf",
                                                 "radio", "pm", "rx", "airspeed", "isolator_payload", "payload_plate"))]
    fixed = [n for n in m.parts if n not in group and not n.startswith("shell_lower")]
    for dz in (-2, -5, -9, -15, -25, -40):
        assert not _hits(m, group, (0, 0, dz), fixed), dz


def test_lid_lifts_straight_off_and_overlaps_at_the_nose(built):
    _, m, _ = built
    lid = [n for n in m.parts if n.startswith("lid")]
    off = ("J06", "J27", "wing", "J12", "J01", "J02")
    for dz in (-1, -3, -6, -12, -30, -50):
        assert not _hits(m, lid, (0, 0, dz), off), dz
    # ahead of the first lid screw the edge is backed by the ring lip and the guide strips
    ring, low = (m.parts[k].solid.val() for k in ("nose_ring", "shell_lower_fwd"))
    f = m.parts["lid_fwd"].solid.val()
    assert f.distance(ring) < 0.2 and f.translate(cq_vec(0, 0, 1.0)).intersect(ring).Volume() > 5
    assert low.BoundingBox().zmin < -8


def cq_vec(*a):
    import cadquery as cq
    return cq.Vector(*a)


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


def test_only_the_known_control_check_fails(built):
    assert [c.item for c in built[2]["checks"] if not c.ok] == ["Propeller reaction in hover"]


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
    assert r["M"] == pytest.approx(2.730, abs=0.03)
    assert r["cg"] == pytest.approx(321.0, abs=3.0)
    assert r["prop"]["TW"] == pytest.approx(1.08, abs=0.03)
