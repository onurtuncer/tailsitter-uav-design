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
    m, tab = solve_wing_station(cfg, 309.4)
    return cfg, m, run_checks(m, tab)


def test_every_part_is_one_valid_solid(built):
    _, m, _ = built
    assert [n for n, p in m.parts.items() if p.solid.solids().size() != 1 or not p.solid.val().isValid()] == []


def test_no_interference(built):
    assert interferences(built[1]) == []


def test_control_surfaces_sweep_freely(built):
    """Vanes and ailerons with everything that moves with them, through +/-20 degrees."""
    assert motion_clashes(built[1]) == []


def test_vane_cartridge_slides_out_with_tubes_in_place(built):
    assert withdraw_clashes(built[1]) == []


def test_vanes_cannot_hold_the_propeller_reaction(built):
    """Open finding of ADR-0023, pinned: change it on purpose, not by accident."""
    h = built[2]["hover"]
    assert h["vane_roll"] == pytest.approx(0.23, abs=0.02)
    assert h["Q"] == pytest.approx(0.427, abs=0.01)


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


def test_airframe_parts_print_without_inner_support(built):
    from conceptual_design.detail.printing import check_parts
    bad = {k: v for k, v in check_parts(built[1]).items() if not v["ok"]}
    assert not bad


def test_servo_lead_reaches_the_fuselage(built):
    """The 3-pin plug passes the wing and the shell; the flat lead then lies clear with everything fitted."""
    import cadquery as cq
    _, m, _ = built
    t, z = m.x_tab, m.c["wing"]["z_spar"] - .75
    y1 = m.parts["servo_aileron_R"].solid.val().BoundingBox().ymin - .1

    def hits(st0, st1, ya, yb, za, zb, sg, skip=("none",)):
        s = cq.Solid.makeBox(st1 - st0, yb - ya, zb - za, cq.Vector(-st1, ya if sg > 0 else -yb, za))
        return [n for n, p in m.parts.items() if not n.startswith(skip) and p.solid.val().intersect(s).Volume() > 0.01]

    for sg in (1, -1):
        assert not hits(t - 15.8, t - 7.8, 55, y1, z - 1.5, z + 1.5, sg)             # plug, servo pocket to root
        assert not hits(t - 5, t + 3, 20, 62, z - 1.5, z + 1.5, sg, ("wing", "J12"))  # plug, through the tab opening
        for run in ((t - 14, t - 10, 48.6, y1, 7.5, 9), (t - 14, t - 10, 48.5, 50, 7.5, 14.6),      # out, round the beam,
                    (t - 14, t - 4, 48.5, 50, 13.2, 14.7), (t - 7.8, t - 3.8, 15, 50, 13.2, 14.7)):  # and in below it
            assert not hits(*run, sg), run


def test_bent_shaft_tips_the_aileron_as_the_formula_says(built):
    """The bent end stays in the aileron slot at every angle: tan(aileron) = tan(bend) sin(shaft)."""
    import cadquery as cq
    _, m, _ = built
    k, tilt = m.ail_kin, math.radians(m.c["wing"]["drive"]["tilt"])
    for psi in (-35, -20, 0, 15, 39):
        p = math.radians(psi)
        aft, down = math.cos(k["bend"]), math.sin(k["bend"]) * math.sin(p)
        assert math.atan2(down, aft) == pytest.approx(math.atan(math.tan(k["bend"]) * math.sin(p)))
    # and in the model: shaft and aileron never touch by more than noise
    from conceptual_design.detail.analysis import aileron_group
    for s in ("R", "L"):
        for th in (-20, -10, 0, 10, 20):
            mv = aileron_group(m, s, th)
            assert mv[f"aileron_{s}"].intersect(mv[f"aileron_shaft_{s}"]).Volume() < 0.02, (s, th)
            assert mv[f"aileron_liner_{s}"].intersect(mv[f"aileron_shaft_{s}"]).Volume() < 0.02, (s, th)
    # neutral: the whole bent end lies in the slot, with less than 0.15 mm around it
    ail = m.parts["aileron_R"].solid.val()
    for r in (3.6, 5, 6.5):
        c = cq.Vector(-(k["xh"] + r * math.cos(k["bend"]) * math.cos(tilt)), k["y"] + r * math.sin(k["bend"]),
                      k["zh"] + r * math.cos(k["bend"]) * math.sin(tilt))
        assert not ail.isInside(c)
        for s in (1, -1):
            assert ail.isInside(c + cq.Vector(0, 0, s * 1.6)), (r, s)


def test_nothing_of_the_aileron_drive_leaves_the_wing(built):
    """Every drive part stays inside the outline of the aerofoil."""
    _, m, _ = built
    out = m._prism(m._section(-0.05), 400, 540)
    for n in ("servo_aileron_R", "servo_arm_aileron_R", "aileron_coupler_R", "aileron_shaft_R", "aileron_hinge_R",
              "servo_cover_R", "J36_R_setscrew", *(k for k in m.parts if k.startswith(("J24_", "J35_")))):
        s = m.parts[n].solid.val()
        if s.Center().y > 0:
            assert s.cut(out.val()).Volume() < 0.05, n


def test_aileron_drive_goes_together_in_order(built):
    """Servo with coupler in from below, shaft in from behind, aileron over the bend, hinge pin from the tip."""
    _, m, _ = built
    t = math.radians(m.c["wing"]["drive"]["tilt"])
    servo = ["servo_aileron_R", "servo_arm_aileron_R", "servo_arm_screw_R", "aileron_coupler_R", "J36_R_insert", "J36_R_setscrew",
             *(n for n in m.parts if n.startswith("J35_") and m.parts[n].solid.val().Center().y > 0)]
    late = ("aileron_R", "aileron_liner_R", "hinge_pin_R", "J37_R", "wing_L", "wing_tip_L")
    for k in (1, 3, 8, 20):
        assert not _hits(m, servo, (k * math.sin(t), 0, k * math.cos(t)), ("aileron_shaft_R", "servo_cover_R", "J24", *late)), k
    for k in (1, 5, 20, 45, 80):
        assert not _hits(m, ["aileron_shaft_R"], (-k * math.cos(t), 0, k * math.sin(t)), ("J36_R", *late)), k
        assert not _hits(m, ["hinge_pin_R"], (0, k, 0), ("J37_R",)), k
    for k in (.5, 2, 5, 10, 20):
        assert not _hits(m, ["aileron_R", "aileron_liner_R"], (-k * math.cos(t), 0, k * math.sin(t)), ("hinge_pin_R", "J37_R")), k


def test_hinge_gap_is_closed_at_every_angle(built):
    """Straight lines from above and below: a solid part before the hinge axis, and never the shaft first."""
    import cadquery as cq
    from conceptual_design.detail.analysis import aileron_group
    _, m, _ = built
    k, w = m.ail_kin, m.c["wing"]
    y0 = w["span"] / 2 - w["aileron_span"]
    lug_ends = [q for a, b in ((1.6, 8.8), *((q, q + 4) for q in w["hinge_lugs"])) for q in (a - .125, b + .125)]
    solid = m.parts["aileron_hinge_R"].solid.val(), m.parts["wing_R_outer"].solid.val()
    for th in (-20, 0, 20):
        mv = aileron_group(m, "R", th)
        for i in range(1, 63):
            if any(abs(i + .37 - q) < .2 for q in lug_ends):
                continue                                            # the 0.25 mm slits beside the lugs
            for fwd in (-1.5, -.5, .3, .8, 1.3, 2.5):
                for up in (1, -1):                                  # from outside to 1.2 mm from the axis
                    p = cq.Vector(-k["xh"] + fwd, y0 + i + .37, k["zh"] - up * 9)
                    ray = cq.Edge.makeLine(p, p + cq.Vector(0, 0, up * 7.8))
                    assert any(ray.distance(q) < 1e-6 for q in (*solid, mv["aileron_R"])), (th, i, fwd, up)
                    if ray.distance(mv["aileron_shaft_R"]) < 1e-6:      # then plastic must lie in front of it
                        first = [min(abs(z - p.z) for z in (bb.zmin, bb.zmax)) for q in (mv["aileron_shaft_R"], *solid, mv["aileron_R"])
                                 if ray.distance(q) < 1e-6 for bb in [ray.intersect(q).BoundingBox()]]
                        assert first[0] > min(first[1:]) + 0.3, (th, i, fwd, up)


def test_moving_drive_parts_keep_a_printable_gap(built):
    """Printed parts can be 0.2 mm off: nothing that moves may come closer than that to a fixed part."""
    from conceptual_design.detail.analysis import aileron_group
    _, m, _ = built
    S = {n: p.solid.val() for n, p in m.parts.items()}
    for th in (-20, 0, 20):
        mv = aileron_group(m, "R", th)
        for a, b in (("aileron_coupler_R", "servo_cover_R"), ("aileron_coupler_R", "wing_R_outer"),
                     ("aileron_R", "wing_R_outer"), ("aileron_R", "aileron_hinge_R"), ("aileron_R", "wing_tip_R")):
            assert mv[a].distance(S[b]) > 0.2, (th, a, b)


def test_wing_section_is_the_naca_33112(built):
    """Printed outline against the exact section, set nose up by the incidence: no ripple from the spline."""
    import cadquery as cq
    import numpy as np
    from conceptual_design.detail.section import coordinates
    _, m, _ = built
    w = m.c["wing"]
    ch, z0, t = w["chord"], w["z_spar"] + m._camber(w["x_frac_spar"]) * w["chord"], math.radians(w["incidence"])
    assert w["naca"] == "33112"
    slab = m._prism(m._section(), 500, 501).val()
    xu, yu, xl, yl = coordinates(w["naca"], 3000)
    S = []
    for X, Y in ((xu, yu), (xl, yl)):
        p = [(m.x_le + a * ch - m.x_spar, z0 - b * ch - w["z_spar"]) for a, b in zip(X, Y)]
        S.append(sorted((m.x_spar + a * math.cos(t) - b * math.sin(t), w["z_spar"] + a * math.sin(t) + b * math.cos(t)) for a, b in p))
    for f in (.05, .1, .2, .4, .6, .8, .9, .94, .96, .97, .98, .99):
        cut = slab.intersect(cq.Solid.makeBox(.02, 2, 80, cq.Vector(-(m.x_le + f * ch) - .01, 499.5, -40))).BoundingBox()
        zu, zl = (np.interp(m.x_le + f * ch, *zip(*q)) for q in S)
        assert abs(cut.zmin - zu) < 0.05 and abs(cut.zmax - zl) < 0.05, f


def test_wing_halves_slide_off_with_one_screw_removed(built):
    _, m, _ = built
    half = [n for n in m.parts if n.startswith(("wing_R", "wing_root_R", "wing_tip_R", "wing_joint_rod_R", "servo_aileron_R", "servo_cover_R",
                                                "servo_arm_aileron_R", "servo_arm_screw_R", "aileron", "hinge_pin_R", "J37_R"))
            and "_L" not in n]
    for dy in (1, 5, 12, 30, 80, 250):
        assert not _hits(m, half, (0, dy, 0), ("J12", "J24", "J35", "J36", "wing_L")), dy


def test_one_screw_from_above_holds_the_wing(built):
    """A 5 mm driver reaches J12 straight from above with the lid off, and nothing needs holding from below."""
    import cadquery as cq
    _, m, _ = built
    y = m.c["frame"]["y_lon"]
    drv = cq.Solid.makeCylinder(2.5, 90, cq.Vector(-m.x_tab, y, -5.9), cq.Vector(0, 0, -1))
    assert not [n for n, p in m.parts.items() if not n.startswith(("J12", "lid", "J06")) and p.solid.val().intersect(drv).Volume() > .01]
    assert "J12_1_insert" in m.parts and "J12_1_nut" not in m.parts


def test_root_plate_closes_the_wing_and_goes_in_from_the_root(built):
    _, m, _ = built
    root, panel = m.parts["wing_root_R"].solid.val(), m.parts["wing_R_inner"].solid.val()
    assert 0.05 < root.distance(panel) < 0.15                       # glue gap between the skins
    for k in (1, 5, 20):
        assert not [h for h in _hits(m, ["wing_root_R"], (0, -k, 0), ()) if "wing_R_inner" in str(h)], k


def test_spar_bore_is_loose_with_tight_ends(built):
    import cadquery as cq
    cfg, m, _ = built
    w = cfg["wing"]
    def rub(y0, y1, d):
        rod = cq.Solid.makeCylinder(d / 2, y1 - y0, cq.Vector(-m.x_spar, y0, w["z_spar"]), cq.Vector(0, 1, 0))
        return sum(m.parts[f"wing_R_{s}"].solid.val().intersect(rod).Volume() for s in ("inner", "outer"))
    assert rub(50, 500, 8.19) < 0.01
    assert rub(72, 484, 8.39) < 0.01 < rub(486, 500, 8.39)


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


def test_battery_stops_keep_it_off_the_camera_computer(built):
    _, m, _ = built
    b = m.parts["battery"].solid.val()
    for dx in (1.0, -1.0):
        assert {o for _, o in _hits(m, ["battery"], (dx, 0, 0))} >= {"battery_tray"}
    assert b.distance(m.parts["camera_computer"].solid.val()) > 5
    for n, p in m.parts.items():
        if n.startswith("J") and p.solid.val().BoundingBox().xmax > -230 and n.endswith(("screw", "nut")):
            assert p.solid.val().distance(b) > (0.1 if n.startswith("J11") else 3.0), n     # J11 heads are taped over


def test_battery_lifts_out_with_only_the_lid_off(built):
    _, m, _ = built
    for dz in (-3, -10, -25, -60):
        assert not _hits(m, ["battery"], (0, 0, dz), ("lid", "J06", "J27", "strap")), dz


def test_wing_and_vanes_keep_their_distance(built):
    """The vane lever arm in hover stays above 300 mm; the long motor moved the vanes aft (ADR-0039)."""
    cfg, m, r = built
    assert 320 < cfg["tail"]["x_vane_hinge"] - r["cg"] < 340


def test_electronics_sit_on_tape_and_tape_on_a_shelf(built):
    _, m, _ = built
    S = {n: p.solid.val() for n, p in m.parts.items()}
    for n, on in (*((k, "battery_tray") for k in ("radio", "pm", "rx", "ubec", "airspeed")), ("flight_controller", "fc_tray")):
        assert S[n].distance(S[f"tape_{n}"]) < 0.05 and S[f"tape_{n}"].distance(S[on]) < 0.05, n


def test_frame_drops_into_the_lower_shell(built):
    _, m, _ = built
    group = [n for n in m.parts if n.startswith(("longeron", "crossbeam", "battery_tray", "strap_battery", "tape_",
                                                 "radio", "pm", "rx", "ubec", "airspeed"))]
    fixed = [n for n in m.parts if n not in group and not n.startswith("shell_lower")]
    for dz in (-2, -5, -9, -15, -25, -40):
        assert not _hits(m, group, (0, 0, dz), fixed), dz


def test_lid_lifts_straight_off_and_overlaps_at_the_nose(built):
    _, m, _ = built
    lid = [n for n in m.parts if n.startswith("lid")]
    off = ("J06", "J27", "wing", "J12", "J01")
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
    assert max(m.blade_station(r)[0] for r in range(14, 100)) == pytest.approx(20.0, abs=0.1)     # chord is an estimate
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
    assert [c.item for c in built[2]["checks"] if not c.ok] == ["Propeller reaction in hover", "Motor heat, time", "Crosswind in hover"]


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
    assert r["M"] == pytest.approx(2.806, abs=0.03)
    assert r["cg"] == pytest.approx(355.7, abs=3.0)
    assert r["prop"]["TW_land"] == pytest.approx(1.38, abs=0.03)
    assert abs(r["trim"]["M"]) == pytest.approx(0.107, abs=0.03)


def test_hover_inputs_follow_the_mass(built):
    """The vane check reads thrust and torque from the config: they must match the solved aircraft."""
    cfg, _, r = built
    assert cfg["tail"]["hover_T"] == pytest.approx(r["M"] * 9.80665, rel=0.02)
    assert cfg["tail"]["hover_Q"] == pytest.approx(r["prop"]["Q_hover"], rel=0.03)


def test_nut_blocks_fit_inside_the_longerons(built):
    """Blocks touch nothing in the tube, sit on the wall the screw passes, and slide in from the end."""
    _, m, _ = built
    blocks = [n for n in m.parts if n.startswith("J") and n.endswith("_block")]
    assert len(blocks) == 14 and not [n for n in m.parts if "rivnut" in n]
    for n in blocks:
        b = m.parts[n].solid.val()
        tube = m.parts["longeron_L" if b.Center().y < 0 else "longeron_R"].solid.val()
        assert b.intersect(tube).Volume() < 1e-3 and b.distance(tube) < 0.2, n
        for dx in (15, 60, 200):
            assert b.translate(cq_vec(dx, 0, 0)).intersect(tube).Volume() < 1e-3, n


def test_weight_sits_on_the_thrust_line(built):
    assert abs(built[2]["trim"]["z_cg"]) < 2.0


def test_print_checker_tells_a_ledge_from_a_roof():
    """A shelf on one wall is a ledge.  A roof on three joined walls is a bridge, although its support is one piece."""
    import cadquery as cq
    from conceptual_design.detail.printing import check
    base = cq.Workplane("XY").box(30, 30, 2, centered=(True, True, False))
    shelf = base.union(cq.Workplane("XY").box(4, 30, 20, centered=(True, True, False)).translate((-13, 0, 0))).union(
        cq.Workplane("XY").box(12, 30, 2, centered=(False, True, False)).translate((-13, 0, 18)))
    r = check(shelf.val(), h=0.5, bed_support=0)
    assert r["ledge"] > 8 and r["bridge"] == 0
    room = base.union(cq.Workplane("XY").box(20, 14, 20, centered=(True, True, False)).cut(
        cq.Workplane("XY").box(18, 8, 16, centered=(False, True, False)).translate((-7, 0, 2))))
    r = check(room.val(), h=0.5, bed_support=0)
    assert r["ledge"] == 0 and 7 < r["bridge"] < 9
