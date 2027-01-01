"""
detail/cad.py -- manufacturable solid model of the tail-sitter (ADR-0020).

Every printed, cut and bought part, down to individual screws, nuts and
inserts, is a separate solid.  Holes are generated FROM the fastener list,
so the model, the hole tables, the joint calculations and the BOM cannot
disagree.  Body axes FRD, origin at the nose tip, millimetres.
"""
from __future__ import annotations

import math
from functools import partial
from types import SimpleNamespace
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Sequence, Tuple

import cadquery as cq
from scipy.interpolate import PchipInterpolator

from conceptual_design.prop_geometry import ClarkYSection, clark_y_points

from .section import camber, coordinates

CLARK_Y = Path(__file__).resolve().parents[3] / "config/airfoils/clarky.dat"
Vec = Tuple[float, float, float]
DIAG = (45.0, 135.0)          # through-tube azimuths [deg], from +z about +x
VANE_AZ = {"T": 0.0, "R": 90.0, "B": 180.0, "L": 270.0}
N_SEC = 17                    # points per blade-section surface
FIT = 0.10                    # radial running/glue clearance on bores [mm]


@dataclass
class Part:
    name: str
    solid: cq.Workplane
    material: str
    kind: str                 # print | cut | cots | fastener
    fill: float = 1.0
    mass_g: float | None = None    # catalogue mass overrides volume x rho
    note: str = ""
    holes: List[dict] = field(default_factory=list)


@dataclass
class Fastener:
    joint: str
    size: str
    L: float
    p: Vec                    # underside of head (station, y, z)
    d: Vec                    # screw direction in (station, y, z)
    clear: Sequence[str]      # parts drilled to clearance
    anchor: str               # nut | insert | tapped | block
    into: str = ""            # part receiving the insert / thread
    grip: float = 0.0         # head underside -> nut face / insert mouth
    std: str = "ISO 7380-1 A2"
    light: bool = False       # aluminium 7075 screw and nut (non-critical joints)


# ------------------------------------------------------------------ helpers
def _v(p: Vec) -> cq.Vector:
    """(station, y, z) -> body coordinates."""
    return cq.Vector(-p[0], p[1], p[2])


def cyl(p: Vec, d: Vec, L: float, dia: float, bore: float = 0.0) -> cq.Workplane:
    s = cq.Solid.makeCylinder(dia / 2, L, _v(p), _v(d))
    if bore:
        s = s.cut(cq.Solid.makeCylinder(bore / 2, L, _v(p), _v(d)))
    return cq.Workplane(obj=s)


def box(x0, x1, y0, y1, z0, z1) -> cq.Workplane:
    return cq.Workplane(obj=cq.Solid.makeBox(
        abs(x1 - x0), abs(y1 - y0), abs(z1 - z0),
        cq.Vector(-max(x0, x1), min(y0, y1), min(z0, z1))))


def slab(pts, x0, x1) -> cq.Workplane:
    """Polygon of (y, z) points, extruded from station x0 to x1."""
    return cq.Workplane("YZ", origin=(-x1, 0, 0)).polyline(pts).close().extrude(x1 - x0)


class Outline(list):
    """Section points: the upper surface to its trailing edge, then the lower surface back."""
    n_upper = 0


def slab_y(pts, y0, y1) -> cq.Workplane:
    """Polygon of (station, z) points, extruded from y0 to y1."""
    return cq.Workplane("XZ", origin=(0, y1, 0)).polyline([(-x, z) for x, z in pts]).close().extrude(y1 - y0)


NOSE = 2.45     # nose radius of the aileron and its lugs
LIP = 4.0       # the wing skin stops this far ahead of the hinge; the beam is flush from there


def radial(az: float) -> Vec:
    """Unit radial vector at azimuth az (0 = +z, 90 = -y ... rotation about +x)."""
    a = math.radians(az)
    return (0.0, -math.sin(a), math.cos(a))


def polar(st: float, r: float, az: float) -> Vec:
    u = radial(az)
    return (st, r * u[1], r * u[2])


def bent_rod(p: Vec, q: Vec, into: Vec, depth: float, dia: float = 1.5) -> cq.Workplane:
    """Pushrod from p to q with a plain 90 deg leg along `into` at each end: it drops straight into both arms."""
    ax = tuple(b - a for a, b in zip(p, q))
    n = math.sqrt(sum(v * v for v in ax))
    wp = cyl(p, tuple(v / n for v in ax), n, dia)
    for e in (p, q):
        wp = wp.union(cyl(e, into, depth, dia)).union(cq.Workplane(obj=cq.Solid.makeSphere(
            dia / 2, cq.Vector(), cq.Vector(0, 0, 1), -90, 90, 360).moved(cq.Location(_v(e)))))
    return wp


def keeper(e: Vec, along: Vec, into: Vec, face: float, dia: float = 1.5) -> cq.Workplane:
    """Snap keeper: a plate on the leg behind the arm (from `face` below the wire) and a riser clipped on the wire."""
    pl = cq.Plane(origin=_v(e), xDir=_v(along), normal=_v(into))
    k = (cq.Workplane(pl).workplane(offset=face).center(1.65, 0).rect(5.7, 2.6).extrude(1.3)
         .union(cq.Workplane(pl).workplane(offset=-.6).center(4.05, 0).rect(.9, 2.6).extrude(face + 1.9)))
    return k.cut(cyl(e, into, 10, dia)).cut(cyl(e, along, 10, dia))


def wedge(pts, lo: float, hi: float, plane: str = "y") -> cq.Workplane:
    """Prism over (station, y) points between two z values, or (station, z) points between two y values."""
    q = [(-s, v) for s, v in pts]
    if plane == "y":
        return cq.Workplane("XY", origin=(0, 0, lo)).polyline(q).close().extrude(hi - lo)
    return cq.Workplane("XZ", origin=(0, hi, 0)).polyline(q).close().extrude(hi - lo)


def rot(wp: cq.Workplane, az: float) -> cq.Workplane:
    return wp.rotate((0, 0, 0), (1, 0, 0), az)


def revolve(pts: Sequence[Tuple[float, float]]) -> cq.Workplane:
    """Closed (station, radius) polygon revolved about the body axis."""
    return (cq.Workplane("XY").polyline([(-s, r) for s, r in pts]).close()
            .revolve(360, (0, 0, 0), (1, 0, 0)))


class Hull:
    """Same meridian law as fuselage_design.fuselage_radius, free mid-length."""

    def __init__(self, h: dict):
        self.h = h
        self.R = h["D"] / 2
        self.dx = h["L"] - 560.0            # tail details below are drawn for a 560 mm hull and move with it

    def r(self, s: float) -> float:
        h, R = self.h, self.R
        if s < h["L_nose"]:
            u = (h["L_nose"] - s) / h["L_nose"]
            return R * math.sqrt(max(0.0, 1 - u * u))
        if s <= h["x_tail"]:
            return R
        q = min(1.0, (s - h["x_tail"]) / (h["L"] - h["x_tail"]))
        return R - (R - h["r_end"]) * q * q * (3 - 2 * q)

    def stations(self, a: float, b: float, n: int = 60) -> List[float]:
        pts = {a, b}
        for i in range(n + 1):
            # cosine clustering at the nose tip
            pts.add(h_ := self.h["L_nose"] * (1 - math.cos(math.pi / 2 * i / n)))
            pts.add(self.h["x_tail"] + (self.h["L"] - self.h["x_tail"]) * i / n)
            del h_
        return sorted(s for s in pts if a <= s <= b)

    def body(self, a: float, b: float, off: float = 0.0) -> cq.Workplane:
        """Solid of revolution; nose and boattail are true splines, not facets."""
        ss = [s for s in self.stations(a, b) if self.r(s) + off > 0.3]
        def P(s):
            return (-s, self.r(s) + off)
        w = cq.Workplane("XY").moveTo(-ss[0], 0.0).lineTo(*P(ss[0]))
        cuts = [ss[0]] + [c for c in (self.h["L_nose"], self.h["x_tail"]) if ss[0] < c < ss[-1]] + [ss[-1]]
        for u, v in zip(cuts, cuts[1:]):
            if u >= self.h["L_nose"] and v <= self.h["x_tail"]:
                w = w.lineTo(*P(v))
            else:
                seg = [s for s in ss if u < s < v]
                n = max(1, len(seg) // 14)
                w = w.spline([P(s) for s in seg[::n] if v - s > 0.4 and s - u > 0.05] + [P(v)], includeCurrent=True)
        return w.lineTo(-ss[-1], 0.0).close().revolve(360, (0, 0, 0), (1, 0, 0))


# ------------------------------------------------------------------ model
class DetailModel:
    def __init__(self, cfg: dict, x_wing_le: float):
        self.c = cfg
        self.x_le = x_wing_le
        self.hull = Hull(cfg["hull"])
        self._hover_design()
        self.parts: Dict[str, Part] = {}
        self.fasteners: List[Fastener] = []
        self._fuselage()
        self._equipment()
        self._nose_and_pitot()
        self._wing()
        self._tail()
        self._apply_fasteners()
        self._tube_bores()

    def _tube_bores(self):
        """List tube, pin and bearing bores in the same tables as the screw holes."""
        q, w = self.c["tail"], self.c["wing"]
        def rec(part, tag, dia, p, d, typ):
            self.parts[part].holes.append(dict(joint=tag, dia=dia, p=p, d=d, type=typ))
        ds, dt = q["d_strut"][0] + 2 * FIT, q["d_stator"][0] + 2 * FIT
        ur = q["leg_foot"][0] - q["leg_root"][0]
        us = q["leg_foot"][1] - q["leg_root"][1]
        n = math.hypot(ur, us)
        for i, az in enumerate((45, 135, 225, 315)):
            u = radial(az)
            for part, r in (("duct", 127.0), ("tailcone", self.hull.r(q["x_strut"][i % 2]))):
                rec(part, "STRUT", ds, polar(q["x_strut"][i % 2], r, az), u, "strut tube, through")
            for part, r in (("duct", 113.5), ("centerbody", self.hull.h["r_end"])):
                rec(part, "STATOR", dt, polar(q["x_stator"][i % 2], r, az), u, "stator tube, through")
            rec("duct", "LEG", 8 + 2 * FIT, polar(q["leg_root"][1], q["leg_root"][0], az),
                (us / n, ur / n * u[1], ur / n * u[2]), "leg tube, 34 deep")
        for az in VANE_AZ.values():
            rec("vane_cartridge", "BRG", 9.05, polar(q["x_vane_hinge"], 34.0, az), radial(az), "684ZZ seats, r 20.5 and 34, 4 deep")
        xv, dsh, fl = q["x_vane_hinge"], q["vane_shaft_d"], q["vane_shaft_d"] / 2 - .6
        rr = self.hull.h["r_end"] + 1.0
        for nm, az in VANE_AZ.items():
            u, tg = radial(az), radial(az + 90)
            neg = tuple(-t for t in tg)
            rec(f"vane_lever_{nm}", "SHAFT", dsh, polar(xv, 24.55, az), u, "bore H7, through")
            rec(f"vane_lever_{nm}", "J26", 2.5, polar(xv, 27.6, az), tg, "tap M3 to the bore")
            rec(f"vane_lever_{nm}", "ROD", 1.52, tuple(a + 10 * b for a, b in zip(polar(xv, 30.7, az), tg)), u, "through")
            for k in "ab":
                rec(f"vane_root_{k}_{nm}", "SHAFT", dsh + .1, polar(xv, rr, az), u, "half groove, flat at 1.4")
            for r_, d_, n_ in ((rr + 2.5, tg, "4 long"), (rr + 2.5, neg, "4 long")):
                rec(f"vane_shaft_{nm}", "FLAT", 2 * fl, tuple(a + fl * b for a, b in zip(polar(xv, r_, az), d_)), d_,
                    f"flat 0.6 deep, {n_}")
        for sd, sg in (("L", -1), ("R", 1)):
            yl = self.c["frame"]["y_lon"] * sg
            rec(f"saddle_spar_{sd}", "SPAR", 8 + 2 * FIT, (self.x_spar, yl, w["z_spar"]), (0, 1, 0), "through")
            rec(f"saddle_pin_{sd}", "PIN", 4 + 2 * FIT, (self.x_pin, yl, self.z_pin), (0, 1, 0), "through")

    def _hover_design(self):
        """Duct-exit flow in hover, used by the vane control check."""
        from .vanes import hover_exit
        L, q = self.c["loads"], self.c["tail"]
        self.exit_design = hover_exit(q["hover_T"], q["hover_Q"], L["rho"], self.c["hull"]["r_end"] / 1000,
                                      q["r_duct_in"] / 1000)

    # -- bookkeeping
    def add(self, name, solid, material, kind, fill=1.0, mass=None, note=""):
        self.parts[name] = Part(name, solid, material, kind, fill, mass, note)

    def fix(self, *a, **k):
        self.fasteners.append(Fastener(*a, **k))

    def grow(self, name, wp):
        self.parts[name].solid = self.parts[name].solid.union(wp)

    def cut(self, name, wp):
        self.parts[name].solid = self.parts[name].solid.cut(wp)

    # ---------------------------------------------------------- fuselage
    def _fuselage(self):
        h, f, H = self.c["hull"], self.c["frame"], self.hull
        # wing-dependent crossbeams: ahead of the spar, behind it, aft of the pin
        self.x_tab = self.x_spar + 34.0
        x_j04 = self.x_pin + 12.05, 411.0 + H.dx                       # both pairs of tailcone screws
        self.x_cross = [*f["x_cross"], self.x_spar + 22.5, min(self.x_pin + 24.4, sum(x_j04) / 2)]    # last one between them
        s, t = f["side"], f["wall"]
        yl, a, b = f["y_lon"], *f["x_lon"]
        fill = self.c["print_fill"]["default"]
        BIG = 200.0

        shell = H.body(self.c["nose"]["x_ring"], h["x_tail"]).cut(H.body(0, h["x_tail"] + 1, -h["t_skin"]))
        lower = shell.intersect(box(-1, h["x_tail"], -BIG, BIG, h["z_split"], BIG))
        lid = shell.intersect(box(-1, h["x_lid_aft"], -BIG, BIG, -BIG, h["z_split"] - 0.2))

        # longeron landing pads: flat 0.65 mm fill so screws do not pull the skin in
        self.x_side = [*f["x_shell_screw"], self.x_spar, x_j04[0]]   # last one: between J14 and J03
        y_seat = yl + s / 2 + 1.5            # recessed head seat, flush with the skin
        solid = H.body(0, h["x_tail"], -0.45)      # pads fuse into mid-skin
        for x in self.x_side:
            for sg in (-1, 1):
                # 45 deg run-in on the side that faces the bed
                e = -1 if x < h["x_seam"] else 1
                yp = sg * (yl + s / 2 + 0.05)
                run = wedge([(x + e * 5.9, yp), (x + e * 5.9, sg * 53), (x + e * 10.4, sg * 53)], -4, 3.95)
                if x < h["x_tail"] - 12:
                    lower = lower.union(run.intersect(H.body(100, h["x_tail"], -0.45)))
                lower = lower.union(
                    box(x - 6, x + 6, sg * (yl + s / 2 + 0.05), sg * 60, -4, 3.95)
                    .intersect(solid)
                    .intersect(box(-1, h["x_tail"], -BIG, BIG, h["z_split"], BIG)))

        xs = h["x_seam"]
        def inner(lo, hi):
            return (H.body(lo, hi, -h["t_skin"] - 0.1)
                                        .cut(H.body(lo - 1, hi + 1, -h["t_skin"] - 1.3)))
        # 8 mm glue lap at the print seam, kept clear of the longerons
        ri = H.R - h["t_skin"]
        lap = inner(xs - 8, xs + 8).union(revolve([(xs - 9.6, ri + .05), (xs - 7.9, ri - 1.3), (xs - 7.9, ri + .05)]))
        lap_lo = lap.intersect(box(xs - 10, xs + 9, -BIG, BIG, 6, BIG))
        lap_up = lap.intersect(box(xs - 10, xs + 9, -BIG, BIG, -BIG, -14))
        def shim(z0, z1):
            return (H.body(xs - 8, xs, -h["t_skin"] + 0.01)
                                       .cut(H.body(xs - 9, xs + 1, -h["t_skin"] - 0.2))
                                       .intersect(box(xs - 9, xs + 9, -BIG, BIG, z0, z1)))
        for nm, sh, lp, zz in (("shell_lower", lower, lap_lo, (6, BIG)),
                               ("lid", lid, lap_up, (-BIG, -14))):
            fwd = sh.intersect(box(-1, xs, -BIG, BIG, -BIG, BIG)).union(lp).union(shim(*zz))
            aft = sh.intersect(box(xs, h["L"], -BIG, BIG, -BIG, BIG))
            self.add(f"{nm}_fwd", fwd, "PETG", "print")
            self.add(f"{nm}_aft", aft, "PETG", "print")

        def tube(o, i):
            return o.cut(i)
        for nm, sg in (("L", -1), ("R", 1)):
            self.add(f"longeron_{nm}", tube(
                box(a, b, sg * yl - s / 2, sg * yl + s / 2, -s / 2, s / 2),
                box(a - 1, b + 1, sg * yl - s / 2 + t, sg * yl + s / 2 - t,
                    -s / 2 + t, s / 2 - t)), "AL6060", "cut")
        hl = f["L_cross"] / 2
        for i, x in enumerate(self.x_cross, 1):
            self.add(f"crossbeam_{i}", tube(
                box(x - s / 2, x + s / 2, -hl, hl, 4, 12),
                box(x - s / 2 + t, x + s / 2 - t, -hl - 1, hl + 1, 4 + t, 12 - t)),
                "AL6060", "cut")
            for sg in (-1, 1):
                side = "L" if sg < 0 else "R"
                self.fix("J03 longeron-crossbeam", "M3", 25, (x, sg * yl, -4), (0, 0, 1),
                         [f"longeron_{side}", f"crossbeam_{i}"], "nut", grip=16, light=True)

        # shell -> longeron side screws (the last pair also clamps the tailcone tongues)
        for x in self.x_side:
            for sg in (-1, 1):
                side = "L" if sg < 0 else "R"
                seg = "fwd" if x < xs else "aft"
                y0 = sg * y_seat
                clear = [f"shell_lower_{seg}", f"longeron_{side}"]
                grip = abs(y0) - (yl - s / 2)
                if x == self.x_side[-1]:
                    self.fix("J04 tailcone-longeron", "M3", 20, (x, y0, 0), (0, -sg, 0),
                             clear + ["tailcone"], "nut", grip=grip + f["t_tongue"])
                else:
                    # nut block inside the tube: no nut or screw tip on the battery side
                    self.fix("J01 shell-longeron", "M3", 8, (x, y0, 0), (0, -sg, 0),
                             clear[:1], "block", clear[1], grip=abs(y0) - (yl + s / 2), light=True)

        # lid drops straight on: two screws into each longeron, one in the tailcone, one in the nose ring
        yi = yl - s / 2
        for x in f["x_lid_screw"]:
            seg, e = ("fwd", -1) if x < xs else ("aft", 1)       # run-in toward the bed: nose end or lid aft end
            for sg in (-1, 1):
                y0, y1 = sorted((sg * (yi - .5), sg * 60))
                lug = (box(x - 4.4, x + 4.4, y0, y1, -10, -4.2)
                       .union(wedge([(x + e * 4.3, sg * (yi - .5)), (x + e * 4.3, sg * 54), (x + e * 18, sg * 54)], -10, -4.2))
                       .intersect(H.body(x - 19, x + 19, -0.4)))
                self.grow(f"lid_{seg}", lug)
                self.cut(f"lid_{seg}", cyl((x, sg * yl, -60), (0, 0, 1), 50, 7.0))
                self.fix("J06 lid-longeron", "M3", 12, (x, sg * yl, -10), (0, 0, 1), [f"lid_{seg}"], "block",
                         f"longeron_{'L' if sg < 0 else 'R'}", grip=6, light=True)

        # belly window + ESC cold plate
        x0 = f["x_esc_plate"]
        eL, eW, eH = self.c["cots"]["esc"]["dims"]
        x1 = x0 + eL + 16.0                      # room for the plate screws at both ends
        self.x_esc = (x0 + 8, x0 + 8 + eL)
        self.cut("shell_lower_aft", wedge(
            [(x0 + 7, -2), (x0 + 7, 2), (x0 + 20, 15), (x1 - 7, 15), (x1 - 7, -15), (x0 + 20, -15)], 40, 60))
        self.add("esc_cold_plate", box(x0, x1, -18, 18, 48.0, 50.0)
                 .intersect(H.body(x0 - 12, x1 + 18, -h["t_skin"] - 0.05)), "AL6061", "cut")
        for x in (x0 + 3.5, x1 - 3.5):
            for y in (-8.0, 8.0):
                z0 = math.sqrt(H.R ** 2 - y * y)
                self.grow("shell_lower_aft", box(x - 3.4, x + 3.4, y - 4, y + 4, 50.05, 60)
                          .union(wedge([(x + 3.3, 50.05), (x + 3.3, 54), (x + 7.2, 54)], y - 4, y + 4, "z"))
                          .intersect(H.body(x0 - 12, x1 + 18, -0.4)))
                self.fix("J07 cold plate", "M3", 10, (x, y, z0), (0, 0, -1),
                         ["shell_lower_aft", "esc_cold_plate"], "nut", grip=z0 - 48.0, light=True)
        e = self.c["cots"]["esc"]
        self.add("esc", box(*self.x_esc, -eW / 2, eW / 2, 47.9 - eH, 47.9), "COTS", "cots",
                 mass=e["mass"], note=e["pn"])
        # arming plug: the last connection, made from outside with the lid closed
        ar = self.c["cots"]["arming"]
        (fl, fw, ft), (bl, bw, bh), xq = ar["flange"], ar["body"], f["x_arming"]
        zf = math.sqrt(H.R ** 2 - (fw / 2) ** 2) - h["t_skin"] - .6            # flat seat for the flange, inside the belly skin
        seat = box(xq - fl / 2 - .8, xq + fl / 2 + .8, -fw / 2 - .8, fw / 2 + .8, zf, 60).union(
            wedge([(xq - fl / 2 - .7, zf), (xq - fl / 2 - .7, 54), (xq - fl / 2 - 5.5, 54)], -fw / 2 - .8, fw / 2 + .8, "z"))
        self.grow("shell_lower_fwd", seat.intersect(H.body(xq - 20, xq + 20, -.4)))
        self.cut("shell_lower_fwd", box(xq - bl / 2 - .2, xq + bl / 2 + .2, -bw / 2 - .2, bw / 2 + .2, 30, 60))
        self.add("arming_socket", box(xq - fl / 2, xq + fl / 2, -fw / 2, fw / 2, zf - ft - .05, zf - .05).union(
            box(xq - bl / 2, xq + bl / 2, -bw / 2, bw / 2, zf - bh, H.R - .9)), "COTS", "cots", mass=ar["mass"], note=ar["pn"])
        self.add("arming_plug", box(xq - bl / 2, xq + bl / 2, -bw / 2, bw / 2, H.R - .8, H.R - .8 + ar["plug"]), "COTS", "cots", mass=6.0,
                 note="XT60 plug with a short wire loop and a red flag; remove before handling")
        for e in (-1, 1):
            self.fix("J38 arming socket", "M2", 8, (xq + e * ar["pitch"] / 2, 0, H.R - .2), (0, 0, -1),
                     ["shell_lower_fwd", "arming_socket"], "nut", grip=H.R - .2 - (zf - ft - .05))
        self.fill = fill

    @property
    def x_spar(self):
        return self.x_le + self.c["wing"]["x_frac_spar"] * self.c["wing"]["chord"]

    @property
    def x_pin(self):
        return self.x_le + self.c["wing"]["x_frac_pin"] * self.c["wing"]["chord"]

    # ---------------------------------------------------- battery, avionics
    def _equipment(self):
        c, f = self.c["cots"], self.c["frame"]
        self._camera_unit()
        x2, x3 = f["x_cross"]
        xm = f["x_fc"]
        yw = 34.0
        tray = (box(xm - 43, xm + 43, -yw, yw, -6, -4)
                .cut(box(xm - 17, xm + 17, -17, 17, -7, -3))
                .cut(box(xm - 40, xm - 31, -26, 26, -7, -3)).cut(box(xm + 31, xm + 40, -26, 26, -7, -3)))
        self.add("fc_tray", tray, "PETG", "print")
        fc = c["fc"]
        self.add("flight_controller", box(xm - fc["dims"][0] / 2, xm + fc["dims"][0] / 2,
                 -22, 22, -7 - fc["dims"][2], -7), "COTS", "cots", mass=fc["mass"], note=fc["pn"])
        k = 0
        for ic, x in ((1, x2), (2, x3)):
            for y in (-25, 25):
                k += 1
                self.add(f"isolator_fc_{k}", cyl((x, y, -4), (0, 0, 1), 8, 8.0, 3.0),
                         "COTS", "cots", mass=1.0, note="M3 FF bobbin 8x8, 40-55 ShA")
                self.fix("J09 FC isolator", "M3", 12, (x, y, 12), (0, 0, -1),
                         [f"crossbeam_{ic}"], "tapped", f"isolator_fc_{k}", grip=8, light=True)
                self.fix("J09 FC isolator", "M3", 6, (x, y, -6), (0, 0, 1),
                         ["fc_tray"], "tapped", f"isolator_fc_{k}", grip=2, light=True)
        # GPS bridge above the FC, screwed up through the tray
        br = box(xm - 27, xm + 27, -33, 33, -28.5, -27).cut(box(xm-15, xm+15, -15, 15, -30, -26))
        for x in (xm - 10, xm + 10):
            for y in (-29, 29):
                br = br.union(box(x - 4, x + 4, y - 4, y + 4, -28.5, -6))
                self.fix("J10 GPS bridge", "M3", 8, (x, y, -4), (0, 0, -1), ["fc_tray"],
                         "insert", "gps_bridge", grip=2, light=True)
        self.add("gps_bridge", br, "PETG", "print", 0.7)
        self.add("gps", cyl((xm, 0, -28.6), (0, 0, -1), c["gps"]["h"], c["gps"]["d"]),
                 "COTS", "cots", mass=c["gps"]["mass"], note=c["gps"]["pn"])

        # battery cradle: a tray with side walls, hung from flanges under the longerons.  It ties the
        # longerons together at the front, and its floor carries the avionics on the underside
        xb, (L, W, T), zb = f["x_battery"], c["battery"]["dims"], f["z_battery"]
        xa, xe, hw = xb - 2.7, xb + L + 2.8, W / 2 + 2.3
        tr = box(xa, xe, -hw, hw, zb + .1, zb + 2.1)
        for p, q in ((14, 31), (62, 80), (82, 101), (132, 146)):                  # lightening windows, clear of the tapes
            tr = tr.cut(box(xb + p, xb + q, -3, 3, zb - 1, zb + 3))
        tr = tr.union(box(xa, xb - .2, -hw, hw, zb - 25, zb + 2)).union(box(xb + L + .3, xe, -hw, hw, zb - 16.9, zb + 2))    # stops
        for y in (-16, 16):
            tr = tr.union(wedge([(xa - 2.6, zb + 2.1), (xa - 2.6, zb - 8), (xa + .1, zb - 20), (xa + .1, zb + 2.1)], y - 1.5, y + 1.5, "z"))
        for sg in (-1, 1):
            w0, w1 = sorted((sg * (W / 2 + .3), sg * hw))
            tr = tr.union(box(xa, xe, w0, w1, 4, zb + 2))
            for x in f["x_cradle_screw"]:
                a, b = max(x - 7, xa), min(x + 7, xe)
                lug = box(a, b, *sorted((sg * (hw - .5), sg * (yl_ := f["y_lon"] + 4))), 4, 6.5)
                for g in (a, b - 1.6):                                            # gussets under each lug
                    lug = lug.union(slab([(sg * (hw - .5), 6), (sg * (yl_ - 8.2), 6), (sg * (hw - .5), zb + 2)], g, g + 1.6))
                tr = tr.union(lug)
                self.fix("J11 cradle-longeron", "M3", 16, (x, sg * f["y_lon"], -4), (0, 0, 1),
                         [f"longeron_{'L' if sg < 0 else 'R'}", "battery_tray"], "nut", grip=10.5, light=True)
        for n_, x in enumerate(f["x_strap"], 1):                                  # straps pass through the floor beside the pack
            for sg in (-1, 1):
                tr = tr.cut(box(x, x + 21, *sorted((sg * (W / 2 - .3), sg * (W / 2 + 2.25))), 3, zb + 3))
            band = box(x + .5, x + 20.5, -W / 2 - 1.8, W / 2 + 1.8, zb - T - 1.8, zb + 3.9).cut(
                box(x, x + 21, -W / 2 - .02, W / 2 + .02, zb - T - .02, zb + 2.12))
            self.add(f"strap_battery_{n_}", band, "COTS", "cots", mass=4.0, note="Hook-and-loop strap 20 x 250 mm")
        self.add("battery_tray", tr, "PETG", "print", 1.0)
        self.add("battery", box(xb, xb + L, -W / 2, W / 2, zb - T, zb), "COTS", "cots",
                 mass=c["battery"]["mass"], note=c["battery"]["pn"])
        zt = zb + 2.11

        def eq(name, x, y=0.0, turn=False):
            """Box under the cradle floor, on 1 mm foam tape."""
            d = c[name]["dims"]
            a, b = (d[1], d[0]) if turn else (d[0], d[1])
            self.add(name, box(x, x + a, y - b / 2, y + b / 2, zt + 1, zt + 1 + d[2]), "COTS", "cots", mass=c[name]["mass"], note=c[name]["pn"])
            self.add(f"tape_{name}", box(x + 1, x + a - 1, y + 1 - b / 2, y + b / 2 - 1, zt, zt + .98), "COTS", "cots",
                     mass=.3, note="VHB foam tape 1 mm, cut to the box")
        eq("radio", xb + 3, turn=True)
        eq("pm", xb + 59, turn=True)
        eq("ubec", xb + 83, turn=True)
        eq("airspeed", xb + 130, y=-13, turn=True)
        eq("rx", xb + 131, y=12, turn=True)
        for tag, y in (("", 17.5), ("_2", -21.5)):
            self.add(f"tape_flight_controller{tag}", box(xm - 20, xm + 20, y, y + 4, -6.99, -6.01), "COTS", "cots",
                     mass=.2, note="VHB foam tape 1 mm, cut to the box")

    # ---------------------------------------------------- nose ring, dome, pitot
    def _nose_and_pitot(self):
        h, n, H, p = self.c["hull"], self.c["nose"], self.hull, self.c["pitot"]
        t, xd, xr, xl = h["t_skin"], n["x_dome"], n["x_ring"], n["x_lip"]
        ro, ri = n["dome_d"] / 2, n["dome_d"] / 2 - n["dome_t"]
        k = math.sqrt(.5)
        dome = (cq.Workplane("XY").moveTo(-xd, ri).lineTo(-xd, ro).threePointArc((-xd + ro * k, ro * k), (-xd + ro, 0))
                .lineTo(-xd + ri, 0).threePointArc((-xd + ri * k, ri * k), (-xd, ri)).close()
                .revolve(360, (0, 0, 0), (1, 0, 0)))
        rho_pmma = 1.19e-3
        self.add("nose_dome", dome, "COTS", "cots",
                 mass=2 * math.pi * (ro - n["dome_t"] / 2) ** 2 * n["dome_t"] * rho_pmma,
                 note=f"Clear acrylic hemisphere, OD {n['dome_d']:g}, {n['dome_t']:g} mm, no flange")
        ss = [xd + (xr - xd) * i / 6 for i in range(1, 7)]
        sl = [xl - (xl - xr) * i / 4 for i in range(5)]
        ring = revolve([(xd - 3, ri - .25), (xd, ri - .1), (xd, ro)] + [(s, H.r(s)) for s in ss]
                       + [(s, H.r(s) - t - .1) for s in sl[::-1]]
                       + [(s, H.r(s) - t - 1.3) for s in sl] + [(xr - 1, H.r(xr) - t - 2.2), (xd + 1, ri - 1.3), (xd - 3, ri - 1.3)])
        az_all = list(n["az_screw"]) + [180.0]
        xs = n["x_screw"]
        th = math.atan2(H.r(xs + .5) - H.r(xs - .5), 1.0)          # skin slope: screws go in square to the skin
        for az in az_all:
            boss = box(xd + 5, xl, -3.5, 3.5, H.r(xs) - 7.7, 50)
            boss = boss.cut(wedge([(xd + 4, 0), (xd + 4, H.r(xs) - 1), (xs - 1.5, H.r(xs) - 7.7), (xs - 1.5, 0)], -9, 9, "z"))
            ring = ring.union(boss.intersect(H.body(xd + 4, xl - .2, -t - .4)).rotate((0, 0, 0), (1, 0, 0), az))
        self.add("nose_ring", ring, "PETG", "print", 1.0, note="dome bonded on with clear silicone")
        for az in az_all:
            u = radial(az)
            d = (math.sin(th),) + tuple(-math.cos(th) * q for q in u[1:])
            self.cut("nose_ring", cyl(polar(xs, H.r(xs), az), d, 1.2, 4.0))
            self.fix("J27 nose ring", "M2", 6, polar(xs, H.r(xs), az), d,
                     ["lid_fwd" if az == 180 else "shell_lower_fwd"], "insert", "nose_ring", grip=1.2)
        # lid edge guide: strip inside the lower shell that stands up behind the lid, nose ring to longerons
        a, b = xl + .3, 105.5
        for sg in (-1, 1):
            y0, y1 = (20, 60) if sg > 0 else (-60, -20)
            low = H.body(a, b, -t + .02).cut(H.body(a - 1, b + 1, -t - 1.2)).intersect(box(a, b, y0, y1, -4, 5))
            up = H.body(a, b, -t - .2).cut(H.body(a - 1, b + 1, -t - 1.2)).intersect(box(a, b, y0, y1, -9, -3.9))
            up = up.intersect(wedge([(a, -3.8), (a, -4), (a + 5.2, -9.1), (b, -9.1), (b, -3.8)], y0, y1, "z"))
            self.grow("shell_lower_fwd", low.union(up))
        # four lugs carry the camera unit; they run down to the aft end, which is the print bed
        for az in (36, 126, 234, 324):
            lug = box(48, xl, -4, 4, 31, 50).intersect(H.body(46, xl, -t - .4))
            self.grow("nose_ring", rot(lug, az))
        # pitot tube on a belly mast; mast and inner block are plain prisms along x
        m0, m1 = p["x_mast"]
        zf = H.R + 3.0
        mast = (box(m0, m1, -13, 13, 40, zf).cut(H.body(m0 - 1, m1 + 1, .02))
                .union(box(m0, m1, -2.2, 2.2, 53, p["z"])).cut(H.body(m0 - 1, m1 + 1, .02))
                .union(cyl((m0, 0, p["z"]), (1, 0, 0), m1 - m0, p["d"] + 4.4))
                .cut(cyl((m0 - 1, 0, p["z"]), (1, 0, 0), m1 - m0 + 2, p["d"] + .1)))
        self.add("pitot_mast", mast, "PETG", "print", 1.0)
        self.add("pitot_block", box(m0, m1, -13, 13, 44.5, 60).intersect(H.body(m0 - 1, m1 + 1, -t - .05)), "PETG", "print")
        self.add("pitot_tube", cyl((p["x_tip"], 0, p["z"]), (1, 0, 0), p["L"], p["d"], 1.0), "COTS", "cots", mass=5.0,
                 note="Pitot-static tube from the airspeed kit")
        for y in (-8.5, 8.5):
            mouth = math.sqrt((H.R - t - .05) ** 2 - y * y)
            self.cut("pitot_block", cyl(((m0 + m1) / 2, y, mouth + 1), (0, 0, -1), 1.32, 5.5))
            self.fix("J28 pitot mast", "M3", 10, ((m0 + m1) / 2, y, zf), (0, 0, -1), ["pitot_mast", "shell_lower_fwd"],
                     "insert", "pitot_block", grip=zf - mouth + .3, light=True)
        self.cut("shell_lower_fwd", cyl((m1 + 8, 0, 45), (0, 0, 1), 15, 9.0))      # hoses, rubber grommet

    # ------------------------------------------------ servo-tilted camera
    def _camera_unit(self):
        """Drawn looking forward.  Lever, rod and servo arm form a parallelogram, so camera angle = servo angle."""
        q, sv = self.c["camera"], self.c["cots"]["servo"]
        xp, r = q["x_pivot"], q["arm"]
        bw, bt = q["board"]
        up, dn = q["above_lens"], q["below_lens"]
        hy, hz = q["holes"][0] / 2, q["holes"][1]
        first = set(self.parts)
        xw = xp + bt + 4.0                          # front face of the cradle plate
        # camera board, front face on the pivot axis
        cam = box(xp, xp + bt, -bw / 2, bw / 2, -up, dn).union(cyl((xp - q["lens"][1], 0, 0), (1, 0, 0), q["lens"][1], q["lens"][0]))
        cam = cam.union(box(xp + bt, xp + bt + 2.7, -9, 9, 4.5, dn))              # cable socket
        self.add("camera_module", cam, "COTS", "cots", mass=q["mass"], note=q["pn"])
        # cradle: plate, four standoffs, two cheeks with the pivots
        cr = box(xw, xw + 2, -17, 14.8, -up, 3.2)
        for y in (-hy, hy):
            for z in (0, -hz):
                cr = cr.union(cyl((xp + bt, y, z), (1, 0, 0), 4.5, 5.2))
                self.fix("J30 camera board", "M2", 5, (xp, y, z), (1, 0, 0), ["camera_module"], "insert", "camera_cradle", grip=bt)
        cr = cr.union(box(xp - 4.4, xw + 1, 12.8, 14.8, -5, 4.4)).union(box(xp - 4.4, xw + 1, -17, -12.8, -5, 4.4))
        cr = cr.cut(box(xp - 2.6, xp + 2.6, 12, 15, -2.6, 2.6))
        self.add("camera_cradle", cr, "PETG", "print", 1.0)
        # lever, bonded into the square hole of the cheek; points up and aft when the camera looks forward
        k = math.sqrt(.5)
        tip = (xp + r * k, -r * k)
        bar = wedge([(xp + 1.6 * k, 1.6 * k), (tip[0] + 1.4 * k, tip[1] + 1.4 * k), (tip[0] - 1.4 * k, tip[1] - 1.4 * k),
                     (xp - 1.6 * k, -1.6 * k)], 17, 19, "z")
        lv = (box(xp - 2.5, xp + 2.5, 12.8, 15, -2.5, 2.5).union(cyl((xp, 14.8, 0), (0, 1, 0), 4.2, 8.8)).union(bar)
              .union(cyl((tip[0], 17, tip[1]), (0, 1, 0), 2, 4.0)).cut(cyl((tip[0], 16, tip[1]), (0, 1, 0), 4, 1.6)))
        self.add("tilt_lever", lv, "PETG", "print", 1.0, note="square end bonded into the cradle with epoxy")
        self.add("tilt_spacer", cyl((xp, 19.1, 0), (0, 1, 0), 2.0, 4.0, 2.2), "AL6061", "fastener", note="M2 round spacer, OD 4, 2 mm, Al")
        self.fix("J31 tilt pivot", "M2", 8, (xp, 23.7, 0), (0, -1, 0), ["camera_frame"], "insert", "tilt_lever", grip=4.7)
        self.fix("J31 tilt pivot", "M2", 6, (xp, -19.7, 0), (0, 1, 0), ["camera_frame"], "insert", "camera_cradle", grip=2.7)
        # servo across the hull, shaft to the right, same arm radius
        x0, xs = q["x_servo"]
        L, W, h = sv["dims"]
        y1 = 13.0
        z0, z1 = -5.5, L - 5.5
        body = box(x0, x0 + W, y1 - h, y1, z0, z1).union(cyl((xs, y1, 0), (0, 1, 0), 6, sv["d_shaft"]))
        self.add("servo_camera", body, "COTS", "cots", mass=sv["mass"], note=sv["pn"])
        st = (xs + r * k, -r * k)
        bar = wedge([(xs + 1.6 * k, 1.6 * k), (st[0] + 1.4 * k, st[1] + 1.4 * k), (st[0] - 1.4 * k, st[1] - 1.4 * k), (xs - 1.6 * k, -1.6 * k)], 17, 19, "z")
        arm = (cyl((xs, 13.6, 0), (0, 1, 0), 5.4, 7.4).union(bar).union(cyl((st[0], 17, st[1]), (0, 1, 0), 2, 4.0))
               .cut(cyl((xs, 13, 0), (0, 1, 0), 6, sv["d_shaft"])).cut(cyl((st[0], 16, st[1]), (0, 1, 0), 4, 1.6)))
        self.add("servo_arm_camera", arm, "COTS", "cots", mass=.4, note="arm supplied with servo, hole at 8 mm")
        ends = ((tip[0], 16.2, tip[1]), (st[0], 16.2, st[1]))
        self.add("camera_pushrod", bent_rod(*ends, (0, 1, 0), 4.4), "STEEL", "cots", note="1.5 mm steel wire, 90 deg ends")
        for i, (e, sx) in enumerate(zip(ends, (1, -1)), 1):
            self.add(f"camera_keeper_{i}", keeper(e, (sx, 0, 0), (0, 1, 0), 2.8), "COTS", "cots", mass=.2,
                     note="Snap keeper for 1.5 mm wire")
        # frame: ring plate on the lugs, two pivot arms, servo seat, bosses for the computer
        a, b = self.c["nose"]["x_lip"], self.c["nose"]["x_lip"] + 2.5
        fr = cyl((a, 0, 0), (1, 0, 0), 2.5, 77, 63).union(box(a, b, -25.2, 29.2, -9.5, 9.5).union(box(a, b, -9, 11, -13.5, 25.5)).intersect(cyl((a, 0, 0), (1, 0, 0), 3, 77)))
        fr = fr.union(box(a, b, -34, 34, 4, 12).intersect(cyl((a, 0, 0), (1, 0, 0), 3, 77)))
        fr = fr.union(box(a, b, -4, 4, -34, 34))
        for ya, yb in ((21.2, 23.7), (-19.7, -17.2)):
            fr = fr.union(wedge([(xp - 4.2, -3), (xp - 4.2, 3), (xp - 1.5, 4.5), (a + 1, 9), (a + 1, -9), (xp - 1.5, -4.5)], ya, yb, "z"))
        for ya, yb in ((23.6, 29.2), (-25.2, -19.6)):                             # ribs keep the arms above the rotor frequency
            o, i_ = (yb, ya) if ya > 0 else (ya, yb)
            fr = fr.union(wedge([(xp + 4.5, i_), (xp + 9.5, o), (a + 1, o), (a + 1, i_)], -1.5, 1.5))
        fr = fr.union(box(x0 + W + .05, a + 1, -9, 11, z0, z1))                   # seat behind the case
        fr = fr.union(box(x0 + .4, a + 1, -4, 4, z1 + .15, 25.5)).union(box(x0 + .4, a + 1, -4, 4, -13.5, z0 - .15))
        fr = fr.union(box(x0 + 4, a + 1, y1 - h - 2, y1 - h - .15, 1, 13)).union(box(x0 + 4, a + 1, y1 + .15, y1 + 1.8, 7, 14))
        fr = fr.cut(box(x0 + W - 1, b + 1, -6, 8, z0 + 3, z1 - 3))              # lighten the seat
        pc = q["computer"]
        for y in (-pc["holes"][0] / 2, pc["holes"][0] / 2):
            for z in (-pc["holes"][1] / 2, pc["holes"][1] / 2):
                fr = fr.union(cyl((56.4, y, z), (1, 0, 0), a - 56.4 + 1, 6.4))
        self.add("camera_frame", fr, "PETG", "print", 1.0)
        self.add("camera_strap", box(x0 - 2, x0, -4, 4, -13.5, 25.5), "PETG", "print", 1.0)
        for z in (z1 + 4, z0 - 4):
            self.fix("J32 camera servo strap", "M2", 8, (x0 - 2, 0, z), (1, 0, 0), ["camera_strap"], "insert", "camera_frame", grip=2.4)
        for az in (36, 126, 234, 324):
            self.fix("J29 camera unit", "M2", 6, polar(b, 34.5, az), (-1, 0, 0), ["camera_frame"], "insert", "nose_ring", grip=2.5)
        # computer on 3 mm spacers behind the frame
        w_, h_, t_ = pc["dims"]
        self.add("camera_computer", box(b + 3, b + 3 + t_, -w_ / 2, w_ / 2, -h_ / 2, h_ / 2)
                 .union(box(b + 3 + t_, b + 3 + t_ + pc["h"], -25, 25, -9, 9)), "COTS", "cots", mass=pc["mass"], note=pc["pn"])
        i = 0
        for y in (-pc["holes"][0] / 2, pc["holes"][0] / 2):
            for z in (-pc["holes"][1] / 2, pc["holes"][1] / 2):
                i += 1
                self.add(f"computer_spacer_{i}", cyl((b, y, z), (1, 0, 0), 3, 4.0, 2.2), "AL6061", "fastener", note="M2 round spacer, OD 4, 3 mm, Al")
                self.fix("J33 camera computer", "M2", 10, (b + 3 + t_, y, z), (-1, 0, 0), ["camera_computer"], "insert", "camera_frame", grip=3 + t_)
        self.camera_parts = [n for n in self.parts if n not in first]

    # -------------------------------------------------------------- wing
    def _section(self, inset: float = 0.0, x0=0.0, x1=1.0, n=70):
        """Closed (station, z) section polygon; inset shrinks it (skin wall)."""
        w = self.c["wing"]
        xu, yu, xl, yl = coordinates(w["naca"], n)
        ch = w["chord"]
        zoff = w["z_spar"] + self._camber(w["x_frac_spar"]) * ch
        self.z_pin = self._z_line(w["x_frac_pin"])
        up = [(x, y) for x, y in zip(xu, yu) if x0 <= x <= x1]
        lo = [(x, y) for x, y in zip(xl, yl) if x0 <= x <= x1]
        up.sort()
        lo.sort()
        pu = [(self.x_le + x * ch, zoff - y * ch + inset) for x, y in up]
        pl = [(self.x_le + x * ch, zoff - y * ch - inset) for x, y in lo]
        pts = [self._set(*q) for q in pu + pl[::-1]]
        out = Outline()
        for i, q in enumerate(pts):
            if not out or i == len(pu) or math.dist(q, out[-1]) > 0.05:
                out.append(q)
            if i == len(pu) - 1:
                out.n_upper = len(out)
        if math.dist(out[0], out[-1]) < 0.05:
            out.pop()
        return out

    def _set(self, x, z):
        """Turn a section point nose up about the spar by the wing incidence."""
        t = math.radians(self.c["wing"]["incidence"])
        dx, dz = x - self.x_spar, z - self.c["wing"]["z_spar"]
        return self.x_spar + dx * math.cos(t) - dz * math.sin(t), self.c["wing"]["z_spar"] + dx * math.sin(t) + dz * math.cos(t)

    def _z_line(self, f):
        """z of the camber line at chord fraction f."""
        w = self.c["wing"]
        return self._set(self.x_le + f * w["chord"], w["z_spar"] + (self._camber(w["x_frac_spar"]) - self._camber(f)) * w["chord"])[1]

    def _z_hinge(self):
        """Hinge axis on the camber line."""
        w = self.c["wing"]
        return self._z_line(1 - w["aileron_chord"] / w["chord"])

    def _z_lower(self, f):
        """z of the lower skin at chord fraction f."""
        w = self.c["wing"]
        _, _, xl, yl = coordinates(w["naca"], 200)
        x, y = min(zip(xl, yl), key=lambda p: abs(p[0] - f))
        return self._set(self.x_le + x * w["chord"], w["z_spar"] + (self._camber(w["x_frac_spar"]) - y) * w["chord"])[1]

    def _camber(self, f):
        return camber(self.c["wing"]["naca"], f)[0]

    def _prism(self, pts, y0, y1):
        """pts run along the upper then back along the lower surface."""
        q = [(-s, z) for s, z in pts]
        k = pts.n_upper - 1                                     # last point of the upper surface
        def thin(c):
            return [c[0]] + c[1:-1][::3] + [c[-1]]
        up, lo = thin(q[:k + 1]), thin(q[k + 1:])
        w = cq.Workplane("XZ", origin=(0, y1, 0)).moveTo(*up[0]).spline(up[1:], includeCurrent=True)
        w = w.lineTo(*lo[0]).spline(lo[1:], includeCurrent=True)
        return w.close().extrude(y1 - y0)      # XZ normal is -y

    def _geodetic_ribs(self, y0, y1):
        """Two families of full-depth ribs at +/-45 deg in plan. They cross on the panel joint."""
        w = self.c["wing"]
        P, h, mid = w["rib_pitch"], w["t_rib"] * .7071, w["chord"] / 2
        reach = mid + 10
        a, b = self.x_le + mid - reach, self.x_le + mid + reach
        out = []
        for sg in (1, -1):
            k0 = math.ceil((y0 - reach - w["y_joint"]) / P)
            for k in range(k0, int((y1 + reach - w["y_joint"]) / P) + 1):
                ya, yb = (w["y_joint"] + k * P + sg * q for q in (-reach, reach))
                out.append(cq.Workplane("XY", origin=(0, 0, -30)).polyline(
                    [(-a, ya - h), (-b, yb - h), (-b, yb + h), (-a, ya + h)]).close().extrude(80))
        return out

    def _wing(self):
        w, H = self.c["wing"], self.hull
        xs, xp, ch = self.x_spar, self.x_pin, w["chord"]
        self._section()
        zs, zp = w["z_spar"], self.z_pin
        yt, yj = w["span"] / 2, w["y_joint"]
        xh = self.x_le + ch - w["aileron_chord"]
        ya = yt - w["aileron_span"]
        hullc = H.body(100, H.h["L"] - 80, 0.15)
        outer = self._section()
        sw, sh = w["wire_slot"]
        cw = self.x_tab - 11.8                          # between the spar saddle and the retention tab
        wire = (cw - sw / 2, cw + sw / 2, zs - .75 - sh / 2, zs - .75 + sh / 2)
        self.print_support = {}
        for sg, nm in ((1, "R"), (-1, "L")):
            if sg < 0:
                for k in ("wing_{}_inner", "wing_{}_outer", "wing_tip_{}"):
                    self.add(k.format("L"), self.parts[k.format("R")].solid.mirror("XZ"), "LW-ASA", "print")
                self.print_support["wing_L_outer"] = self.print_support["wing_R_outer"].mirror("XZ")
            for seg, y0, y1 in (("inner", 40.0, yj), ("outer", yj, yt - w["t_face"])) if sg > 0 else ():
                # both panels are printed standing on the joint face, so 45 deg ribs carry themselves
                p = self._prism(outer, y0, y1)
                lo_, hi_ = (y0, y1 - w["t_face"]) if seg == "inner" else (y0 + w["t_face"], y1)
                cell = self._prism(self._section(w["t_skin"], 0.012, 0.93), lo_, hi_)
                p = p.cut(cell)
                add, cut = [], []                       # joined in one step, then cut in one step
                # inner parts end half-way into the skin: coincident faces are slow and fragile to join
                room = partial(self._prism, self._section(w["t_skin"] / 2, 0.009, 0.935))
                yr = w["root_plate"][0] + w["root_plate"][1] + .1 if seg == "inner" else y0      # inner parts start behind the root plate
                # spar sleeve on a full-depth web, rear-pin sleeves
                ye_ = min(y1, w["y_spar_end"] + 6)
                web = room(yr, y1 if seg == "inner" else y1 - 2.2).intersect(
                    box(xs - .5, xs + .5, y0, y1, -40, 60))
                add += [web, cyl((xs, yr, zs), (0, 1, 0), ye_ - yr, 8 + 2 * w["spar_fit"][0] + 2.4)]
                for ya_, yb_ in (((yr, 92.0), (yj - 22, yj)) if seg == "inner" else ((yj, yj + 22),)):
                    add.append(cyl((xp, ya_, zp), (0, 1, 0), yb_ - ya_, 6.8))
                    gable = 30.0 if yb_ == 92.0 else 0.0       # starts in mid-air: grows in from both skins
                    add.append(room(ya_, yb_ + gable).intersect(slab(
                        [(ya_, zp - 40), (yb_ + (45 if gable else 0), zp - 40), (yb_ + (5 if gable else 0), zp),
                         (yb_ + (45 if gable else 0), zp + 40), (ya_, zp + 40)], xp - .5, xp + .5)))
                    if gable:
                        add.append(cq.Workplane(obj=cq.Solid.makeCone(
                            3.4, .4, 4.2, cq.Vector(-xp, yb_, zp), cq.Vector(0, 1, 0))))
                cut.append(hullc)
                # spar bore: loose along the way, snug at the root and at the far end
                cut.append(cyl((xs, y0 - 1, zs), (0, 1, 0), w["y_spar_end"] + .5 - y0 + 1, 8 + 2 * w["spar_fit"][1]))
                rb = 4 + w["spar_fit"][1]
                cut.append(cq.Workplane(obj=cq.Solid.makeCone(rb, .2, rb - .2, cq.Vector(-xs, w["y_spar_end"] + .5, zs),
                                                             cq.Vector(0, 1, 0))))      # pointed end prints without support
                ylo = yr + w["spar_land"] if seg == "inner" else y0 - 1
                yhi = y1 + 1 if seg == "inner" else w["y_spar_end"] - w["spar_land"]
                cut.append(cyl((xs, ylo, zs), (0, 1, 0), yhi - ylo, 8 + 2 * w["spar_fit"][0]))
                pin_end = 90.0
                if seg == "inner":
                    cut.append(cyl((xp, y0 - 1, zp), (0, 1, 0), pin_end + .5 - y0 + 1, 4 + 2 * FIT))
                    cut.append(cyl((xp, yj - 20.5, zp), (0, 1, 0), 21, 4 + 2 * FIT))
                    # PETG root plate: closes the wing, carries spar and pin, and the retention tab under the longeron
                    plate = self._prism(self._section(w["t_skin"] + .12, .024, .92), yr - .1 - w["root_plate"][1], yr - .1)
                    hole = self._prism(self._section(4.0, .07, .84), yr - 5, yr + 5)
                    for c_, half_ in ((xs, 10), (self.x_tab - 5, 15), (xp, 7), (self.x_le + .76 * ch, 2)):
                        hole = hole.cut(box(c_ - half_, c_ + half_, 40, 70, -40, 60))
                    plate = plate.cut(hole).union(box(self.x_tab - 6, self.x_tab + 6, 39.8, 52.9, 4.15, 13)).union(     # tab; its end stays inside the skins
                        box(self.x_tab - 6, self.x_tab + 6, 52, yr - .1, 4.15, 13).intersect(
                            self._prism(self._section(w["t_skin"] + .12, .024, .92), 51, yr)))
                    plate = plate.cut(cyl((xs, 40, zs), (0, 1, 0), 30, 8 + 2 * FIT)).cut(
                        cyl((xp, 40, zp), (0, 1, 0), 30, 4 + 2 * FIT)).cut(box(*wire[:2], 40, 70, *wire[2:]))
                    for side_, q in (("R", plate), ("L", plate.mirror("XZ"))):
                        self.add(f"wing_root_{side_}", q, "PETG", "print", 1.0)
                    cut.append(box(*wire[:2], y0 - 1, y1 + 1, *wire[2:]))
                else:
                    cut.append(cyl((xp, yj - 1, zp), (0, 1, 0), 21.5, 4 + 2 * FIT))
                    D = self._aileron_frame(xh, ya)
                    # wall beside the aileron; the hinge beam closes the rest
                    add.append(room(ya - 8, ya - .4).intersect(slab(
                        [(ya - .4, D.zh - 9), (ya - .4, D.zh + 9), (ya - 10.6, D.zh + 9), (ya - 1.6, D.zh), (ya - 10.6, D.zh - 9)],
                        xh - 10, xh + 25)))
                    cut.append(box(xh - LIP, self.x_le + ch + 1, ya - .4, yt + 1, -40, 60))
                    x0, x1, yb0, yb1 = D.block
                    yw = D.y - 19.0                     # grows in from both skins
                    add.append(room(yb0 - 12, yb1).intersect(slab(
                        [(yb1, -20), (yb1, 40), (yw - .9 * 31, 40), (yw, 9), (yw - .9 * 29, -20)], x0, x1)))
                    pocket = self._servo_pocket(D)
                    cut += [pocket, box(x0 + 2, wire[1], D.y - 20.0, D.y - 17.5, wire[2], wire[3]),    # lead runs along the case end
                            box(*wire[:2], y0 - 1, D.y - 17.5, *wire[2:]), D.rod(D.u1 - 2, -7, 4.0)]
                    # the pocket is open below: its print support comes out by hand
                    self.print_support[f"wing_{nm}_outer"] = pocket.intersect(self._prism(outer, yb0, yb1)).cut(
                        slab([(D.y - 18, wire[2] - .1), (D.y - 18, wire[3] + .1), (D.y - 14.8, (wire[2] + wire[3]) / 2)],
                             x0, wire[1] + .1))         # support arches over the lead groove
                    # glued tip cap with a locating rim
                    cap = self._prism(outer, y1, yt).union(
                        self._prism(self._section(w["t_skin"] + .15, .03, .82), y1 - 2, y1).cut(
                            self._prism(self._section(w["t_skin"] + 1.0, .035, .815), y1 - 2, y1)))
                    cap = cap.cut(box(xh - LIP, self.x_le + ch + 1, ya - .4, yt + 1, -40, 60))
                    self.add(f"wing_tip_{nm}", cap, "LW-ASA", "print")
                # geodetic ribs, short of the tip cap rim
                half = w["t_face"] / 2
                span = room(yr, hi_ + half) if seg == "inner" else room(lo_ - half, y1 - 2.3)
                beam = box(xh - 9.4, xh + 40, ya - .2, yt, -40, 60)          # room for the hinge beam
                add += [k.intersect(span).cut(beam) for k in self._geodetic_ribs(y0, y1)]
                q = p.val().fuse(*(x for k in add for x in k.vals())).cut(*(x for k in cut for x in k.vals()))
                q = cq.Workplane(obj=q)
                self.add(f"wing_{nm}_{seg}", q, "LW-ASA", "print")
            self._aileron_drive(nm, sg, self._aileron_frame(xh, ya), xh, ya, yt)
            y0, y1 = sorted((sg * (yj - 20), sg * (yj + 20)))
            self.add(f"wing_joint_rod_{nm}", cyl((xp, y0, zp), (0, 1, 0), 40, 4), "STEEL", "cut")
            side = nm
            self.fix("J12 wing retention", "M3", 16, (self.x_tab, sg * self.c["frame"]["y_lon"], -4),
                     (0, 0, 1), [f"longeron_{side}"], "insert", f"wing_root_{nm}", grip=8.15)
        ye = w["y_spar_end"]
        self.add("spar", cyl((xs, -ye, zs), (0, 1, 0), 2 * ye, 8, 6), "CFRP", "cut")
        self.add("wing_pin", cyl((xp, -90, zp), (0, 1, 0), 180, 4), "STEEL", "cut")

        # saddles hang under the longerons and carry spar and pin
        yl = self.c["frame"]["y_lon"]
        self.cut("shell_lower_aft", cyl((xs, -60, zs), (0, 1, 0), 120, 9.0))
        self.cut("shell_lower_aft", cyl((xp, -60, zp), (0, 1, 0), 120, 5.0))
        for sg, nm in ((1, "R"), (-1, "L")):
            self.cut("shell_lower_aft", box(self.x_tab - 6.5, self.x_tab + 6.5, sg * 39, sg * 60, 4.05, 13.5))
            self.cut("shell_lower_aft", box(wire[0], self.x_tab - 6, sg * 39, sg * 60, wire[2], wire[3]))   # servo lead
            for tag, x, z, d, hw, zb in (("spar", xs, zs, 8, 17.0, 16.0), ("pin", xp, zp, 4, 12.5, 14.5)):
                blk = (box(x - hw, x + hw, sg * (yl - 5), sg * 60, 4, zb)
                       .intersect(H.body(200, self.c["hull"]["x_tail"] - 1, -self.c["hull"]["t_skin"] - .3))
                       .cut(cyl((x, -60, z), (0, 1, 0), 120, d + 2 * FIT)))
                self.add(f"saddle_{tag}_{nm}", blk, "PETG", "print", 1.0)
                off = hw - 5.0
                for dx in (-off, off):
                    self.fix("J13 spar saddle" if tag == "spar" else "J14 pin saddle", "M3",
                             25, (x + dx, sg * yl, -4), (0, 0, 1),
                             [f"longeron_{nm}", f"saddle_{tag}_{nm}"], "nut", grip=4 + zb)

    # ----------------------------------------------------------- aileron drive
    def _aileron_frame(self, xh, ya):
        """Local frame of the drive shaft: u aft along the shaft from the hinge axis, n square to it (down)."""
        g, dims, zh = self.c["wing"]["drive"], self.c["cots"]["servo"]["dims"], self._z_hinge()
        t = math.radians(g["tilt"])
        o = cq.Vector(-xh, 0, zh)

        def at(u, y, n):
            return (xh + u * math.cos(t) - n * math.sin(t), y, zh + u * math.sin(t) + n * math.cos(t))

        def tilt(wp):
            return cq.Workplane(obj=wp.val().rotate(o, o + cq.Vector(0, 1, 0), g["tilt"]))

        y, u1 = ya + g["y_in"], g["u_servo"]
        return SimpleNamespace(
            tilt=tilt, y=y, u0=u1 - dims[2], u1=u1, at=at, zh=zh, xh=xh, axis=(math.cos(t), 0, math.sin(t)), down=(-math.sin(t), 0, math.cos(t)),
            box=lambda a, b, c, d, e, f: tilt(box(xh + a, xh + b, c, d, zh + e, zh + f)),
            rod=lambda a, b, dia: tilt(cyl((xh + a, y, zh), (1, 0, 0), b - a, dia)),
            servo_y=(y + 5.5 - dims[0], y + 5.5), block=(at(u1 - dims[2], 0, 0)[0] - 2.4, at(u1 + 13.2, 0, 0)[0] + 1.6, y - 24.3, y + 15.1))

    def _under(self, inset, x0, x1, y0, y1):
        """Everything below the wing section shrunk by `inset`, inside a plan rectangle."""
        return box(x0, x1, y0, y1, 9, 60).cut(self._prism(self._section(inset), y0 - 1, y1 + 1))

    def _servo_pocket(self, D):
        """Opening in the lower skin: servo seat, well for the coupler to swing in, and the cover rebate."""
        (a, b), t = D.servo_y, self.c["cots"]["servo"]["dims"][1] / 2
        x0, x1, y0, y1 = D.block
        well = D.rod(D.u1 - .1, D.u1 + 13.2, 17.6).intersect(self._prism(self._section(.7), D.y - 12, D.y + 12))
        p = D.box(D.u0 - .2, D.u1 + .1, a - .2, b + .2, -t - .1, 45)
        for q in (well, D.box(D.u1 - .1, D.u1 + 13.2, D.y - 8.9, D.y + 8.9, 0, 45),
                  D.box(D.u0 - .2, D.u0 + 7, a - 2.4, b + 2.4, -t - .1, 45),                 # lead leaves either end
                  self._under(1.3, x0 + .8, x1 - .8, y0 + .8, y1 - .8)):
            p = p.union(q)
        for x in (x0 + .8, x1 - 7.7):
            for y in (y0 + .8, y1 - 6.9):
                p = p.union(self._under(2.7, x, x + 6.9, y, y + 6.1))
        return p

    def _aileron_drive(self, nm, sg, D, xh, ya, yt):
        """Servo, arm, coupler, bent shaft, hinge beam, hinge pin and aileron of one side."""
        w, g, sv = self.c["wing"], self.c["wing"]["drive"], self.c["cots"]["servo"]
        zh, d, t = D.zh, g["d"], sv["dims"][1] / 2
        put = lambda wp: wp if sg > 0 else wp.mirror("XZ")  # noqa: E731
        side = lambda p: (p[0], sg * p[1], p[2])  # noqa: E731
        outer = self._section()
        u1, y = D.u1, D.y

        # servo with its own arm: hub on the output shaft, centre screw, two-sided plate
        self.add(f"servo_aileron_{nm}", put(D.box(D.u0, u1, *D.servo_y, -t, t)), "COTS", "cots", mass=sv["mass"], note=sv["pn"])
        arm = D.rod(u1 + .2, u1 + 3.9, 7.0).union(D.box(u1 + 2.1, u1 + 3.9, y - 7.7, y + 7.7, -2.2, 2.2))
        self.add(f"servo_arm_aileron_{nm}", put(arm), "COTS", "cots", mass=0.5, note="two-sided arm supplied with servo, trimmed to 15.4 mm")
        self.add(f"servo_arm_screw_{nm}", put(D.rod(u1 + 3.9, u1 + 5.3, 4.0)), "STEEL", "cots", mass=0.2, note="arm centre screw supplied with servo (head shown)")

        # coupler: the arm sits in a slot, two screws hold it, a set screw holds the shaft
        c8 = 1.4                                        # bevelled corners: clear of the wing and the cover as it swings
        cp = D.tilt(slab([(y + a * p, zh + e * q) for a, e, h in ((1, 1, 0), (-1, 1, 1), (-1, -1, 0), (1, -1, 1))
                          for p, q in (((7.9, 3.3 - c8), (7.9 - c8, 3.3)) if not h else ((7.9 - c8, 3.3), (7.9, 3.3 - c8)))],
                         xh + u1 + 2.1, xh + u1 + 9.9)).union(D.box(u1 + 2.1, u1 + 12.1, y - 3.4, y + 3.4, -3.3, 5.7))
        for q in (D.box(u1 + 2, u1 + 4.0, y - 8, y + 8, -2.3, 2.3), D.rod(u1 + 2, u1 + 4.0, 7.3), D.rod(u1 + 2, u1 + 5.8, 4.6),
                  D.rod(u1 + 5, u1 + 13, d + .1)):
            cp = cp.cut(q)
        self.add(f"aileron_coupler_{nm}", put(cp), "PETG", "print", 1.0)
        for e in (-1, 1):
            self.fix("J35 aileron coupler", "M2", 8, side(D.at(u1 + 9.9, y + 5.7 * e, 0)), tuple(-q for q in D.axis),
                     [f"aileron_coupler_{nm}"], "tapped", f"servo_arm_aileron_{nm}", grip=6.0)
        us = u1 + 9.2
        ins = lambda a, b, dia, bore=0.0: put(cyl(D.at(us, y, a), D.down, b - a, dia, bore))  # noqa: E731
        self.cut(f"aileron_coupler_{nm}", ins(0, 7, 3.2))
        self.add(f"J36_{nm}_insert", ins(1.7, 5.7, 3.2, 2.0), "STEEL", "fastener", note="M2 heat-set insert, brass, 4 mm")
        self.add(f"J36_{nm}_setscrew", ins(d / 2 - g["flat"][0], d / 2 - g["flat"][0] + 4, 2.0), "STEEL", "fastener", note="M2x4 set screw DIN 913 A2")

        # shaft: straight from the coupler to the hinge axis, then bent sideways
        b = math.radians(g["bend"])
        end = tuple(q * math.cos(b) for q in D.axis)
        r = g["r_bend"]
        tl = r * math.tan(b / 2)                        # both straight parts would meet on the hinge axis
        out = lambda q: _v((D.at(0, 0, 0)[0] + q * end[0], y + q * math.sin(b), D.at(0, 0, 0)[2] + q * end[2]))  # noqa: E731
        m0, m1 = _v(D.at(-tl, y, 0)), out(tl)
        # middle of the arc: from the corner toward the centre of the bend
        ctr = _v(D.at(-tl, y + r, 0))
        way = _v(D.at(0, y, 0)) - ctr
        path = cq.Wire.assembleEdges([cq.Edge.makeLine(_v(D.at(u1 + 6, y, 0)), m0),
                                      cq.Edge.makeThreePointArc(m0, ctr + way * (r / way.Length), m1),
                                      cq.Edge.makeLine(m1, out(g["L_bent"]))])
        start = cq.Plane(origin=_v(D.at(u1 + 6, y, 0)), xDir=cq.Vector(0, 1, 0), normal=_v(D.axis))
        fd, fl = g["flat"]
        shaft = cq.Workplane(start).circle(d / 2).sweep(cq.Workplane(obj=path)).cut(
            D.box(u1 + 5, u1 + 6 + fl, y - 2, y + 2, d / 2 - fd, 3))
        self.add(f"aileron_shaft_{nm}", put(shaft), "STEEL", "cut", note="2 mm spring steel, one 30 deg bend of inside radius 2, flat for the set screw")

        # hinge beam: tongue glued between the skins, flush lips round the nose of the aileron, three lugs
        ye = yt - w["t_face"] - .1
        flush = self._prism(outer, ya - .3, yt).intersect(box(xh - LIP + .15, xh - 1.2, ya - 1, yt, -40, 60))
        beam = self._prism(self._section(w["t_skin"] + .1, .8, .93), ya + .2, ye).intersect(
            box(xh - 9, xh - 2, ya, yt, -40, 60)).union(flush).cut(cyl((xh, ya - 1, zh), (0, 1, 0), 80, 2 * NOSE + .8))
        gap = self._prism(self._section(-3), ya - .5, yt + 1)
        # three lugs on the pin, and a hood of the same shape round the bend of the shaft
        # the hood reaches the inboard end, so the space for it in the aileron stands open on the print bed
        for q, wide in ((ya + .2, y + 4.8 - ya), *((ya + q, 4.0) for q in w["hinge_lugs"])):
            beam = beam.union(cyl((xh, q, zh), (0, 1, 0), wide, 2 * NOSE).union(
                box(xh - 4, xh, q, q + wide, zh - NOSE, zh + NOSE)))
            # bevelled corner of the nose above each lug: prints standing, and stays hidden under the lip
            e = q + wide
            ramp = cq.Workplane("XY", origin=(0, 0, zh - 9)).polyline(
                [(-(xh - 1.2), e + .2), (-(xh - 3), e + .2), (-(xh - 3), e + 2.0)]).close().extrude(18)
            roof = cq.Workplane(obj=cq.Solid.makeCone(NOSE + .4, .9, (NOSE - .5) / 1.1, cq.Vector(-xh, e + .2, zh), cq.Vector(0, 1, 0)))
            q0 = q - (.25 if wide < 5 else 1.0)
            gap = gap.cut(cyl((xh, q0, zh), (0, 1, 0), e + .25 - q0, 2 * NOSE + .8).union(
                box(xh - 9, xh, q0, e + .25, zh - 9, zh + 9))).cut(ramp).cut(roof)
        beam = beam.cut(cyl((xh, y + 6, zh), (0, 1, 0), 80, d + .1)).cut(D.rod(-12, 0, d + .1))
        # inside of the hood: the bent end swings 20 deg up and down
        beam = beam.cut(D.tilt(slab_y([(xh - 1, zh - 1.15), (xh, zh - 1.25), (xh + 4, zh - 1.25 - 4 * .38),
                                       (xh + 4, zh + 1.25 + 4 * .38), (xh, zh + 1.25), (xh - 1, zh + 1.15)], y - 1.25, y + 3.6)))
        self.add(f"aileron_hinge_{nm}", put(beam), "PETG", "print", 1.0)

        # aileron: full-length round nose on the hinge axis; the skin starts 8 deg behind it, free to +/-20 deg
        t8, x9 = math.tan(math.radians(8)), self.x_le + w["chord"] + 1
        wedge = (cq.Workplane("XZ", origin=(0, yt, 0)).polyline(
            [(-xh, zh), (-(xh + 20 * t8), zh - 20), (-x9, zh - 20), (-x9, zh + 20), (-(xh + 20 * t8), zh + 20)])
            .close().extrude(yt - ya))
        ail = self._prism(outer, ya, yt).intersect(wedge).union(
            cyl((xh, ya, zh), (0, 1, 0), yt - ya, 2 * NOSE)).intersect(gap)
        lat = g["L_bent"] * math.sin(b)
        h, tl_ = (d + g["play"]) / 2, g["liner"]        # slot follows the slope of the shaft, as the camber line does
        ue = g["L_bent"] * math.cos(b) + .7             # inner end of the liner
        ys = (y - 1.3, y + lat + 1.4)
        ail = ail.cut(D.box(-3, ue + tl_, *ys, -h - tl_, h + tl_))
        liner = D.box(2.6, ue + tl_, *ys, -h - tl_, h + tl_).cut(D.box(1, ue, y - 5, y + 20, -h, h))
        self.add(f"aileron_liner_{nm}", put(liner), "BRASS", "cut", note="0.2 mm brass strip folded to a U, glued into the aileron")
        ail = ail.cut(cyl((xh, y + 7.7, zh), (0, 1, 0), 80, d + .1)).cut(cyl((xh, yt - 3.3, zh), (0, 1, 0), 4, 2.5))
        self.add(f"aileron_{nm}", put(ail), "PETG", "print", 1.0)
        self.add(f"hinge_pin_{nm}", put(cyl((xh, y + 7.9, zh), (0, 1, 0), yt - 3.4 - y - 7.9, d)), "STEEL", "cut",
                 note="2 mm spring steel, straight")
        self.add(f"J37_{nm}_setscrew", put(cyl((xh, yt - 3.3, zh), (0, 1, 0), 3, 2.5)), "STEEL", "fastener",
                 note="M2.5x3 set screw DIN 913 A2")

        # cover: follows the lower surface, screw heads sunk, two ribs hold the servo down
        x0, x1, y0, y1 = D.block
        skin = self._prism(outer, y0, y1)
        cov = self._under(1.0, x0 + .9, x1 - .9, y0 + .9, y1 - .9)
        for x in (x0 + .9, x1 - 7.6):
            for q in (y0 + .9, y1 - 6.8):
                cov = cov.union(self._under(2.6, x, x + 6.7, q, q + 5.9))
        for u in (D.u0 + 9, D.u1 - 5):
            cov = cov.union(D.box(u, u + 1.6, D.servo_y[0] + 2, D.servo_y[1] - 2, t + .1, 30))
        self.add(f"servo_cover_{nm}", put(cov.intersect(skin)), "PETG", "print", 1.0)
        for x in (x0 + 4.2, x1 - 4.2):
            for q in (y0 + 3.7, y1 - 3.7):
                z = self._z_lower((x - self.x_le) / w["chord"])
                self.fix("J24 servo cover", "M2", 6, (x, sg * q, z - 1.4), (0, 0, -1), [f"servo_cover_{nm}"], "insert",
                         f"wing_{nm}_outer", grip=1.2, light=True)
        self.ail_kin = dict(xh=xh, zh=zh, bend=b, axis=D.axis, y=y, at=D.at(0, y, 0), L=-u1 - 9.2)

    # -------------------------------------------------------------- tail
    def _tail(self):
        h, q, H, c = self.c["hull"], self.c["tail"], self.hull, self.c["cots"]
        f, o = self.c["frame"], H.dx
        # -- tailcone, one print, tongues onto the longerons
        tc = H.body(h["x_tail"] + .2, h["L"]).cut(H.body(h["x_tail"] - 1, h["L"] + 1, -h["t_tail"]))
        lip = (H.body(h["x_tail"] - 4.5, h["x_tail"] + 8, -h["t_skin"] - .15)
               .cut(H.body(h["x_tail"] - 7, h["x_tail"] + 9, -h["t_skin"] - 1.8)))
        lip = lip.cut(box(390 + o, 412 + o, -60, 60, -4.6, 5.4))
        for sg in (-1, 1):                          # room for the pin saddles
            lip = lip.cut(box(390 + o, 400 + o, sg * 37, sg * 60, 3.0, 15.5))
        tc = tc.union(lip)
        yi = f["y_lon"] - f["side"] / 2
        for sg in (-1, 1):
            tongue = box(398 + o, 430 + o, sg * (yi - f["t_tongue"]), sg * yi, -9, 3.9)
            web = box(424.3 + o, 430 + o, sg * (yi - f["t_tongue"]), sg * 60, -9, 3.9).intersect(H.body(400 + o, 440 + o, -0.8))
            pad = box(400.3 + o, 417 + o, sg * (yi + 8.05), sg * 60, -4, 4).intersect(H.body(400.25 + o, 440 + o, -0.6))
            tc = tc.union(tongue).union(web).union(pad)
            side = "L" if sg < 0 else "R"
            self.fix("J04 tailcone-longeron", "M3", 20, (411.0 + o, sg * (yi + 9.5), 0), (0, -sg, 0),
                     ["tailcone", f"longeron_{side}"], "nut", grip=9.5 + f["t_tongue"])
        tc = tc.union(cyl(polar(392.5 + o, 45, 180), radial(180), 6.0, 8))      # lid aft screw boss
        self.fix("J06 lid-longeron", "M3", 8, polar(392.5 + o, H.R, 180), radial(0),
                 ["lid_aft"], "insert", "tailcone", grip=1.3, light=True)
        # strut bosses (through-tubes at 45/135 deg) and motor-plate ring
        x_a, x_b = q["x_strut"]
        for x, az in zip(q["x_strut"], DIAG):
            for s in (0, 180):
                u = radial(az + s)
                # rib and pointed front edge: the boss carries itself while printing upward
                rib = wedge([(x, 28), (x - 9, 28), (x - 28, 46), (x - 28, 60), (x, 60)], -1.6, 1.6, "z").union(
                    cq.Workplane("XY", origin=(-x, 0, 28)).polyline([(5.3, 5.3), (10.6, 0), (5.3, -5.3), (0, 0)]).close().extrude(30))
                rib = rib.rotate((0, 0, 0), (1, 0, 0), az + s)
                tc = tc.union(rib.intersect(H.body(430 + o, 555 + o, -.8)))
                tc = tc.union(cyl(polar(x, 28, az + s), u, H.r(x) - .8 - 28, 15)
                              .intersect(H.body(480 + o, 555 + o, -.8)))
        ring = revolve([(q["x_plate"] - 10, 42.5), (q["x_plate"] - 9.2, 40.4), (q["x_plate"], 30.0), (q["x_plate"], 43),
                        (q["x_plate"] - 8, 43)]).intersect(H.body(500 + o, 556 + o, -.8))
        tc = tc.union(ring)
        for az in (0, 90, 180, 270):
            tc = tc.union(cyl(polar(q["x_plate"] - 9, q["r_plate_bolt"], az), (1, 0, 0), 9, 10)
                          .intersect(H.body(500 + o, 556 + o, -.8)))
            pf = q["x_plate"] - 9
            run = wedge([(pf + .1, q["r_plate_bolt"] - 5), (pf + .1, 48), (pf - 14, 48)], -4, 4, "z")
            tc = tc.union(run.rotate((0, 0, 0), (1, 0, 0), az).intersect(H.body(480 + o, 556 + o, -.8)))
            tc = tc.cut(box(446 + o, 476 + o, -5, 5, 30, 60).rotate((0, 0, 0), (1, 0, 0), az))  # cooling inlets
        for x, az in zip(q["x_strut"], DIAG):
            tc = tc.cut(cyl(polar(x, 60, az + 180), radial(az), 120, q["d_strut"][0] + 2 * FIT))
        self.add("tailcone", tc, "PETG", "print", 0.88)
        for i, (x, az) in enumerate(zip(q["x_strut"], DIAG), 1):
            self.add(f"strut_tube_{i}", cyl(polar(x, q["L_strut"] / 2, az + 180), radial(az),
                                            q["L_strut"], *q["d_strut"]), "CFRP", "cut")

        # -- motor plate, motor, prop
        xp, tp = q["x_plate"], q["t_plate"]
        pl = cyl((xp, 0, 0), (1, 0, 0), tp, q["d_plate"], 9)
        for az in (45, 135, 225, 315):
            pl = pl.cut(cyl(polar(xp - 1, 25.0, az), (1, 0, 0), 5, 19))
        self.add("motor_plate", pl, "AL6061", "cut")
        m = c["motor"]
        xm = xp + tp
        ad = c["adapter"]
        # fixed end on the plate with the cut shaft pointing forward; the propeller adapter is bolted to the spinning end
        mot = (cyl((xm, 0, 0), (1, 0, 0), 5, 30).union(
               cyl((xm + 5, 0, 0), (1, 0, 0), m["L_body"] - 5, m["d"])).union(
               cyl((xm - m["L_stub"], 0, 0), (1, 0, 0), m["L_stub"], m["d_shaft"])))
        self.add("motor", mot, "COTS", "cots", mass=m["mass"], note=m["pn"])
        xa = xm + m["L_body"]
        xh = xa + ad["h"]
        self.add("prop_adapter", cyl((xa, 0, 0), (1, 0, 0), ad["h"], ad["d"]).union(
                 cyl((xh, 0, 0), (1, 0, 0), ad["L_thread"], ad["d_thread"])), "COTS", "cots", mass=ad["mass"],
                 note=ad["pn"] + ", with its screws")
        xe = xh + c["prop"]["t_hub"]
        self.x_prop = xh + c["prop"]["t_hub"] / 2
        self.add("propeller", self._prop(xh), "COTS", "cots", mass=c["prop"]["mass"], note=c["prop"]["pn"])
        self.add("prop_washer", cyl((xe, 0, 0), (1, 0, 0), 1.6, 12, 6.4), "STEEL", "fastener", note="M6 washer DIN 125 A2")
        self.add("prop_nut", self._hex((xe + 1.6, 0, 0), (1, 0, 0), 10, 6, 6.0), "STEEL", "fastener",
                 note="M6 nyloc DIN 985 A2, replaces the supplied spinner nut")
        for az in (0, 90, 180, 270):
            self.fix("J15 motor-plate", "M3", 8, polar(xp - .5, m["pcd" if az % 180 == 0 else "pcd2"] / 2, az), (1, 0, 0),
                     ["motor_plate"], "tapped", "motor", grip=tp + .5, std="ISO 4762 12.9")
            self.fix("J16 plate-tailcone", "M3", 10, polar(xp + tp, q["r_plate_bolt"], az), (-1, 0, 0),
                     ["motor_plate"], "insert", "tailcone", grip=tp)

        # -- duct with four integral pods
        a, b = q["x_duct"]
        ri, td = q["r_duct_in"], q["t_duct"]
        ro = ri + td
        lipR = 3.0
        lipp = [(a + lipR - lipR * math.cos(math.radians(t_)),
                 ri + lipR + lipR * math.sin(math.radians(t_)) * -1) for t_ in range(0, 91, 15)]
        lipo = [(a + lipR - lipR * math.cos(math.radians(t_)),
                 ri + lipR + lipR * math.sin(math.radians(t_))) for t_ in range(0, 91, 15)]
        duct = revolve(lipp + [(b, ri), (b, ro + .8), (b - 5, ro + .8), (b - 6, ro), (a + 8, ro)]
                       + lipo[::-1][:-1])
        LR, LS = q["leg_root"], q["leg_foot"]
        ll = math.hypot(LS[0] - LR[0], LS[1] - LR[1])
        self.leg_len = ll
        ur, us = (LS[0] - LR[0]) / ll, (LS[1] - LR[1]) / ll
        bore_all = cyl((a - 5, 0, 0), (1, 0, 0), b - a + 60, 2 * ri)
        for i, az0 in enumerate((45, 135, 225, 315)):
            x_st = q["x_strut"][i % 2]
            x_sa = q["x_stator"][i % 2]
            # deep block at the strut takes the leg moment; slim rail runs to the stator
            e = q["x_pod_end"]
            pod = (box(a + 1.5, e, -7, 7, ri + .3, 113.5)
                   .union(box(x_st - 8, LR[1] + 12, -9, 9, ri + .3, 127)))
            # sloping leg socket
            axis = (us, 0.0, ur)
            back = -6.0
            p0 = (LR[1] + back * us, 0.0, LR[0] + back * ur)
            sock = cyl(p0, axis, 34, 14)
            pod = pod.union(sock)
            pod = pod.cut(box(LR[1] + 16, e - 19, -4.6, 4.6, ri + 2.2, 111.5))       # lightening core
            pod = pod.cut(cyl((LR[1], 0, LR[0]), axis, 40, 8 + 2 * FIT))
            pod = pod.cut(cyl((x_st, 0, ri - 2), (0, 0, 1), 30, q["d_strut"][0] + 2 * FIT))
            pod = pod.cut(cyl((x_sa, 0, ri - 2), (0, 0, 1), 14, q["d_stator"][0] + 2 * FIT))
            pod = pod.cut(box(x_st - 9, x_st, -.6, .6, 109, 130))                   # clamp slit
            duct = duct.union(rot(pod, az0))
            duct = duct.cut(rot(cyl((x_st, 0, ri - 4), (0, 0, 1), 12, q["d_strut"][0] + 2 * FIT), az0))
            duct = duct.cut(rot(cyl((x_sa, 0, ri - 4), (0, 0, 1), 12.6, q["d_stator"][0] + 2 * FIT), az0))
            # leg tube, foot
            leg = cyl((LR[1] + .5 * us, 0, LR[0] + .5 * ur), axis, ll, 8, 6)
            self.add(f"leg_tube_{i+1}", rot(leg, az0), "CFRP", "cut")
            foot = cyl((LS[1] - 12 * us, 0, LS[0] - 12 * ur), axis, 15, 12).cut(
                cyl((LS[1] - 13 * us, 0, LS[0] - 13 * ur), axis, 13.6, 8.0))
            self.add(f"foot_{i+1}", rot(foot, az0), "COTS", "cots", mass=2.0,
                     note="8 mm rubber tube cap")
            tang = radial(az0 + 90)
            def hd(st, r, off):
                return tuple(m_ + off * t_ for m_, t_ in zip(polar(st, r, az0), tang))
            neg = tuple(-t_ for t_ in tang)
            self.fix("J17 strut clamp", "M3", 25, hd(x_st - 6.75, 121, 9), neg, ["duct"], "nut", grip=18, light=True)
            lx = (LR[1] + 6 * us, LR[0] + 6 * ur)
            self.fix("J18 leg pin", "M3", 25, hd(lx[0], lx[1], 9), neg,
                     ["duct", f"leg_tube_{i+1}"], "nut", grip=18)
            # four short tubes, one per servo: nothing crosses the hub, wires pass beside the pins
            r_in = q["r_stator_in"]
            self.add(f"stator_tube_{i+1}", cyl(polar(x_sa, r_in, az0), radial(az0), q["r_stator_out"] - r_in,
                                               *q["d_stator"]), "CFRP", "cut")
            self.fix("J19 stator pin", "M2", 20, hd(x_sa, 108.8, 7), neg,
                     ["duct", f"stator_tube_{i+1}"], "nut", grip=14)
        self.add("duct", duct.cut(bore_all.intersect(cyl((a + 3, 0, 0), (1, 0, 0), b, 2 * ri))),
                 "PETG", "print", 0.74, note="1 mm skin solid, pods 3 walls + 25 % gyroid (45 % full)")
        self._centerbody()

    def _hex(self, p, d, af, h, bore):
        n = _v(d)
        pl = cq.Plane(origin=_v(p), normal=n)
        return cq.Workplane(pl).polygon(6, af / math.cos(math.pi / 6)).circle(bore / 2).extrude(h)

    def blade_station(self, r: float) -> Tuple[float, float, float]:
        """(chord mm, pitch angle rad, t/c) of the propeller blade at radius r."""
        p = self.c["cots"]["prop"]
        rr, cc, tt = zip(*p["planform"])
        r_ = min(max(r, rr[0]), rr[-1])
        beta = min(math.atan2(p["pitch"], 2 * math.pi * r), math.radians(p["beta_max_deg"]))
        return float(PchipInterpolator(rr, cc)(r_)), beta, float(PchipInterpolator(rr, tt)(r_))

    def _prop(self, x0):
        """Three Clark Y blades on the vendor hub, for rotation about +x (ADR-0017).

        On the +z blade the leading edge moves toward -y and points forward (+x), so
        x = -u sin(b) + v cos(b), y = u cos(b) + v sin(b).  cad/prop_rotor.py uses the
        opposite sign of u sin(b), which is the other hand (ADR-0022).
        """
        p = self.c["cots"]["prop"]
        sec = ClarkYSection.from_dat(CLARK_Y)
        xm = x0 + p["t_hub"] / 2
        R = p["d"] / 2
        rs = [5.0, 10, 16, 22, 29, 36, 44, 54, 64, 74, 83, 90, 95, 98.5, 100.6, R]
        wires = []
        for r in rs:
            ch, be, tc = self.blade_station(r)
            sb, cb = math.sin(be), math.cos(be)
            pts = []
            for xc, yc in clark_y_points(sec, tc, n=N_SEC):
                u, v = (xc - 0.5) * ch, (yc - 0.035) * ch
                pts.append((-u * sb + v * cb - xm, u * cb + v * sb))
            up, lo = pts[:N_SEC], [pts[N_SEC - 1]] + pts[N_SEC:] + [pts[0]]
            wires.append(cq.Workplane("XY", origin=(0, 0, r)).moveTo(*up[0]).spline(up[1:], includeCurrent=True)
                         .spline(lo[1:], includeCurrent=True).close().wires().val())
        blade = cq.Workplane(obj=cq.Solid.makeLoft(wires, False))
        hub = (cyl((x0, 0, 0), (1, 0, 0), p["t_hub"], p["d_hub"]).edges("%CIRCLE").chamfer(0.5))
        keep_out = (cyl((x0 - 20, 0, 0), (1, 0, 0), 20, 34)
                    .union(cyl((x0 + p["t_hub"], 0, 0), (1, 0, 0), 20, 13)))
        for k in range(3):
            hub = hub.union(rot(blade, 120 * k + 60).cut(keep_out))
        return hub.cut(cyl((x0 - 1, 0, 0), (1, 0, 0), 30, p["bore"]))

    def _centerbody(self):
        q, c = self.c["tail"], self.c["cots"]
        a, b = q["x_cb"]
        dxs = q["x_servo"][0] - 583.8                       # everything around the servos moves with them
        R, t = self.c["hull"]["r_end"], q["t_cb"]
        cb = revolve([(a, 13), (a, R - 3), (a + 3, R), (b, R), (b, R - t), (a + 4.2, R - t),
                      (a + 2, R - 4.5), (a + 2, 13)])
        # stator bosses
        for x, az in zip(q["x_stator"], DIAG):
            for s in (0, 180):
                cb = cb.union(cyl(polar(x, 24, az + s), radial(az + s), R - 24.8, 15))
                # 45 deg ramp down to the front wall: the socket prints without support
                s0, r1 = a + 1.5, 24 + max(0.0, x - 7.5 - a - 1.5)
                foot = revolve([(s0 + 2.5, R - .5), (s0, R - 3), (s0, min(r1, R - 3.1)), (x - 7.5, 24), (x, 24), (x, R - .5)] if r1 > 26
                               else [(s0, R - 3), (s0, 24), (x, 24), (x, R - .5), (s0 + 2.5, R - .5)])
                cb = cb.union(foot.intersect(rot(box(a, b, -5.5, 5.5, 20, R), az + s)))
        # drive cartridge: everything that moves, bearings and servos included, sits on
        # one spider that slides in from aft and is held by the four J21 screws
        cart = cyl((b - 2.8, 0, 0), (1, 0, 0), 2.8, 2 * (R - t - .25), 34)
        xv = q["x_vane_hinge"]
        dsh, (bi, bo, bw) = q["vane_shaft_d"], q["vane_bearing"]
        fl = dsh / 2 - .6                                   # depth of the shaft flats
        for az in VANE_AZ.values():
            blk = (box(xv - 7, xv + 7, -7, 7, 19.0, 24.5)
                   .union(box(xv - 7, xv + 7, -7, 7, 34.0, 45).intersect(
                       cyl((xv - 12, 0, 0), (1, 0, 0), 24, 2 * (R - t - .25))))
                   .union(box(xv - 7, xv + 7, 5.8, 7.6, 19.0, R - t - 1.0)))
            # hard stops: two columns between the bearing webs catch the lever arm at 25 deg
            y_s = 6.2
            t25, c25 = math.tan(math.radians(q["vane_stop_deg"])), math.cos(math.radians(q["vane_stop_deg"]))
            x_s = y_s * t25 + q["lever_w"] / 2 / c25          # leaves the 10.5 mm lever hub a way in
            for sg in (-1, 1):
                blk = blk.union(box(xv + sg * x_s, xv + sg * 7.8, -7.0, -5.4, 19.0, R - t - 1.0))
            sx0, sx1 = q["x_servo"]
            rt, W = q["r_servo_top"], c["servo"]["dims"][1]
            cradle = (box(sx0 - .1 - 1.6, sx1 + .1 + 1.6, -W / 2 - 1.8, W / 2 + 1.8, rt - 13, rt - 3.5)
                      .cut(box(sx0 - .1, sx1 + .1, -W / 2 - .15, W / 2 + .15, 0, 40)))
            # side ears carry the servo strap screws
            for sg in (-1, 1):
                cradle = cradle.union(box(588 + dxs, 596 + dxs, sg * (W / 2 + .15), sg * (W / 2 + 6.3), rt - 11.5, rt - 3.5))
                cradle = cradle.union(cq.Workplane("XY", origin=(0, 0, rt - 11.5)).polyline(
                    [(-595.9 - dxs, sg * (W / 2 + 1)), (-595.9 - dxs, sg * (W / 2 + 6.3)), (-596 - dxs, sg * (W / 2 + 6.3)),
                     (-601.3 - dxs, sg * (W / 2 + 1))]).close().extrude(8))          # print ramp under the ear
            # print ramp under the cradle, down to the tie
            xc = sx1 + 1.7
            cradle = cradle.union(cq.Workplane("XZ", origin=(0, W / 2 + 1.8, 0)).polyline(
                [(-xc + .1, rt - 13), (-xc, rt - 13), (-xc - 3.3, 19.3), (-xc + .1, 19.3)]).close().extrude(W + 3.6))
            tie = box(sx1 + .6, xv - 6, -W / 2 - 1.5, W / 2 + 1.5, 19.2, 24.3)
            # bore the arm in its own axes, then join: keeps the boolean clean at every azimuth
            arm = blk.union(tie).union(cradle)
            for z0, h_, d_ in ((18, 30, 6.8), (20.5, bw + .01, bo + .05), (34.0, bw + .01, bo + .05)):
                arm = arm.cut(cyl((xv, 0, z0), (0, 0, 1), h_, d_))
            cart = cart.union(rot(arm, az))
            # open slot: the shaft enters the shell from aft with the cartridge
            cb = cb.cut(rot(box(xv - 3.8, b + 1, -3.8, 3.8, 20, 60), az))
        # clear bores through everything
        for i, az in enumerate((45.0, 135.0, 225.0, 315.0)):
            x = q["x_stator"][i % 2]
            cb = cb.cut(cyl(polar(x, 20, az), radial(az), 40, q["d_stator"][0] + 2 * FIT))
            self.fix("J20 centerbody-stator", "M2", 16,
                     tuple(m_ + 7.5 * n_ for m_, n_ in zip(polar(x, 31, az), (1, 0, 0))),
                     (-1, 0, 0), ["centerbody", f"stator_tube_{i+1}"],
                     "insert", "centerbody", grip=13.3)
            # insert goes in from the front face, so the screw pulls it into the plastic
            yz = polar(x, 31, az)[1:]
            cb = cb.cut(cyl((a - 1, *yz), (1, 0, 0), x + 7.5 - 17.3 - a + 1.1, 3.6))
        # J21 bosses: full-width web to the shell and a 45 deg ramp under each, so they print
        # without support; turned off the diagonals to leave J20 a straight driver path
        az21 = [az + q["boss_turn"] for az in (45, 135, 225, 315)]
        r0 = 34.2 - 5.5
        ramp = revolve([(b - 11 - (R - t - r0), R - .4), (b - 11 - (R - t - r0), R - t), (b - 11, r0),
                        (b - 2.9, r0), (b - 2.9, R - .4)])
        for az in az21:
            prof = cyl((b - 25, 0, 34.2), (1, 0, 0), 25, 11.0).union(box(b - 25, b, -5.5, 5.5, 34.2, R))
            cb = cb.union(rot(prof, az).intersect(ramp))
            self.fix("J21 cartridge-centerbody", "M3", 12, polar(b + 2.5, 34.2, az), (-1, 0, 0),
                     ["tail_fairing", "vane_cartridge"], "insert", "centerbody", grip=5.4)
        self.add("centerbody", cb, "PETG", "print", 0.85)
        self.add("vane_cartridge", cart, "PETG", "print", 0.80)
        Lc = q["L_cone"]
        cone = revolve([(b + .1, R), (b + 2.5, R), (b + Lc, 14), (b + Lc, 5), (b + Lc - 1.2, 5),
                        (b + Lc - 1.2, 12.6), (b + 3.4, R - 2.2), (b + 2.5, R - 2.2), (b + 2.5, 28), (b + .1, 28)])
        for az in az21:
            cone = cone.cut(cyl(polar(b + 2.5, 34.2, az), (1, 0, 0), 20, 6.4))
        self.add("tail_fairing", cone, "PETG", "print")

        sv = c["servo"]
        ch, tv = q["vane_chord"], q["vane_t"]
        for nm, az in VANE_AZ.items():
            sx0, sx1 = q["x_servo"]
            rt = q["r_servo_top"]
            W = sv["dims"][1]
            body = box(sx0, sx1, -W / 2, W / 2, rt - sv["dims"][2], rt)
            xsft = sx1 - 5.5
            body = body.union(cyl((xsft, 0, rt), (0, 0, 1), 3.6, sv["d_shaft"]))
            self.add(f"servo_vane_{nm}", rot(body, az), "COTS", "cots", mass=sv["mass"], note=sv["pn"])
            strap = (box(588 + dxs, 596 + dxs, -W / 2 - 6.3, W / 2 + 6.3, rt + .05, rt + 1.55)
                     .union(box(588 + dxs, 596 + dxs, W / 2 + .3, W / 2 + 6.3, rt - 3.4, rt + .1))
                     .union(box(588 + dxs, 596 + dxs, -W / 2 - 6.3, -W / 2 - .3, rt - 3.4, rt + .1)))
            self.add(f"servo_strap_{nm}", rot(strap, az), "PETG", "print")
            u = radial(az)
            tg = radial(az + 90)
            for sg in (-1, 1):
                p = tuple(m_ + sg * (W / 2 + 3.3) * t_ for m_, t_ in zip(polar(592 + dxs, rt + 1.55, az), tg))
                self.fix("J22 servo strap", "M2", 10, p, tuple(-x for x in u),
                         [f"servo_strap_{nm}"], "insert", "vane_cartridge", grip=5.05)
            # horn, lever, pushrod
            horn = cyl((xsft, 0, rt + 1.7), (0, 0, 1), 1.8, 8, sv["d_shaft"] + .1).union(
                box(xsft - 1.8, xsft + 1.8, -12, -3.2, rt + 1.7, rt + 3.5)).cut(
                cyl((xsft, -10, rt + 1), (0, 0, 1), 4, 1.54))
            self.add(f"servo_horn_{nm}", rot(horn, az), "COTS", "cots", mass=0.4, note="arm supplied with servo, hole at 10 mm")
            # long lever hub fills the space between the bearings and touches only their inner
            # rings (d5.4 bosses, 0.05 clearance each side), so it
            # locates the shaft both ways and has room for an M3 set screw on the shaft flat
            lever = cyl((xv, 0, 24.9), (0, 0, 1), 8.7, 10.5).union(
                cyl((xv, 0, 24.55), (0, 0, 1), 9.4, 5.4)).cut(cyl((xv, 0, 24), (0, 0, 1), 11, dsh)).union(
                box(xv - q["lever_w"] / 2, xv + q["lever_w"] / 2, -12, -4.4, rt + 1.7, rt + 3.5))
            lever = lever.cut(cyl((xv, 0, 27.6), (0, -1, 0), 7, 3.0)).cut(
                cyl((xv, -10, rt + 1), (0, 0, 1), 4, 1.54))
            self.add(f"vane_lever_{nm}", rot(lever, az), "AL6061", "cut", note="turned hub, 10 mm arm")
            self.add(f"J26_{nm}1_setscrew", rot(cyl((xv, -dsh / 2, 27.6), (0, -1, 0), 3, 3.0), az), "STEEL",
                     "fastener", note="M3x3 set screw DIN 913 A2")
            ends = ((xsft, -10, rt + 4.4), (xv, -10, rt + 4.4))
            rod = bent_rod(*ends, (0, 0, -1), 4.4)
            for k, (e, sg) in enumerate(zip(ends, (1, -1)), 1):
                self.add(f"vane_keeper_{nm}{k}", rot(keeper(e, (sg, 0, 0), (0, 0, -1), 2.8), az), "COTS", "cots",
                         mass=0.1, note="nylon snap keeper for 1.5 mm wire")
            self.add(f"vane_pushrod_{nm}", rot(rod, az), "STEEL", "cots", mass=0.8,
                     note="1.5 mm spring wire, 90 deg ends")
            for k, r0 in ((1, 20.5), (2, 34.0)):
                self.add(f"bearing_{nm}{k}", rot(cyl((xv, 0, r0), (0, 0, 1), bw, bo, bi), az),
                         "STEEL", "cots", mass=1.0, note="684ZZ 4x9x4")
            sh = cyl((xv, 0, 19.2), (0, 0, 1), 34.8, dsh)
            for sg in (-1, 1):
                sh = sh.cut(box(xv - 3, xv + 3, sg * fl, sg * 3, R + 1.5, R + 5.5))
            self.add(f"vane_shaft_{nm}", rot(sh, az), "STEEL", "cut", note="4 mm h6 ground pin, two flats at the vane")
            x0, x1 = xv - .25 * ch, xv + .75 * ch
            rr = R + 1.0
            # plate with an elliptical nose and a tail tapered over the last quarter
            nose = [(x0 + 2 * tv * (1 - math.cos(math.radians(a_))), tv / 2 * math.sin(math.radians(a_)))
                    for a_ in range(0, 91, 15)]
            half = nose + [(x1 - ch / 4, tv / 2), (x1, .25)]
            sec_ = half + [(x, -y) for x, y in half[::-1][:-1]]
            vane = (cq.Workplane("XY", origin=(0, 0, rr + 5.5)).polyline([(-x, y) for x, y in sec_]).close()
                    .extrude(q["vane_tip_r"] - rr - 5.5))
            vane = vane.cut(cyl((xv, 0, rr + 4), (0, 0, 1), 10.5, 8.1))
            # printed clam shell: two halves meet on the vane mid-plane and close on the vane, the
            # shaft and its two flats, so torque and pull go through shape, not through friction
            xr, hy, zt = xv + 14.0, 4.2, rr + 13.5
            grip_ = (cyl((xv, 0, rr - 1), (0, 0, 1), 20, dsh + .1)
                     .cut(box(xv - 3, xv + 3, fl, 3, rr + .6, rr + 4.4))
                     .cut(box(xv - 3, xv + 3, -3, -fl, rr + .6, rr + 4.4)))
            root = (box(xv - 8.6, xr, -hy, hy, rr, rr + 5.3)
                    .union(cyl((xv, 0, rr), (0, 0, 1), 12.9, 8.0).intersect(box(xv - 5, xv + 5, -hy, hy, rr, zt)))
                    .union(box(xv + 3, xr, -hy, hy, rr, zt))
                    .cut(box(xv + 2, xr + 1, -tv / 2, tv / 2, rr + 5.3, zt + 1))   # the 0.2 split gap gives the squeeze
                    .cut(box(xv - 10, xr + 1, -.1, .1, rr - 1, zt + 1))
                    .cut(grip_))
            self.add(f"vane_{nm}", rot(vane, az), "AL6061", "cut", note="1.5 mm aluminium sheet")
            for k, (y0, y1) in (("a", (-9, 0)), ("b", (0, 9))):
                self.add(f"vane_root_{k}_{nm}", rot(root.intersect(box(xv - 20, xv + 30, y0, y1, rr - 5, zt + 5)), az),
                         q["vane_root_mat"], "print", 1.0, note="printed flat on the split face, 100 % full")
            for dx, dz in ((6.0, 9.5), (11.0, 9.5), (6.0, 2.65), (-5.9, 2.65)):
                p = tuple(m_ + hy * t_ for m_, t_ in zip(polar(xv + dx, rr + dz, az), tg))
                self.fix("J23 vane root", "M2", 12, p, tuple(-x for x in tg),
                         [f"vane_root_a_{nm}", f"vane_root_b_{nm}"] + ([f"vane_{nm}"] if dz > 5 else []),
                         "nut", grip=2 * hy)

    # ---------------------------------------------------- fasteners -> holes
    def _apply_fasteners(self):
        S = self.c["fasteners"]
        cnt: Dict[str, int] = {}
        for f in self.fasteners:
            s = S[f.size]
            n = math.sqrt(sum(x * x for x in f.d))
            d = tuple(x / n for x in f.d)
            def at(k):
                return tuple(p + k * u for p, u in zip(f.p, d))
            k = cnt[f.joint] = cnt.get(f.joint, 0) + 1
            jid = f.joint.split()[0]
            tool = cyl(at(-0.5), d, f.L + 1.5, s["clear"])
            head_env = cyl(at(-s["head_h"] - 3), d, s["head_h"] + 3, s["head_d"] + .8)
            for nm in f.clear:
                pt = self.parts[nm]
                try:
                    pt.solid = pt.solid.cut(tool)
                except ValueError as e:
                    raise ValueError(f"{f.joint}: hole in {nm} failed at {f.p}") from e
                if pt.kind == "print":
                    pt.solid = pt.solid.cut(head_env)
                pt.holes.append(dict(joint=f.joint, dia=s["clear"], p=f.p, d=d, type="clear"))
            body = cyl(f.p, d, f.L, s["d"]).union(cyl(at(-s["head_h"]), d, s["head_h"], s["head_d"]))
            mat = "AL6061" if f.light else "STEEL"
            std = "ISO 7380-1 Al 7075" if f.light else f.std
            self.add(f"{jid}_{k}_screw", body, mat, "fastener", note=f"{f.size}x{f.L:g} {std}")
            if f.anchor == "nut":
                nut = self._hex(at(f.grip), d, s["nut_af"], s["nut_h"], s["d"])
                env = cyl(at(f.grip), d, s["nut_h"] + 1, s["nut_af"] / math.cos(math.pi / 6) + .5)
                for nm in f.clear:
                    if self.parts[nm].kind == "print":
                        self.parts[nm].solid = self.parts[nm].solid.cut(env)
                self.add(f"{jid}_{k}_nut", nut, mat, "fastener",
                         note=f"{f.size} nyloc DIN 985 {'Al' if f.light else 'A2'}")
            elif f.anchor == "insert":
                L = s["ins_L"]
                pt = self.parts[f.into]
                pt.solid = pt.solid.cut(cyl(at(f.grip), d, max(L, f.L - f.grip) + 1.0, s["clear"]))
                pt.solid = pt.solid.cut(cyl(at(f.grip), d, L, s["ins_d"]))
                pt.holes.append(dict(joint=f.joint, dia=s["ins_d"] - .5, p=at(f.grip), d=d,
                                     type=f"insert pilot x {L + 1:g} deep"))
                self.add(f"{jid}_{k}_insert", cyl(at(f.grip), d, L, s["ins_d"], s["d"]), "STEEL",
                         "fastener", note=f"{f.size} heat-set insert, brass, {L:g} mm")
            elif f.anchor == "block":                       # aluminium block bonded inside the 8 mm tube
                pt, (bw, bl, bt), t = self.parts[f.into], self.c["frame"]["block"], self.c["frame"]["wall"]
                pt.solid = pt.solid.cut(cyl(at(f.grip - .5), d, t + 1, s["clear"]))
                pt.holes.append(dict(joint=f.joint, dia=s["clear"], p=at(f.grip), d=d, type="one wall, nut block behind"))
                pl = cq.Plane(origin=_v(at(f.grip + t)), xDir=cq.Vector(1, 0, 0), normal=_v(d))
                self.add(f"{jid}_{k}_block", cq.Workplane(pl).rect(bl, bw).circle(s["d"] / 2).extrude(bt), "AL6061", "fastener",
                         note=f"Nut block {bw:g} x {bl:g} x {bt:g}, Al 6061, tapped {f.size} (cut from bar)")
            else:
                pt = self.parts[f.into]
                pt.solid = pt.solid.cut(cyl(at(f.grip), d, f.L - f.grip + .2, s["d"]))
