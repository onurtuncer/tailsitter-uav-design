"""detail/stand_cad.py -- the thrust stand as a solid model (ADR-0037).

Stations and axes are those of the aircraft: the real motor plate, duct and
vane drive sit exactly where they fly, on a printed drum that replaces the
tailcone.  Shaft, drum and arm slide and turn; two load cells stop them.
"""
from __future__ import annotations

from typing import Dict, List, Tuple

from .cad import DIAG, DetailModel, Fastener, Part, cyl, box, cq, polar, revolve, rot, wedge

MOVING = ("shaft", "drum", "holder", "arm", "S01", "S02", "S03", "S08", "motor", "prop", "duct", "strut", "stator", "centerbody",
          "vane", "servo", "bearing_T", "bearing_R", "bearing_B", "bearing_L", "tail_fairing", "J")
# aircraft parts the stand carries; the tailcone, legs and their screws stay off
TAIL = ("motor", "prop", "duct", "strut_tube", "stator_tube", "centerbody", "vane", "servo_vane", "servo_horn", "servo_strap", "bearing_T", "bearing_B",
        "bearing_L", "bearing_R", "tail_fairing", "J15", "J17", "J19", "J20", "J21", "J22", "J23", "J26")
DOWN = {"drum": (1, 0, 0), "bearing_base": (0, 0, 1), "bearing_cap": (0, 0, -1), "thrust_bracket": (0, 0, 1), "torque_bracket": (0, 1, 0), "arm": (1, 0, 0)}
DRIVE = ("motor", "motor_plate", "prop_adapter", "propeller", "prop_washer", "prop_nut", "J15")      # all that the bare test needs


def is_moving(name: str) -> bool:
    return name.startswith(MOVING)


class StandModel(DetailModel):
    """`aircraft`: a built DetailModel whose tail is mounted; without it the stand is empty."""

    def __init__(self, cfg: dict, aircraft: DetailModel | None = None, duct: bool = True):
        self.c, self.g = cfg, cfg["rig"]
        self.parts: Dict[str, Part] = {}
        self.fasteners: List[Fastener] = []
        self._frame()
        self._bearings()
        self._rotor()
        self._cells()
        self._apply_fasteners()
        self._record_bores()
        if aircraft is not None:
            for n, p in aircraft.parts.items():
                if n.startswith(TAIL if duct else DRIVE) and not n.startswith(("servo_arm", "servo_cover", "servo_aileron", "servo_camera")):
                    self.parts[n] = p

    # ------------------------------------------------------------ bought frame
    def _profile(self, L: float) -> cq.Workplane:
        """30 x 60 extrusion along +z of its own frame: 60 along local x, 30 along local y."""
        p = self.g["profile"]
        w, h = p["w"], p["h"]
        s = cq.Workplane("XY").rect(w, h).extrude(L)

        def slot(cx, cy, ang):
            u = (cq.Workplane("XY").polyline([(-p["slot"] / 2, 1), (-p["slot"] / 2, -p["lip"]), (-p["inner"] / 2, -p["lip"]),
                                              (-p["inner"] / 2, -5), (-4, -p["depth"]), (4, -p["depth"]), (p["inner"] / 2, -5),
                                              (p["inner"] / 2, -p["lip"]), (p["slot"] / 2, -p["lip"]), (p["slot"] / 2, 1)]).close().extrude(L))
            return u.rotate((0, 0, 0), (0, 0, 1), ang).translate((cx, cy, 0))
        q = p["pitch"] / 2
        for cx in (-q, q):
            s = s.cut(slot(cx, h / 2, 0)).cut(slot(cx, -h / 2, 180))
            s = s.cut(cq.Workplane("XY").center(cx, 0).circle(3.4).extrude(L))
        return s.cut(slot(w / 2, 0, -90)).cut(slot(-w / 2, 0, 90))

    def _frame(self):
        g, b, po, an, bd = (self.g[k] for k in ("profile", "beam", "post", "angle", "board"))
        x0, x1 = b["x"]
        beam = self._profile(x1 - x0).rotate((0, 0, 0), (0, 0, 1), 90).rotate((0, 0, 0), (0, 1, 0), 90)
        self.add("beam", beam.translate((-x1, 0, b["z"] + g["h"] / 2)), "AL6060", "cots", mass=1.55 * (x1 - x0),
                 note=f"Aluminium profile 30 x 60, slot 8, cut {x1 - x0:g} mm")
        zb = b["z"] + g["h"]
        zt = zb + po["L"]
        for i, x in enumerate(po["x"], 1):
            post = self._profile(po["L"]).rotate((0, 0, 0), (0, 0, 1), 90)
            self.add(f"post_{i}", post.translate((-x, 0, zb)), "AL6060", "cots", mass=1.55 * po["L"],
                     note=f"Aluminium profile 30 x 60, slot 8, cut {po['L']:g} mm")
        xa, xb = bd["x"]
        self.add("board", box(xa, xb, -bd["y"], bd["y"], zt, zt + bd["t"]), "PLYWOOD", "cots",
                 mass=(xb - xa) * 2 * bd["y"] * bd["t"] * 0.68e-3, note=f"Birch plywood {bd['t']:g} mm, {xb - xa:g} x {2 * bd['y']:g}")
        k = 0
        rd, rh = bd["recess"]
        for i, x in enumerate(po["x"], 1):
            for lev in ("top", "foot"):
                for sg in (-1, 1):                                  # one bracket ahead, one behind, on opposite slots
                    k += 1
                    y = sg * g["pitch"] / 2 * (1 if lev == "top" else -1)
                    xf = x + sg * g["h"] / 2
                    z, up = (zb, 1) if lev == "top" else (zt, -1)
                    L, w, t, hh = an["leg"], an["w"], an["t"], an["hole"]
                    a = (box(xf, xf + sg * L, y - w / 2, y + w / 2, z, z + up * t)
                         .union(box(xf, xf + sg * t, y - w / 2, y + w / 2, z, z + up * L)))
                    for e in (-1, 1):
                        ye = y + e * (w / 2 - 1.5)
                        a = a.union(wedge([(xf, z), (xf + sg * L, z), (xf + sg * L, z + up * t), (xf + sg * t, z + up * L), (xf, z + up * L)],
                                          ye - 1.5, ye + 1.5, "z"))
                    self.add(f"angle_{k}", a, "AL6060", "cots", mass=30.0, note="Corner bracket 30 x 30, slot 8")
                    self.fix("S06 corner to post", "M6", 12, (xf + sg * t, y, z + up * hh), (-sg, 0, 0), [f"angle_{k}"], "tnut", f"post_{i}", grip=t)
                    if lev == "top":
                        self.fix("S06 corner to beam", "M6", 12, (xf + sg * hh, y, z + t), (0, 0, -1), [f"angle_{k}"], "tnut", "beam", grip=t)
                    else:
                        self.cut("board", cyl((xf + sg * hh, y, zt + bd["t"] - rh), (0, 0, 1), rh + 1, rd))
                        gp = t + bd["t"] - rh
                        self.fix("S07 corner to board", "M6", 20, (xf + sg * hh, y, z - t), (0, 0, 1), [f"angle_{k}", "board"], "nut", grip=gp + 1.6)
                        self.add(f"S07_{k}_washer", cyl((xf + sg * hh, y, z - t + gp), (0, 0, 1), 1.6, 18, 6.4), "STEEL", "fastener",
                                 note="M6 large washer DIN 9021 A2")

    # ------------------------------------------------------------ bearings
    def _bearings(self):
        b, sh = self.g["bearing"], self.g["shaft"]
        zt, R = self.g["beam"]["z"], b["D"] / 2 + b["fit"]
        for i, x in enumerate(b["x"], 1):
            self.add(f"linear_bearing_{i}", cyl((x - b["L"] / 2, 0, 0), (1, 0, 0), b["L"], b["D"], sh["d"]), "STEEL", "cots", mass=15.0,
                     note="Linear bearing LM8UU 8 x 15 x 24, seals removed")
            base = box(x - 30, x + 30, -30, 30, zt - 10, zt).union(box(x - 14, x + 14, -17, 17, 0, zt))
            cap = box(x - 14, x + 14, -17, 17, -11.3, -.3)
            seat = cyl((x - b["L"] / 2 - .1, 0, 0), (1, 0, 0), b["L"] + .2, 2 * R).union(cyl((x - 40, 0, 0), (1, 0, 0), 80, 11))
            self.add(f"bearing_base_{i}", base.cut(seat), "PETG", "print", 0.7)
            self.add(f"bearing_cap_{i}", cap.cut(seat), "PETG", "print", 0.9)
            for sx in (-1, 1):
                for sy in (-1, 1):
                    self.fix("S04 bearing cap", "M3", 16, (x + sx * 9, sy * 12.5, -11.3), (0, 0, 1), [f"bearing_cap_{i}"], "insert",
                             f"bearing_base_{i}", grip=11.3)
                    self.fix("S05 bearing base to beam", "M6", 16, (x + sx * 22, sy * self.g["profile"]["pitch"] / 2, zt - 10), (0, 0, 1),
                             [f"bearing_base_{i}"], "tnut", "beam", grip=10)

    # ------------------------------------------------------------ sliding group
    def _holder(self, name, x, sg):
        """SHF8 flange on the plane x, hub toward sg."""
        h = self.g["holder"]
        s = box(x, x + sg * h["t"], -h["W"] / 2, h["W"] / 2, -h["H"] / 2, h["H"] / 2).union(
            cyl((x, 0, 0), (sg, 0, 0), h["L"], h["d_hub"])).cut(cyl((x - 20, 0, 0), (1, 0, 0), 40, self.g["shaft"]["d"]))
        self.add(name, s, "AL6061", "cots", mass=13.0, note="Shaft flange holder SHF8 with clamp screw")

    def _rotor(self):
        g, q = self.g, self.c["tail"]
        sh, d, h = g["shaft"], g["drum"], g["holder"]
        self.add("shaft", cyl((sh["x_aft"] - sh["L"], 0, 0), (1, 0, 0), sh["L"], sh["d"]), "STEEL", "cots", mass=sh["L"] * .395,
                 note="Hardened chromed shaft 8 h6 x 300")
        x0, x1, xp = d["x_fwd"], d["x_body"], q["x_plate"]
        k = d["r"] - d["r_fwd"]
        drum = revolve([(x0, 0), (x0, d["r_fwd"]), (x0 + k, d["r"]), (x1, d["r"]), (x1, 0)])
        for az in (0, 90, 180, 270):
            foot = box(x1 - 1, xp, -d["foot"], d["foot"], q["r_plate_bolt"] - 5, d["r"] + 5).intersect(cyl((x1 - 2, 0, 0), (1, 0, 0), 20, 2 * d["r"]))
            drum = drum.union(rot(foot, az))
        for x, az in zip(q["x_strut"], DIAG):
            drum = drum.cut(cyl(polar(x, 60, az + 180), tuple(a / 60 for a in polar(0, 60, az)), 120, q["d_strut"][0] + .2))
        drum = drum.cut(cyl((x0 - 1, 0, 0), (1, 0, 0), sh["x_aft"] - x0 + 1.5, sh["d"] + .2))
        self.add("drum", drum, "PETG", "print", 0.45)
        for az in (0, 90, 180, 270):
            self.fix("S03 motor plate to drum", "M3", 10, polar(xp + q["t_plate"], q["r_plate_bolt"], az), (-1, 0, 0), [], "insert", "drum", grip=q["t_plate"])
        self._holder("holder_drum", x0, -1)
        for sy in (-1, 1):
            self.fix("S01 drum to shaft holder", "M5", 16, (x0 - h["t"], sy * h["pitch"] / 2, 0), (1, 0, 0), ["holder_drum"], "insert", "drum", grip=h["t"])
        # torque arm
        ct, t = g["cell_torque"], g["arm_t"]
        xa = ct["x"] - t / 2
        self._holder("holder_arm", xa + t, 1)
        zn = ct["z"] - g["acorn"]["h"]
        L, r = ct["arm"], 8.0
        out = [(-L - r, zn), (-L + 14, zn), (-26, 11), (24, 11), (24, -11), (-26, -11), (-L + 14, zn - 14.5), (-L - r, zn - 14.5)]
        arm = cq.Workplane("YZ", origin=(-(xa + t), 0, 0)).polyline(out).close().extrude(t).cut(cyl((xa - 1, 0, 0), (1, 0, 0), t + 2, sh["d"] + 1))
        self.add("arm", arm, "PETG", "print", 1.0)
        for sy in (-1, 1):
            self.fix("S02 arm to shaft holder", "M5", 25, (xa + t + h["t"], sy * h["pitch"] / 2, 0), (-1, 0, 0), ["holder_arm", "arm"], "nut", grip=h["t"] + t)
        self.fix("S08 arm contact", "M4", 20, (ct["x"], -L, zn - 14.5), (0, 0, 1), ["arm"], "acorn", grip=14.5)

    def _acorn(self, p, d):
        a = self.g["acorn"]
        n = self._hex(p, d, a["af"], 3.2, 4.0)
        q = tuple(u + 3.2 * v for u, v in zip(p, d))
        c = cyl(q, d, a["h"] - 3.2 - a["d"] / 2, a["d"])
        e = tuple(u + (a["h"] - a["d"] / 2) * v for u, v in zip(p, d))
        ball = cq.Workplane(obj=cq.Solid.makeSphere(a["d"] / 2, cq.Vector(), cq.Vector(0, 0, 1), -90, 90, 360)).translate((-e[0], e[1], e[2]))
        bore = cyl(p, d, 5.7, 4.0)
        return n.union(c).union(ball).cut(bore)

    # ------------------------------------------------------------ load cells
    def _cell(self, name, o, along, face, cap):
        """Bar cell from its free end `o` (centre line of the loaded face), running `along`; `face` points into the bar."""
        q = self.g["cell"]
        b, L = q["b"], q["L"]
        mid = tuple(u + b / 2 * f for u, f in zip(o, face))
        end = tuple(u + L * a for u, a in zip(mid, along))
        third = (abs(along[1] * face[2] - along[2] * face[1]), abs(along[2] * face[0] - along[0] * face[2]), abs(along[0] * face[1] - along[1] * face[0]))
        lo = [min(u, v) - b / 2 * (abs(f) + t) for u, v, f, t in zip(mid, end, face, third)]
        hi = [max(u, v) + b / 2 * (abs(f) + t) for u, v, f, t in zip(mid, end, face, third)]
        s = box(lo[0], hi[0], lo[1], hi[1], lo[2], hi[2])
        for k, pos in enumerate(q["holes"]):
            p = tuple(u + pos * a - f for u, a, f in zip(o, along, face))
            s = s.cut(cyl(p, face, b + 2, 4.0 if k < 2 else 5.0))
        for off in (-5.0, 5.0):                                     # the two joined holes that make it a parallel beam
            p = tuple(u + (L / 2 + off) * a - (b / 2 + 1) * t for u, a, t in zip(mid, along, third))
            s = s.cut(cyl(p, third, b + 2, 9.5))
        self.add(name, s, "AL6061", "cots", mass=30.0, note=f"Bar load cell {cap:g} kg, 80 x 12.7 x 12.7, with HX711 board")

    def _cells(self):
        g, q = self.g, self.g["cell"]
        ct, cu, b, zt = g["cell_thrust"], g["cell_torque"], q["b"], g["beam"]["z"]
        # thrust: bar across the axis, pushed forward at its outer hole
        xa = ct["x_aft"]
        xf = xa - b
        y0 = -q["holes"][0]
        self._cell("cell_thrust", (xa, y0, 0), (0, 1, 0), (-1, 0, 0), ct["cap"])
        self.fix("S09 thrust contact", "M4", 16, (xf, 0, 0), (1, 0, 0), [], "acorn", grip=b)
        pad = 16.3
        br = (box(166, xf - 3.3, -30, 48, zt - 10, zt).union(box(166, xf, 47.5, 78, zt - 10, zt))
              .union(box(xf - pad, xf, 47.5, 78, -9, zt - 5))
              .union(wedge([(xf - pad, zt - 10), (xf - pad, -5), (xf - pad - 15, zt - 10)], 58.5, 66.5, "z")))
        self.add("thrust_bracket", br, "PETG", "print", 0.7)
        for k in (2, 3):
            self.fix("S10 thrust cell", "M5", 25, (xf - pad, y0 + q["holes"][k], 0), (1, 0, 0), ["thrust_bracket"], "cell", "cell_thrust", grip=pad)
        for x in (176, 204):
            for sy in (-1, 1):
                self.fix("S11 thrust bracket to beam", "M6", 16, (x, sy * g["profile"]["pitch"] / 2, zt - 10), (0, 0, 1), ["thrust_bracket"], "tnut", "beam", grip=10)
        # torque: bar beside the beam, pressed down half-way between its two free holes
        yf = -cu["arm"] - (q["holes"][0] + q["holes"][1]) / 2
        zc, xc = cu["z"] + b, cu["x"]
        self._cell("cell_torque", (xc, yf, cu["z"]), (0, 1, 0), (0, 0, 1), cu["cap"])
        yb = -g["profile"]["w"] / 2
        tb = box(xc - 35, xc + 35, yb - 10, yb, zc - 9.7, zc + pad).union(box(xc - 13, xc + 13, -80, yb - 5, zc, zc + pad))
        self.add("torque_bracket", tb, "PETG", "print", 0.7)
        for k in (2, 3):
            self.fix("S12 torque cell", "M5", 25, (xc, yf + q["holes"][k], zc + pad), (0, 0, -1), ["torque_bracket"], "cell", "cell_torque", grip=pad)
        for sx in (-1, 1):
            self.fix("S13 torque bracket to beam", "M6", 16, (xc + sx * 26, yb - 10, zt + g["profile"]["h"] / 2), (0, 1, 0), ["torque_bracket"], "tnut", "beam", grip=10)

    # ------------------------------------------------------------ fasteners the airframe does not use
    def _apply_fasteners(self):
        S, p = self.c["fasteners"], self.g["profile"]
        special = [f for f in self.fasteners if f.anchor in ("tnut", "acorn", "cell")]
        plain = [f for f in self.fasteners if f not in special]
        cnt: Dict[str, int] = {}
        for f in special:
            s, jid = S[f.size], f.joint.split()[0]
            k = cnt[jid] = cnt.get(jid, 0) + 1

            def at(v, f=f):
                return tuple(a + v * b for a, b in zip(f.p, f.d))
            for nm in f.clear:
                pt = self.parts[nm]
                pt.solid = pt.solid.cut(cyl(at(-.5), f.d, f.L + 1.5, s["clear"]))
                if pt.kind == "print":
                    pt.solid = pt.solid.cut(cyl(at(-s["head_h"] - 3), f.d, s["head_h"] + 3, s["head_d"] + .8))
                pt.holes.append(dict(joint=f.joint, dia=s["clear"], p=f.p, d=f.d, type="clear"))
            self.add(f"{jid}_{k}_screw", cyl(f.p, f.d, f.L, s["d"]).union(cyl(at(-s["head_h"]), f.d, s["head_h"], s["head_d"])), "STEEL", "fastener",
                     note=f"{f.size}x{f.L:g} ISO 7380-1 A2")
            if f.anchor == "tnut":
                # the bar of the nut lies under the lips of the slot, long side along it
                lng = (1, 0, 0) if f.into == "beam" else (0, 0, 1)
                pl = cq.Plane(origin=cq.Vector(-at(f.grip + p["lip"])[0], *at(f.grip + p["lip"])[1:]), xDir=cq.Vector(-lng[0], lng[1], lng[2]),
                              normal=cq.Vector(-f.d[0], f.d[1], f.d[2]))
                nut = cq.Workplane(pl).rect(14, 13).circle(s["d"] / 2).extrude(3.0)
                self.add(f"{jid}_{k}_tnut", nut, "STEEL", "fastener", note=f"Slot-8 T-nut, {f.size}")
            elif f.anchor == "acorn":
                self.add(f"{jid}_{k}_acorn", self._acorn(at(f.grip), f.d), "STEEL", "fastener", note="M4 cap nut DIN 1587 A2")
        self.fasteners = plain
        super()._apply_fasteners()
        self.fasteners = plain + special

    def _record_bores(self):
        q, b = self.c["tail"], self.g["bearing"]
        for x, az in zip(q["x_strut"], DIAG):
            self.parts["drum"].holes.append(dict(joint="STRUT", dia=q["d_strut"][0] + .2, p=polar(x, self.g["drum"]["r"], az),
                                                 d=tuple(a for a in polar(0, 1, az)), type="strut tube, through"))
        self.parts["drum"].holes.append(dict(joint="SHAFT", dia=self.g["shaft"]["d"] + .2, p=(self.g["drum"]["x_fwd"], 0, 0), d=(1, 0, 0), type="18.5 deep, ream"))
        xa = self.g["cell_torque"]["x"] - self.g["arm_t"] / 2
        self.parts["arm"].holes.append(dict(joint="SHAFT", dia=self.g["shaft"]["d"] + 1, p=(xa, 0, 0), d=(1, 0, 0), type="clear of the shaft, through"))
        for i, x in enumerate(b["x"], 1):
            for n in ("base", "cap"):
                self.parts[f"bearing_{n}_{i}"].holes.append(dict(joint="BRG", dia=b["D"] + 2 * b["fit"], p=(x - 12, 0, 0), d=(1, 0, 0), type="half seat for LM8UU"))


def own_parts(m: StandModel) -> List[str]:
    return [n for n in m.parts if not n.startswith(TAIL)]


def carried(m: StandModel) -> Tuple[float, float, float]:
    """Mass [g], centre station [mm] and transverse inertia about it [g mm2] of all that hangs on the shaft ahead of its end."""
    from .analysis import part_mass
    rows = []
    for n, p in m.parts.items():
        if is_moving(n) and not n.startswith(("shaft", "arm", "holder_arm", "S02", "S08")):
            s = p.solid.val()
            w = part_mass(m, n)
            c = s.Center()
            own = s.matrixOfInertia(s)[1][1] / s.Volume()
            rows.append((w, -c.x, c.z, own))
    M = sum(r[0] for r in rows)
    x = sum(r[0] * r[1] for r in rows) / M
    return M, x, sum(r[0] * (r[3] + (r[1] - x) ** 2 + r[2] ** 2) for r in rows)


def moved(m: StandModel, turn: float = 0.0, slide: float = 0.0) -> Dict[str, cq.Shape]:
    """The sliding group turned by `turn` degrees about the axis and slid aft by `slide` mm."""
    o, e = cq.Vector(0, 0, 0), cq.Vector(1, 0, 0)
    return {n: p.solid.val().rotate(o, e, turn).translate(cq.Vector(-slide, 0, 0)) for n, p in m.parts.items() if is_moving(n)}




CONTACT = {("S08", "cell_torque"), ("shaft", "S09")}                  # where the sliding group is meant to press


def contacts(m: StandModel, steps=((1.5, 0.0), (-1.5, 0.0), (0.0, 4.0), (0.0, -0.4))) -> List[Tuple[str, str, float]]:
    """Anything the sliding group hits over its travel, other than the two load cells."""
    fixed = [(n, p.solid.val(), p.solid.val().BoundingBox()) for n, p in m.parts.items() if not is_moving(n)]
    out = []
    for turn, slide in steps:
        for a, A in moved(m, turn, slide).items():
            x = A.BoundingBox()
            for n, B, y in fixed:
                if (x.xmin > y.xmax or y.xmin > x.xmax or x.ymin > y.ymax or y.ymin > x.ymax or x.zmin > y.zmax or y.zmin > x.zmax
                        or any(a.startswith(u) and n.startswith(v) for u, v in CONTACT)):
                    continue
                v = A.intersect(B).Volume()
                if v > 0.5:
                    out.append((a, n, v))
    return out
