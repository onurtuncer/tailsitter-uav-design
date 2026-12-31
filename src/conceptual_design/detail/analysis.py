"""detail/analysis.py -- mass roll-up, wing placement, interference check."""
from __future__ import annotations

import itertools
from typing import Dict, List, Tuple

import numpy as np

from .cad import DetailModel

# parts whose overlap is intended (none are structural)
ALLOWED: set = set()
TOL_MM3 = 0.5       # numerical boolean noise


def mesh_volume(shape) -> Tuple[float, Tuple[float, float, float]]:
    """Volume and centroid from a fine closed mesh.

    The CAD kernel's own integration reads 2 to 4 % high on the wing panels,
    whose thin curved skins are trimmed by many ribs.
    """
    v, t = shape.copy(mesh=False).tessellate(0.02, 0.1)
    a, b, c = np.array([p.toTuple() for p in v])[np.array(t)].transpose(1, 0, 2)
    six = np.einsum("ij,ij->i", a, np.cross(b, c))
    return six.sum() / 6, tuple((six[:, None] * (a + b + c)).sum(0) / 4 / six.sum())


def _volume(m: DetailModel, name: str):
    """(volume, centroid) of a part, by mesh for the wing panels; kept, because meshing is slow."""
    s = m.parts[name].solid.val()
    if not name.startswith(("wing_R_", "wing_L_")):
        return s.Volume(), s.Center().toTuple()
    store = m.__dict__.setdefault("_mesh_volumes", {})
    if store.get(name, (None,))[0] is not s:
        store[name] = (s, mesh_volume(s))
    return store[name][1]


def part_mass(m: DetailModel, name: str) -> float:
    p = m.parts[name]
    if p.mass_g is not None:
        return p.mass_g
    rho = m.c["materials"][p.material]["rho"]
    return _volume(m, name)[0] / 1000.0 * rho * p.fill


def mass_table(m: DetailModel) -> Dict[str, Tuple[float, Tuple[float, float, float]]]:
    out = {}
    for n, p in m.parts.items():
        x, y, z = _volume(m, n)[1]
        out[n] = (part_mass(m, n), (-x, y, z))
    H = m.c["cots"]["harness_mass"]
    out["harness"] = (H, (0.5 * (m.c["frame"]["x_lon"][0] + m.c["hull"]["L"]), 0.0, 0.0))
    return out


def cg(tab) -> Tuple[float, Tuple[float, float, float]]:
    M = sum(v[0] for v in tab.values())
    return M, tuple(sum(v[0] * v[1][k] for v in tab.values()) / M for k in range(3))


def inertia(m: DetailModel, tab) -> Tuple[float, float, float]:
    """Diagonal inertia about the CG [kg m2]; solids' own terms scaled to mass."""
    _, (xc, yc, zc) = cg(tab)
    I_cg = [0.0, 0.0, 0.0]
    for n, (w, (x, y, z)) in tab.items():
        dx, dy, dz = x - xc, y - yc, z - zc
        own = (0.0, 0.0, 0.0)
        if n in m.parts:
            s = m.parts[n].solid.val()
            v = s.Volume()
            mm = s.matrixOfInertia(s)
            own = tuple(mm[i][i] / v for i in range(3))
        I_cg[0] += w * (dy * dy + dz * dz + own[0])
        I_cg[1] += w * (dx * dx + dz * dz + own[1])
        I_cg[2] += w * (dx * dx + dy * dy + own[2])
    return tuple(i * 1e-9 for i in I_cg)


def solve_wing_station(cfg: dict, x0: float = 205.0, tol: float = 0.2, itmax: int = 6):
    """Place the wing so AC - CG = static_margin * chord with real part masses."""
    w = cfg["wing"]
    x = x0
    for _ in range(itmax):
        m = DetailModel(cfg, x)
        tab = mass_table(m)
        _, c = cg(tab)
        x_new = c[0] + w["static_margin"] * w["chord"] - w["x_ac_frac"] * w["chord"]
        if abs(x_new - x) < tol:
            return m, tab
        x = round(x_new, 1)
    raise RuntimeError("wing station did not converge")


def interferences(m: DetailModel) -> List[Tuple[str, str, float]]:
    items = [(n, p.solid.val(), p.solid.val().BoundingBox()) for n, p in m.parts.items()]
    out = []
    for (a, A, ba), (b, B, bb) in itertools.combinations(items, 2):
        if (ba.xmin > bb.xmax or bb.xmin > ba.xmax or ba.ymin > bb.ymax or bb.ymin > ba.ymax
                or ba.zmin > bb.zmax or bb.zmin > ba.zmax):
            continue
        if frozenset((a, b)) in ALLOWED:
            continue
        v = A.intersect(B).Volume()
        if v > TOL_MM3:
            out.append((a, b, v))
    return sorted(out, key=lambda t: -t[2])


# ------------------------------------------------------------------ motion
def motion_clashes(m: DetailModel, angles=(-20.0, -10.0, 10.0, 20.0)) -> List[Tuple[str, str, float, float]]:
    """Drive every vane and aileron through its travel and look for contact.

    The vane linkages are parallelograms: arm, lever and vane turn together and
    the rod only translates.  Each aileron is tipped by the bent end of a shaft
    that turns about its own axis.
    """
    from .cad import VANE_AZ, _v, radial

    q = m.c["tail"]
    xv, xs = q["x_vane_hinge"], q["x_servo"][1] - 5.5
    bbs = {n: p.solid.val().BoundingBox() for n, p in m.parts.items()}
    out = []

    def test(moving, th):
        for n, shape in moving.items():
            b = shape.BoundingBox()
            for o, bo in bbs.items():
                if o in moving or (b.xmin > bo.xmax or bo.xmin > b.xmax or b.ymin > bo.ymax or bo.ymin > b.ymax
                                   or b.zmin > bo.zmax or bo.zmin > b.zmax):
                    continue
                v = shape.intersect(m.parts[o].solid.val()).Volume()
                if v > TOL_MM3:
                    out.append((n, o, th, v))

    def turn(name, p0, d, th):
        a = _v(p0)
        return m.parts[name].solid.val().rotate(a, a + _v(d), th)

    for th in angles:
        for k, az in VANE_AZ.items():
            u = radial(az)
            j23 = [n for n in m.parts if n.startswith("J23_")
                   and abs(sum(a * b for a, b in zip((m.parts[n].solid.val().Center().y,
                                                      m.parts[n].solid.val().Center().z), u[1:]))) > 42
                   and sum(a * b for a, b in zip((m.parts[n].solid.val().Center().y,
                                                  m.parts[n].solid.val().Center().z), u[1:])) > 0]
            mv = {n: turn(n, (xv, 0, 0), u, th) for n in
                  [f"vane_{k}", f"vane_root_a_{k}", f"vane_root_b_{k}", f"vane_shaft_{k}", f"vane_lever_{k}",
                   f"J26_{k}1_setscrew"] + j23}
            mv[f"servo_horn_{k}"] = turn(f"servo_horn_{k}", (xs, 0, 0), u, th)
            tip = m.parts[f"servo_horn_{k}"].solid.val()
            # rod end follows the 10 mm arm: arm direction is -y rotated with the vane azimuth
            arm = _v(tuple(-10 * t for t in radial(az - 90)))
            a1 = arm.transform(_rot(_v(u), th)) - arm
            mv[f"vane_pushrod_{k}"] = m.parts[f"vane_pushrod_{k}"].solid.val().translate(a1)
            for e in (1, 2):
                mv[f"vane_keeper_{k}{e}"] = m.parts[f"vane_keeper_{k}{e}"].solid.val().translate(a1)
            del tip
            test(mv, th)
        for s in ("L", "R"):
            mv = aileron_group(m, s, th)
            test(mv, th)
            for n in (f"aileron_{s}", f"aileron_liner_{s}"):     # both move: shaft must stay in its slot
                v = mv[n].intersect(mv[f"aileron_shaft_{s}"]).Volume()
                if v > TOL_MM3:
                    out.append((n, f"aileron_shaft_{s}", th, v))
    return out


def aileron_group(m: DetailModel, s: str, th: float) -> dict:
    """Moving parts of one aileron drive with the aileron at `th` degrees; the hinge pin stays."""
    import math

    from .cad import _v

    g, sg = m.ail_kin, 1 if s == "R" else -1

    def turn(n, p0, d, a):
        o = _v(p0)
        return m.parts[n].solid.val().rotate(o, o + _v(d), a)

    mv = {n: turn(n, (g["xh"], 0, g["zh"]), (0, 1, 0), th) for n in (f"aileron_{s}", f"aileron_liner_{s}", f"J37_{s}_setscrew")}
    # tan(aileron angle) = tan(bend) * sin(shaft angle)
    ts = -sg * math.degrees(math.asin(math.tan(math.radians(th)) / math.tan(g["bend"])))
    for n in m.parts:
        if n in (f"servo_arm_aileron_{s}", f"servo_arm_screw_{s}", f"aileron_coupler_{s}", f"aileron_shaft_{s}",
                 f"J36_{s}_insert", f"J36_{s}_setscrew") or (
                n.startswith("J35_") and m.parts[n].solid.val().Center().y * sg > 0):
            mv[n] = turn(n, (g["at"][0], sg * g["at"][1], g["at"][2]), g["axis"], ts)
    return mv


def camera_group(m: DetailModel, tilt: float) -> dict:
    """Moving parts of the nose camera at a tilt angle: 0 = forward (as drawn), 90 = straight down."""
    import cadquery as cq
    from .cad import _v

    q = m.c["camera"]
    ax = cq.Vector(0, 1, 0)

    def turn(n, x):
        o = _v((x, 0, 0))
        return m.parts[n].solid.val().rotate(o, o + ax, -tilt)

    mv = {n: turn(n, q["x_pivot"]) for n in m.parts
          if n in ("camera_module", "camera_cradle", "tilt_lever") or n.startswith(("J30_", "J31_"))}
    mv["servo_arm_camera"] = turn("servo_arm_camera", q["x_servo"][1])
    k = q["arm"] * 0.5 ** 0.5
    a = _v((k, 0, -k))
    d = a.transform(_rot(ax, -tilt)) - a
    for n in ("camera_pushrod", "camera_keeper_1", "camera_keeper_2"):
        mv[n] = m.parts[n].solid.val().translate(d)
    return mv


def camera_clashes(m: DetailModel, step: float = 15.0) -> List[Tuple[str, str, float, float]]:
    """Tilt the camera through its range; every pair with at least one moving part is checked."""
    lo, hi = m.c["camera"]["tilt"]
    near = {n: p.solid.val() for n, p in m.parts.items() if -p.solid.val().BoundingBox().xmax < 75}
    out = []
    for i in range(int((hi - lo) / step) + 1):
        th = lo + i * step
        mv = camera_group(m, th)
        every = {**near, **mv}
        for a, b in itertools.combinations(every, 2):
            if a not in mv and b not in mv:
                continue
            v = every[a].intersect(every[b]).Volume()
            if v > TOL_MM3:
                out.append((a, b, th, v))
    return out


def _rot(axis, deg):
    import cadquery as cq
    from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt, gp_Trsf
    import math
    t = gp_Trsf()
    t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(axis.x, axis.y, axis.z)), math.radians(deg))
    return cq.Matrix(t)


CARTRIDGE = ("vane", "servo_vane", "servo_strap", "servo_horn", "bearing", "J22", "J23", "J26")


def withdraw_clashes(m: DetailModel, steps=(2, 5, 9, 14, 20, 27, 35, 45, 60, 80)) -> List[Tuple[str, str, float, float]]:
    """Slide the vane cartridge out aft, fairing and J21 screws removed, tubes in place."""
    import cadquery as cq

    gone = CARTRIDGE + ("tail_fairing", "J21")
    mv = {n: p.solid.val() for n, p in m.parts.items() if n.startswith(CARTRIDGE)}
    st = {n: (p.solid.val(), p.solid.val().BoundingBox()) for n, p in m.parts.items()
          if not n.startswith(gone) and -p.solid.val().BoundingBox().xmin > m.c["hull"]["L"]}
    out = []
    for d in steps:
        for n, s in mv.items():
            t = s.translate(cq.Vector(-d, 0, 0))
            b = t.BoundingBox()
            for o, (so, bo) in st.items():
                if (b.xmin > bo.xmax or bo.xmin > b.xmax or b.ymin > bo.ymax or bo.ymin > b.ymax
                        or b.zmin > bo.zmax or bo.zmin > b.zmax):
                    continue
                v = t.intersect(so).Volume()
                if v > TOL_MM3:
                    out.append((n, o, float(d), v))
    return out
