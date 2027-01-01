"""detail/printing.py -- print orientation, bed fit and overhang check of the printed airframe parts.

Each part is turned so that its `DOWN` direction faces the bed, voxelised, and
read layer by layer as a printer would lay it.  A layer may step out sideways
by `overhang` per unit height; what goes further is a ledge (one side held)
or a bridge (held on two or more sides).
"""
from __future__ import annotations

from typing import Dict, Tuple

import cadquery as cq
import numpy as np
from scipy import ndimage

NOSE, AFT, BELLY, TOP = (1, 0, 0), (-1, 0, 0), (0, 0, 1), (0, 0, -1)
DOWN: Dict[str, Tuple[int, int, int]] = {      # body direction that faces the bed
    "nose_ring": AFT, "shell_lower_fwd": NOSE, "lid_fwd": NOSE, "shell_lower_aft": AFT, "lid_aft": AFT,
    "battery_tray": BELLY,
    "fc_tray": BELLY, "gps_bridge": TOP, "pitot_mast": NOSE, "pitot_block": NOSE,
    "camera_frame": AFT, "camera_cradle": AFT, "camera_strap": NOSE,
    "saddle_spar_R": NOSE, "saddle_pin_R": NOSE, "saddle_spar_L": NOSE, "saddle_pin_L": NOSE, "tailcone": NOSE,
}
RIGHT, LEFT = (0, 1, 0), (0, -1, 0)
SAYS = {RIGHT: "lever side down", NOSE: "nose end down", AFT: "aft end down", BELLY: "belly side down", TOP: "top side down"}


DOWN["tilt_lever"] = RIGHT
WING: Dict[str, Tuple[int, int, int]] = {       # panels stand on their joint face, caps lie on the outside
    "wing_R_inner": RIGHT, "wing_R_outer": LEFT, "wing_L_inner": LEFT, "wing_L_outer": RIGHT,
    "wing_tip_R": RIGHT, "wing_tip_L": LEFT, "wing_root_R": RIGHT, "wing_root_L": LEFT, "aileron_R": LEFT, "aileron_L": RIGHT,
    **{f"{n}_{s}": d for s in "RL" for n, d in (("aileron_hinge", NOSE), ("aileron_coupler", NOSE), ("servo_cover", BELLY))},
}
DOWN.update(WING)


def says(name: str) -> str:
    if name in WING:
        return next(t for k, t in (
            ("wing_tip", "flat side down"), ("wing_root", "tab up"), ("aileron_hinge", "forward face down"), ("aileron_coupler", "arm slot down"),
            ("servo_cover", "outside down"), ("aileron", "inboard end down"), ("wing", "joint face down")) if name.startswith(k))
    return SAYS[DOWN[name]]


def oriented(shape: cq.Shape, down) -> cq.Shape:
    """Turn the part so `down` points at the bed and set it on z = 0, centred."""
    o = cq.Vector(0, 0, 0)
    if down == NOSE:
        shape = shape.rotate(o, cq.Vector(0, 1, 0), 90)
    elif down == AFT:
        shape = shape.rotate(o, cq.Vector(0, 1, 0), -90)
    elif down == RIGHT:
        shape = shape.rotate(o, cq.Vector(1, 0, 0), -90)
    elif down == LEFT:
        shape = shape.rotate(o, cq.Vector(1, 0, 0), 90)
    elif down == BELLY:
        shape = shape.rotate(o, cq.Vector(1, 0, 0), 180)
    b = shape.BoundingBox()
    return shape.translate(cq.Vector(-b.center.x, -b.center.y, -b.zmin))


def stand(m, name: str) -> cq.Shape:
    """The part turned for printing; the coupler is first turned square, because it slopes in the wing."""
    s = m.parts[name].solid.val()
    if name.startswith("aileron_coupler"):
        s = s.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), -m.c["wing"]["drive"]["tilt"])
    return oriented(s, DOWN[name])


def voxels(shape: cq.Shape, h: float) -> np.ndarray:
    """Solid / empty at layer mid-heights: count surface crossings along each vertical line."""
    v, tri = shape.tessellate(0.05, 0.2)
    P = np.array([p.toTuple() for p in v])
    lo, hi = P.min(0) - h, P.max(0) + h
    nx, ny = (np.ceil((hi - lo)[:2] / h)).astype(int)
    nz = int(np.ceil(P[:, 2].max() / h - 1e-6))
    flip = np.zeros((nx, ny, nz + 1), np.int16)
    off = np.array([0.4637, 0.5291]) * h                  # keeps the lines off edges and vertices
    for a, b, c in P[np.array(tri)]:
        d = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        if abs(d) < 1e-10:
            continue
        t = np.array([a, b, c])
        i0, j0 = np.maximum(np.ceil((t[:, :2].min(0) - lo[:2] - off) / h), 0).astype(int)
        i1, j1 = np.floor((t[:, :2].max(0) - lo[:2] - off) / h).astype(int)
        if i1 < i0 or j1 < j0:
            continue
        X, Y = np.meshgrid(lo[0] + off[0] + h * np.arange(i0, i1 + 1), lo[1] + off[1] + h * np.arange(j0, j1 + 1),
                           indexing="ij")
        u = ((X - a[0]) * (c[1] - a[1]) - (Y - a[1]) * (c[0] - a[0])) / d
        w = ((b[0] - a[0]) * (Y - a[1]) - (b[1] - a[1]) * (X - a[0])) / d
        ii, jj = np.nonzero((u >= 0) & (w >= 0) & (u + w <= 1))
        z = a[2] + u[ii, jj] * (b[2] - a[2]) + w[ii, jj] * (c[2] - a[2])
        k = np.clip(np.ceil(z / h - 0.5), 0, nz).astype(int)
        np.add.at(flip, (ii + i0, jj + j0, k), 1)
    return (np.cumsum(flip, axis=2)[:, :, :nz] % 2).astype(bool)


def _spanned(me: np.ndarray, below: np.ndarray) -> bool:
    """True when a printed line can cross the patch: nearly every cell has support at both ends along one axis."""
    both = np.zeros_like(me)
    for q, flip in ((below, False), (below.T, True)):
        ends = (np.maximum.accumulate(q, 0) & np.maximum.accumulate(q[::-1], 0)[::-1])
        both |= ends.T if flip else ends
    return float(both[me].mean()) > 0.9


def check(shape: cq.Shape, down=None, h: float = 0.5, overhang: float = 1.2, spot: float = 4.0, bed_support: float = 12.0) -> dict:
    """Largest ledge and bridge [mm], where they are above the bed, and the box the part needs."""
    s = shape if down is None else oriented(shape, down)
    b = s.BoundingBox()
    V = voxels(s, h)
    out = dict(size=(b.xlen, b.ylen, b.zlen), ledge=0.0, ledge_z=0.0, ledge_at=(0, 0), bridge=0.0, bridge_z=0.0, support=0.0,
               bed_area=float(V[:, :, 0].sum() * h * h))
    reach = overhang * h
    for k in range(1, V.shape[2]):
        if not (V[:, :, k] & ~V[:, :, k - 1]).any():
            continue
        dist = ndimage.distance_transform_edt(~V[:, :, k - 1]) * h
        loose = V[:, :, k] & (dist > max(reach, 1.45 * h))
        if not loose.any():
            continue
        lab, n = ndimage.label(loose, np.ones((3, 3)))
        for i, sl in enumerate(ndimage.find_objects(lab), 1):
            sl = tuple(slice(max(q.start - 4, 0), q.stop + 4) for q in sl)
            me = lab[sl] == i
            if me.sum() * h * h < spot:
                continue
            if k * h <= bed_support and V[:, :, :k][sl][me].any(axis=1).mean() < 0.1:
                out["support"] = max(out["support"], k * h)
                continue
            rim = ndimage.binary_dilation(me, np.ones((3, 3)), 3) & V[:, :, k - 1][sl]
            depth = float(dist[sl][me].max())
            _, sides = ndimage.label(rim, np.ones((3, 3)))
            if sides >= 2 or _spanned(me, V[:, :, k - 1][sl]):
                if 2 * depth > out["bridge"]:
                    out.update(bridge=2 * depth, bridge_z=k * h)
            elif depth > out["ledge"]:
                ij = np.argwhere(me).mean(0) + [q.start for q in sl]
                out.update(ledge=depth, ledge_z=k * h, ledge_at=tuple(np.round((ij - np.array(V.shape[:2]) / 2) * h, 1)))
    return out


def check_parts(m) -> Dict[str, dict]:
    """Every printed airframe part; support in the open servo pocket counts as solid."""
    p = m.c["printer"]
    out = {}
    for n, d in DOWN.items():
        s = stand(m, n)
        if n in m.print_support:
            s = oriented(m.parts[n].solid.union(m.print_support[n]).val(), d)
        r = check(s, h=0.25 if n in WING else 0.5, spot=p["max_spot"], bed_support=p["bed_support"])
        r["how"] = says(n)
        r["pocket"] = n in m.print_support
        r["ok"] = (r["ledge"] <= p["max_ledge"] and r["bridge"] <= p["max_bridge"]
                   and all(a <= b for a, b in zip(sorted(r["size"][:2]), sorted(p["bed"][:2]))) and r["size"][2] <= p["bed"][2])
        out[n] = r
    return out
