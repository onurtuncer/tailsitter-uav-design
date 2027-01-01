"""detail/drawings.py -- A3 part drawings: hidden-line views, datum hole table."""
from __future__ import annotations

from typing import List

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.BRepLib import BRepLib
from OCP.GCPnts import GCPnts_QuasiUniformDeflection
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt
from OCP.HLRAlgo import HLRAlgo_Projector
from OCP.HLRBRep import HLRBRep_Algo, HLRBRep_HLRToShape
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

A3 = (16.54, 11.69)
# name -> (view normal toward the eye, x direction on paper), body axes
VIEWS = {
    "SIDE (from right)": ((0, 1, 0), (1, 0, 0)),
    "TOP (from above)": ((0, 0, -1), (1, 0, 0)),
    "AFT (looking forward)": ((-1, 0, 0), (0, 1, 0)),
    "ISO": ((-0.6, 0.62, -0.5), (0.72, 0.69, 0.0)),
}


def _lines(comp, tol=0.05):
    out = []
    if comp is None or comp.IsNull():
        return out
    BRepLib.BuildCurves3d_s(comp)
    ex = TopExp_Explorer(comp, TopAbs_EDGE)
    while ex.More():
        c = BRepAdaptor_Curve(TopoDS.Edge_s(ex.Current()))
        d = GCPnts_QuasiUniformDeflection(c, tol)
        if d.IsDone():
            out.append([(d.Value(i).X(), d.Value(i).Y()) for i in range(1, d.NbPoints() + 1)])
        ex.Next()
    return out


def project(shape, normal, xdir, hidden=True):
    algo = HLRBRep_Algo()
    algo.Add(shape.wrapped)
    algo.Projector(HLRAlgo_Projector(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(*normal), gp_Dir(*xdir))))
    algo.Update()
    algo.Hide()
    h = HLRBRep_HLRToShape(algo)
    vis = _lines(h.VCompound()) + _lines(h.OutLineVCompound())
    hid = _lines(h.HCompound()) if hidden else []
    return vis, hid


def _dim(ax, p, q, off, text, vertical=False):
    kw = dict(arrowprops=dict(arrowstyle="<->", lw=0.6, color="k", shrinkA=0, shrinkB=0))
    if vertical:
        x = p[0] + off
        ax.annotate("", (x, p[1]), (x, q[1]), **kw)
        for y in (p[1], q[1]):
            ax.plot([p[0], x], [y, y], lw=0.35, color="k")
        ax.text(x, (p[1] + q[1]) / 2, text, fontsize=7.5, rotation=90, ha="center", va="center",
                bbox=dict(fc="w", ec="none", pad=1.2))
    else:
        y = p[1] + off
        ax.annotate("", (p[0], y), (q[0], y), **kw)
        for x in (p[0], q[0]):
            ax.plot([x, x], [p[1], y], lw=0.35, color="k")
        ax.text((p[0] + q[0]) / 2, y, text, fontsize=7.5, ha="center", va="center",
                bbox=dict(fc="w", ec="none", pad=1.2))


def _direction(d):
    ax = max(range(3), key=lambda i: abs(d[i]))
    if abs(d[ax]) > 0.999:
        return ("+" if d[ax] > 0 else "-") + ("X", "Y", "Z")[ax]
    return "(" + ", ".join(f"{v:.2f}" for v in d) + ")"


def title_block(fig, title, number, material, qty, mass, sheet, rev, notes: List[str]):
    fig.add_artist(plt.Rectangle((0.02, 0.025), 0.96, 0.95, fill=False, lw=1.2))
    x0, w = 0.63, 0.35
    fig.add_artist(plt.Rectangle((x0, 0.025), w, 0.125, fill=False, lw=1.0))
    fig.text(x0 + .008, 0.126, title, fontsize=12, weight="bold")
    fig.text(x0 + .008, 0.104, f"No. {number}", fontsize=8.5)
    fig.text(x0 + .008, 0.084, f"Material: {material}", fontsize=8)
    fig.text(x0 + .008, 0.064, f"Qty: {qty}     Mass: {mass}", fontsize=8)
    fig.text(x0 + .008, 0.044, "mm  |  views as labelled  |  break edges 0.3  |  STEP model is the master for free-form surfaces",
             fontsize=6.4)
    fig.text(x0 + w - .008, 0.104, f"Sheet {sheet}", fontsize=8.5, ha="right")
    fig.text(x0 + w - .008, 0.126, f"Rev {rev}", fontsize=8.5, ha="right")
    fig.text(0.03, 0.036, "\n".join(notes), fontsize=7.2, va="bottom", linespacing=1.35)


def part_sheet(pdf, part, meta: dict, sheet: str, rev: str):
    s = part.solid.val()
    bb = s.BoundingBox()
    fig = plt.figure(figsize=A3)
    slots = {"SIDE (from right)": (0.05, 0.60, 0.42, 0.33), "TOP (from above)": (0.05, 0.20, 0.42, 0.33),
             "AFT (looking forward)": (0.49, 0.60, 0.24, 0.33), "ISO": (0.75, 0.62, 0.22, 0.30)}
    ext = {"SIDE (from right)": (bb.xlen, bb.zlen), "TOP (from above)": (bb.xlen, bb.ylen),
           "AFT (looking forward)": (bb.ylen, bb.zlen)}
    # one common scale for the three orthographic views
    sc = min(min(slots[v][2] * A3[0] * 25.4 * .80 / max(e[0], 1), slots[v][3] * A3[1] * 25.4 * .74 / max(e[1], 1))
             for v, e in ext.items())
    std = [k for k in (5, 4, 3, 2.5, 2, 1.5, 1, .75, .5, .4, .3, .25, .2) if k <= sc]
    sc = std[0] if std else sc
    for v, (n, xd) in VIEWS.items():
        rect = slots[v]
        ax = fig.add_axes(rect)
        ax.set_axis_off()
        vis, hid = project(s, n, xd, hidden=(v != "ISO" and meta.get("hidden", True)))
        for ln in hid:
            ax.plot(*zip(*ln), color="0.62", lw=0.35, ls=(0, (4, 2)))
        for ln in vis:
            ax.plot(*zip(*ln), color="k", lw=0.7 if v != "ISO" else 0.5)
        pts = [p for ln in vis for p in ln] or [(0, 0)]
        x0, x1 = min(p[0] for p in pts), max(p[0] for p in pts)
        y0, y1 = min(p[1] for p in pts), max(p[1] for p in pts)
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        W, H = rect[2] * A3[0] * 25.4, rect[3] * A3[1] * 25.4
        if v == "ISO":
            k = min(W / max(x1 - x0, 1), H / max(y1 - y0, 1)) * .92
        else:
            k = sc
            o = 7 / k
            _dim(ax, (x0, y0), (x1, y0), -o, f"{x1 - x0:.1f}")
            _dim(ax, (x0, y0), (x0, y1), -o, f"{y1 - y0:.1f}", vertical=True)
        ax.set_xlim(cx - W / 2 / k, cx + W / 2 / k)
        ax.set_ylim(cy - H / 2 / k, cy + H / 2 / k)
        ax.set_title(v + ("" if v == "ISO" else ("   1:%g" % round(1 / sc, 2) if sc < 1 else "   %g:1" % sc)), fontsize=8, loc="left", color="0.25")
    if part.holes:
        st0 = -bb.xmax
        uniq, seen = [], set()
        for h in part.holes:
            key = (round(h["p"][0], 1), round(h["p"][1], 1), round(h["p"][2], 1), h["dia"])
            if key not in seen:
                seen.add(key)
                uniq.append(h)
        rows = [[str(i), h["joint"].split()[0], f"{h['p'][0] - st0:.1f}", f"{h['p'][1]:.1f}", f"{h['p'][2]:.1f}",
                 f"{h['dia']:.1f}", _direction(h["d"]), h["type"]] for i, h in enumerate(uniq, 1)]
        nmax = 24
        ax = fig.add_axes((0.49, 0.165, 0.485, 0.41))
        ax.set_axis_off()
        ax.set_title("HOLE TABLE   X from the forward end, Y and Z from the vehicle axis", fontsize=8, loc="left")
        cols = ["#", "Joint", "X", "Y", "Z", "dia", "Axis", "Type"]
        two = len(rows) > nmax
        for j, chunk in enumerate([rows[:nmax], rows[nmax:2 * nmax]] if two else [rows]):
            if not chunk:
                continue
            h = min(0.92, 0.036 * (len(chunk) + 1))
            wd = 0.49 if two else 0.9
            tb = ax.table(chunk, colLabels=cols, bbox=(j * .51, 0.97 - h, wd, h),
                          colWidths=[.06, .09, .12, .12, .12, .09, .22, .28], cellLoc="center")
            tb.auto_set_font_size(False)
            tb.set_fontsize(5.6 if two else 6.8)
            for c in tb.get_celld().values():
                c.set_linewidth(0.4)
    title_block(fig, meta["title"], meta["number"], meta["material"], meta["qty"], meta["mass"], sheet, rev, meta["notes"])
    pdf.savefig(fig)
    plt.close(fig)


def propeller_sheet(pdf, m, number, sheet, rev):
    """Bought part: envelope, interface and blade stations as modelled."""
    import math

    from .cad import cq
    p = m.c["cots"]["prop"]
    x0 = m.x_prop - p["t_hub"] / 2
    s = m.parts["propeller"].solid.val()
    R = p["d"] / 2
    fig = plt.figure(figsize=A3)
    k = 0.8                                              # 1:1.25
    slots = {"AFT (looking forward)": (0.035, 0.15, 0.44, 0.80), "SIDE (from right)": (0.485, 0.15, 0.13, 0.80),
             "ISO": (0.64, 0.66, 0.33, 0.28)}
    # the blade that stands up in the aft view points at -z; view it edge-on beside the disc
    for v, rect in slots.items():
        n, xd = VIEWS[v]
        ax = fig.add_axes(rect)
        ax.set_axis_off()
        vis, _ = project(s, n, xd, hidden=False)
        for ln in vis:
            ax.plot(*zip(*ln), color="k", lw=0.8 if v != "ISO" else 0.6)
        pts = [q for ln in vis for q in ln]
        a0, a1 = min(q[0] for q in pts), max(q[0] for q in pts)
        b0, b1 = min(q[1] for q in pts), max(q[1] for q in pts)
        W, H = rect[2] * A3[0] * 25.4, rect[3] * A3[1] * 25.4
        kk = k if v != "ISO" else min(W / (a1 - a0), H / (b1 - b0)) * .9
        cx, cy = ((a0 + a1) / 2, (b0 + b1) / 2) if v == "ISO" else ((0.0 if v.startswith("AFT") else (a0 + a1) / 2), 0.0)
        cl = dict(color="0.4", lw=0.5, ls=(0, (12, 3, 2, 3)))
        if v.startswith("AFT"):
            t = [math.radians(i) for i in range(361)]
            ax.plot([R * math.cos(i) for i in t], [R * math.sin(i) for i in t], **cl)
            for az in (90, 210, 330):
                c, d = math.cos(math.radians(az)), math.sin(math.radians(az))
                ax.plot([-12 * c, (R + 6) * c], [-12 * d, (R + 6) * d], **cl)
            _dim(ax, (-R, 0), (R, 0), -R - 9, f"Ø{p['d']:.0f}")
            ax.annotate(f"Ø{p['d_hub']:.0f} hub", (5.3, 5.3), (30, 34), fontsize=8, arrowprops=dict(arrowstyle="->", lw=0.6))
            ax.annotate("Ø5 +0.05/0 through", (1.8, -1.8), (24, -44), fontsize=8, arrowprops=dict(arrowstyle="->", lw=0.6))
            ang = [math.radians(i) for i in range(148, 111, -1)]
            q = [(0.8 * R * math.cos(i), 0.8 * R * math.sin(i)) for i in ang]
            ax.plot(*zip(*q[:-3]), color="k", lw=1.1)
            ax.annotate("", q[-1], q[-7], arrowprops=dict(arrowstyle="-|>", lw=1.1, color="k"))
            ax.text(-0.60 * R, 0.40 * R, "rotation", fontsize=8, ha="center")
            for i, (r, tag) in enumerate(((44, "A"), (76.5, "B"))):
                ax.plot([-14, 14], [r, r], color="k", lw=0.6, ls=(0, (8, 2, 2, 2)))
                for sx in (-15.5, 15.5):
                    ax.text(sx, r, tag, fontsize=8.5, weight="bold", ha="center", va="center")
        elif v.startswith("SIDE"):
            ax.plot([cx, cx], [-R - 5, R + 5], **cl)
            _dim(ax, (a0, 0), (a1, 0), -R / 2 - 22, f"{a1 - a0:.1f}")
            _dim(ax, (-x0 - p["t_hub"], 7.5), (-x0, 7.5), 0, "")
            ax.annotate(f"hub {p['t_hub']}", (-x0 - p["t_hub"] / 2, -7.5), (-x0 + 9, -26), fontsize=8, ha="left",
                        arrowprops=dict(arrowstyle="->", lw=0.6))
            ax.text(a1 + 2, R + 1, "fwd", fontsize=7.5)
        ax.set_xlim(cx - W / 2 / kk, cx + W / 2 / kk)
        ax.set_ylim(cy - H / 2 / kk, cy + H / 2 / kk)
        ax.set_title(v + ("" if v == "ISO" else "   1:1.25"), fontsize=8, loc="left", color="0.25")
    # true-size sections of the upright blade, seen from the hub outward: forward is up
    up = s.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), 180)     # upright blade -> +z
    for (r, tag), x in zip(((44, "A-A"), (76.5, "B-B")), (0.64, 0.81)):
        ax = fig.add_axes((x, 0.52, 0.16, 0.13))
        ax.set_axis_off()
        face = cq.Workplane("XY", origin=(0, 0, r)).add(up).section(0).vals()
        for f in face:
            for e in f.Edges():
                ps = [e.positionAt(i / 60) for i in range(61)]
                if abs(ps[0].y) < 20:
                    ax.plot([-q.y for q in ps], [q.x + m.x_prop for q in ps], color="k", lw=0.9)
        W, H = 0.16 * A3[0] * 25.4, 0.13 * A3[1] * 25.4
        ax.set_xlim(-W / 4, W / 4)
        ax.set_ylim(-H / 4, H / 4)
        ch, be, tc = m.blade_station(r)
        ax.set_title(f"{tag}  radius {r:g}  2:1   chord {ch:.1f}, {math.degrees(be):.1f}°", fontsize=7.5, loc="left")
    rows = []
    for r in (16, 22, 30, 44, 55, 65, 76.5, 85, 92, 98):
        ch, be, tc = m.blade_station(r)
        rows.append([f"{r:g}", f"{r / R:.2f}", f"{ch:.1f}", f"{math.degrees(be):.1f}", f"{ch * tc:.2f}"])
    ax = fig.add_axes((0.64, 0.17, 0.33, 0.33))
    ax.set_axis_off()
    ax.set_title("BLADE STATIONS AS MODELLED   Clark Y section", fontsize=8, loc="left")
    tb = ax.table(rows, colLabels=["Radius", "r/R", "Chord", "Pitch angle °", "Thickness"], bbox=(0, 0, 1, .98), cellLoc="center")
    tb.auto_set_font_size(False)
    tb.set_fontsize(7.5)
    for c in tb.get_celld().values():
        c.set_linewidth(0.4)
    title_block(fig, "Propeller, 3-blade 8 x 6", number, "glass-filled nylon, bought: " + p["pn"], 1, f"{p['mass']} g", sheet, rev,
                ["BOUGHT PART. Reference drawing, not for manufacture.",
                 f"Diameter, bore, hub thickness {p['t_hub']} and 20 maximum chord are vendor data; the rest is estimated.",
                 f"Geometric pitch {p['pitch']} beyond radius 22; blade angle held at {p['beta_max_deg']:g} deg inboard.",
                 "Turns clockwise seen from aft and pushes the aircraft forward. Lettered face toward the motor.",
                 f"Hub forward face at station {x0:.1f}. M6 washer and nyloc nut, 2.5 N.m."])
    pdf.savefig(fig)
    plt.close(fig)


def _section(ax, shape, origin, normal, to2d, hatch=None, fc="w", lw=0.9):
    """Cut a solid with a plane and draw the filled, hatched outline."""
    from matplotlib.patches import PathPatch
    from matplotlib.path import Path as MPath

    from .cad import cq
    face = cq.Face.makePlane(160, 160, cq.Vector(*origin), cq.Vector(*normal))
    cutted = shape.intersect(face)
    for f in cutted.Faces():
        verts, codes = [], []
        for w in [f.outerWire()] + f.innerWires():
            pts = []
            for e in cq.Workplane(obj=w).edges().vals():
                m_ = 2 if e.geomType() == "LINE" else 24
                pts.append([to2d(e.positionAt(i / (m_ - 1))) for i in range(m_)])
            loop = pts.pop(0)
            while pts:                                   # chain edges end to end
                k = min(range(len(pts)), key=lambda i: min(
                    (loop[-1][0] - pts[i][j][0]) ** 2 + (loop[-1][1] - pts[i][j][1]) ** 2 for j in (0, -1)))
                nxt = pts.pop(k)
                if (loop[-1][0] - nxt[-1][0]) ** 2 + (loop[-1][1] - nxt[-1][1]) ** 2 < (
                        loop[-1][0] - nxt[0][0]) ** 2 + (loop[-1][1] - nxt[0][1]) ** 2:
                    nxt = nxt[::-1]
                loop += nxt[1:]
            verts += loop + [loop[0]]
            codes += [MPath.MOVETO] + [MPath.LINETO] * (len(loop) - 1) + [MPath.CLOSEPOLY]
        ax.add_patch(PathPatch(MPath(verts, codes), fc=fc, ec="k", lw=lw, hatch=hatch))


def vane_module_sheet(pdf, m, sheet, rev):
    """Sub-assembly section through one vane drive, linkage view, fits and parts."""
    import math

    from .cad import cq
    q = m.c["tail"]
    xv = q["x_vane_hinge"]
    P = {n: p.solid.val() for n, p in m.parts.items()}
    fig = plt.figure(figsize=A3)
    plt.rcParams["hatch.linewidth"] = 0.35
    # ---- A-A: plane through the shaft and the propeller axis, vane "T" (+z)
    ax = fig.add_axes((0.03, 0.17, 0.50, 0.77))
    ax.set_axis_off()
    k = 2.0
    W, H = 0.50 * A3[0] * 25.4 / k, 0.77 * A3[1] * 25.4 / k
    o = m.c["tail"]["x_servo"][0] - 583.8
    x_l = 571.0 + o
    ax.set_xlim(x_l, x_l + W)
    ax.set_ylim(-3, -3 + H)
    ax.set_title("SECTION A-A   2:1   forward is left, vane tip is up", fontsize=8.5, loc="left")

    def az(p):
        return (-p.x, p.z)
    st = {"centerbody": ("////", "#d7efec"), "vane_cartridge": ("\\\\\\\\", "#eadff7"), "J21_1_screw": (None, "#f0d48a"), "tail_fairing": ("\\\\\\\\", "#d7efec"), "duct": ("////", "#dfe5f3"),
          "servo_vane_T": (None, "#cfe3ee"), "vane_T": ("....", "#f7d4d1"), "vane_root_a_T": ("\\\\\\\\", "#eadff7"), "vane_root_b_T": ("\\\\\\\\", "#eadff7"),
          "vane_lever_T": ("////", "#e8ebee"), "bearing_T1": ("xxxx", "#ffffff"), "bearing_T2": ("xxxx", "#ffffff"),
          "vane_shaft_T": (None, "#b9bec4"), "servo_horn_T": ("////", "#e8ebee"), "servo_strap_T": ("////", "#e6dff5")}
    for n, (h, c) in st.items():
        _section(ax, P[n], (-600 - o, 0.0, 60), (0, 1, 0), az, h, c)
    # rod lies outside the plane: phantom
    y = q["r_servo_top"] + 4.4
    ax.plot([q["x_servo"][1] - 5.5, xv], [y, y], color="k", lw=1.4, ls=(0, (6, 2, 1, 2)))
    ax.plot([xv, xv], [10, 106], color="0.35", lw=0.6, ls=(0, (12, 3, 2, 3)))
    ax.plot([x_l, x_l + 84], [0, 0], color="0.35", lw=0.6, ls=(0, (12, 3, 2, 3)))
    ax.text(x_l + 1, 1, "propeller axis", fontsize=7)

    def bal(num_, xy, at):
        ax.annotate(str(num_), xy, at, fontsize=9, weight="bold", ha="center", va="center",
                    bbox=dict(boxstyle="circle,pad=0.28", fc="w", ec="k", lw=0.9),
                    arrowprops=dict(arrowstyle="-|>", lw=0.7, color="k"))
    xs = q["x_servo"][1] - 5.5
    ch = q["vane_chord"]
    bal(1, (xv + 20, 80), (xv + 38, 84))
    bal(2, (xv + 11, 45), (xv + 38, 58))
    bal(3, (xv - .5, 52.5), (xv - 17, 62))
    bal(4, (xv + 3.4, 36), (xv + 38, 40))
    bal(4, (xv + 3.4, 22.5), (xv + 38, 17))
    bal(5, (xv + 4, 29), (xv + 38, 29))
    bal(6, (590 + o, 20), (578 + o, 11.5))
    bal(7, (xs - 1.7, 31.6), (590.5 + o, 49))
    bal(8, (xs + 8, y), (599 + o, 55))
    bal(9, (592 + o, 29.8), (576 + o, 36))
    bal(10, (583.5 + o, 39.9), (574 + o, 49))
    bal(11, (610 + o, 21.5), (603 + o, 11.5))
    # dimensions
    _dim(ax, (xv, 101.5), (xv - ch / 4, 101.5), 5, f"{ch / 4:.0f}")
    _dim(ax, (xv, 101.5), (xv + 3 * ch / 4, 101.5), 5, f"{3 * ch / 4:.0f}")
    _dim(ax, (xs, 2.6), (xv, 2.6), 0.1, f"{xv - xs:.1f}")
    _dim(ax, (xv + 4.6, 20.5), (xv + 4.6, 38.0), 22, "17.5 over bearings", vertical=True)
    _dim(ax, (xv + 3 * ch / 4, 47.1), (xv + 3 * ch / 4, 101.5), 13, "54.4", vertical=True)

    # ---- B-B: looking inward along the shaft at the lever, with travel
    ax = fig.add_axes((0.545, 0.60, 0.43, 0.34))
    ax.set_axis_off()
    k2 = 2.5
    W, H = 0.43 * A3[0] * 25.4 / k2, 0.34 * A3[1] * 25.4 / k2
    ax.set_xlim(575 + o, 575 + o + W)
    ax.set_ylim(-17, -17 + H)
    ax.set_title("SECTION B-B at radius 31.6   2.5:1   linkage at 0 and ±20°, stops at ±25°", fontsize=8.5, loc="left")

    def bz(p):
        return (-p.x, p.y)
    for n in ("centerbody", "vane_cartridge", "vane_shaft_T", "vane_lever_T", "servo_horn_T", "servo_vane_T"):
        h, c = st[n]
        _section(ax, P[n], (-600 - o, 0.0, 31.6), (0, 0, 1), bz, h, c)
    for th in (-20, 20):
        for cx in (xs, xv):
            t = math.radians(th)
            a, b = (cx, 0), (cx - 11 * math.sin(t), -11 * math.cos(t))
            hw = q["lever_w"] / 2 if cx == xv else 1.8
            nx, ny = hw * math.cos(t), -hw * math.sin(t)
            ax.plot([a[0] + nx, b[0] + nx, b[0] - nx, a[0] - nx], [a[1] + ny, b[1] + ny, b[1] - ny, a[1] - ny],
                    color="0.3", lw=0.6, ls=(0, (5, 2)))
        d = 10 * math.sin(math.radians(th))
        yy = -10 * math.cos(math.radians(th))
        ax.plot([xs - d, xv - d], [yy, yy], color="0.3", lw=0.7, ls=(0, (5, 2)))
    ax.plot([xs, xv], [-10, -10], color="k", lw=1.6)
    _dim(ax, (xs, 0), (xv, 0), 9.5, f"{xv - xs:.1f}")
    ax.annotate("", (xv + 9.2, 0), (xv + 9.2, -10), arrowprops=dict(arrowstyle="<->", lw=0.6))
    ax.text(xv + 10, -5, "10", fontsize=7.5, va="center")
    ax.annotate("hard stop", (xv + 5.6, -6.2), (xv + 13, -13), fontsize=8, arrowprops=dict(arrowstyle="->", lw=0.6))

    # ---- parts and fits
    rows = [["1", "Jet vane", "1.5 CFRP sheet 0/90", f"{ch:.0f} x 54.4, nose elliptical, tail 0.5"],
            ["2", "Vane root clamp", "PETG print, 2 halves", "flats lock shaft; 4x M2x12, 0.05 N·m"],
            ["3", "Shaft", "ground pin 4 h6 x 34.8", "2 flats 0.6 at the vane; round at the lever"],
            ["4", "Bearing 684ZZ, 2 off", "4 x 9 x 4", "seat 9.05 +0.02/0 reamed, retaining compound"],
            ["5", "Lever", "Al 6061 turned", "bore 4 H7; M3x3 sets neutral, 0.6 N·m"],
            ["6", "Servo EMAX ES3352", "23.2 x 9.2 x 24", "pocket +0.1; measure one first"],
            ["7", "Servo arm", "supplied, r 10", "drill 1.52"],
            ["8", "Pushrod", "1.5 spring wire", "90° ends in 1.52 holes, snap keepers"],
            ["9", "Servo strap", "PETG", "2x M2x10 in inserts, 0.05 N·m"],
            ["10", "Centerbody", "PETG, one print", "wall 1.4; open slots 7.6 for the shafts"],
            ["11", "Drive cartridge", "PETG, one print", "slides in from aft; 4x M3x12, 0.20 N·m"]]
    ax = fig.add_axes((0.545, 0.165, 0.43, 0.42))
    ax.set_axis_off()
    tb = ax.table(rows, colLabels=["#", "Part", "Stock", "Fit and tightening"], bbox=(0, 0, 1, 1), cellLoc="left",
                  colWidths=[.05, .25, .26, .44])
    tb.auto_set_font_size(False)
    tb.set_fontsize(7.4)
    for c in tb.get_celld().values():
        c.set_linewidth(0.4)
    del cq
    title_block(fig, "Vane drive, sub-assembly", "TS-A10", "see table", "4 drives in one centerbody",
                "see BOM", sheet, rev,
                ["Shaft end play 0.05 to 0.10: face the d5.4 bosses of item 5 to suit. They touch the inner rings only.",
                 "Zero each vane with the set screw in item 5, servo at neutral. Medium threadlocker on every set screw.",
                 "Controller limit ±20°. Printed columns stop the lever at ±25° if the controller fails.",
                 "Rod, shown phantom in A-A, lies 10 outside the section plane."])
    pdf.savefig(fig)
    plt.close(fig)


def assembly_sheet(pdf, compound, title, number, dims_note, sheet, rev, mass):
    fig = plt.figure(figsize=A3)
    slots = {"TOP (from above)": (0.04, 0.17, 0.55, 0.78), "SIDE (from right)": (0.60, 0.56, 0.37, 0.38),
             "AFT (looking forward)": (0.60, 0.17, 0.37, 0.36)}
    for v, rect in slots.items():
        n, xd = VIEWS[v]
        ax = fig.add_axes(rect)
        ax.set_axis_off()
        vis, _ = project(compound, n, xd, hidden=False)
        for ln in vis:
            ax.plot(*zip(*ln), color="k", lw=0.4)
        pts = [p for ln in vis for p in ln]
        x0, x1 = min(p[0] for p in pts), max(p[0] for p in pts)
        y0, y1 = min(p[1] for p in pts), max(p[1] for p in pts)
        W, H = rect[2] * A3[0] * 25.4, rect[3] * A3[1] * 25.4
        k = min(W / (x1 - x0), H / (y1 - y0)) * .82
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        _dim(ax, (x0, y0), (x1, y0), -8 / k, f"{x1 - x0:.0f}")
        _dim(ax, (x0, y0), (x0, y1), -8 / k, f"{y1 - y0:.0f}", vertical=True)
        ax.set_xlim(cx - W / 2 / k, cx + W / 2 / k)
        ax.set_ylim(cy - H / 2 / k, cy + H / 2 / k)
        ax.set_title(v, fontsize=8, loc="left", color="0.25")
    title_block(fig, title, number, "see BOM", 1, mass, sheet, rev, dims_note)
    pdf.savefig(fig)
    plt.close(fig)
