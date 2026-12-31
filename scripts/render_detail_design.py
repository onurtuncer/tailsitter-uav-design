#!/usr/bin/env python3
"""Render the figures of docs/detail-design/img from the solid model (VTK, off screen)."""
import json
import sys
from pathlib import Path

import numpy as np
import vtk
import yaml
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from conceptual_design.detail.cad import DetailModel, box  # noqa: E402
from conceptual_design.detail.colors import color_of  # noqa: E402


def actor(shape, col, shift=(0, 0, 0)):
    v, t = shape.tessellate(0.08, 0.15)
    pts, cells = vtk.vtkPoints(), vtk.vtkCellArray()
    for p in v:
        pts.InsertNextPoint(p.x + shift[0], p.y + shift[1], p.z + shift[2])
    for tri in t:
        cells.InsertNextCell(3, tri)
    pd = vtk.vtkPolyData()
    pd.SetPoints(pts)
    pd.SetPolys(cells)
    clean = vtk.vtkCleanPolyData()
    clean.SetInputData(pd)
    clean.SetTolerance(1e-6)
    n = vtk.vtkPolyDataNormals()
    n.SetInputConnection(clean.GetOutputPort())
    n.SetFeatureAngle(35)
    mp = vtk.vtkPolyDataMapper()
    mp.SetInputConnection(n.GetOutputPort())
    mp.ScalarVisibilityOff()
    a = vtk.vtkActor()
    a.SetMapper(mp)
    pr = a.GetProperty()
    pr.SetColor(col)
    pr.SetAmbient(0.35)
    pr.SetDiffuse(0.7)
    pr.SetSpecular(0.12)
    return a


def shot(actors, fn, focus, direction, up, scale, size):
    r = vtk.vtkRenderer()
    r.SetBackground(1, 1, 1)
    for a in actors:
        r.AddActor(a)
    w = vtk.vtkRenderWindow()
    w.SetOffScreenRendering(1)
    w.SetMultiSamples(8)
    w.SetSize(*size)
    w.AddRenderer(r)
    c = r.GetActiveCamera()
    c.ParallelProjectionOn()
    c.SetFocalPoint(*focus)
    c.SetPosition(*[f + 2000 * d for f, d in zip(focus, direction)])
    c.SetViewUp(*up)
    c.SetParallelScale(scale)
    r.ResetCameraClippingRange()
    w.Render()
    f = vtk.vtkWindowToImageFilter()
    f.SetInput(w)
    f.ReadFrontBufferOff()
    f.Update()
    p = vtk.vtkPNGWriter()
    p.SetFileName(str(fn))
    p.SetInputConnection(f.GetOutputPort())
    p.Write()


def module(m, A, out):
    """The vane module on its own: complete, cut open, exploded, and one drive close up."""
    cart = ("vane", "servo_vane", "servo_strap", "servo_horn", "bearing", "J22", "J23", "J26")
    group = cart + ("centerbody", "tail_fairing", "J21")
    is_in = lambda n: n.startswith(group)  # noqa: E731
    shot(A(is_in), out / "vane-module.png", (-651, 0, 0), (-1, .62, -.55), (0, 0, -1), 112, (1300, 1100))
    quarter = box(539, 739, 0, 200, -200, 0)
    shot(A(is_in, {"centerbody", "tail_fairing", "vane_cartridge"}, None, quarter), out / "vane-module-cut.png",
         (-647, 12, -22), (-.35, 1, -.62), (0, 0, -1), 62, (1400, 1100))

    def offs(n):
        if n.startswith("tail_fairing"):
            return -150, 0, 0
        if n.startswith("J21"):
            return (-185 if n.endswith("screw") else 0), 0, 0
        return (-75 if n.startswith(cart) else 0), 0, 0
    shot(A(is_in, (), offs), out / "vane-module-exploded.png", (-729, 0, 0), (-.55, 1, -.5), (0, 0, -1), 130, (1900, 1050))

    # one drive pulled apart along its own shaft
    def one(n):
        if not n.startswith(cart) or n == "vane_cartridge":
            return False
        c = m.parts[n].solid.val().Center()
        return c.z < -10 and abs(c.y) < 13
    z = {"vane_B": -62, "vane_root": -48, "J23": -48, "vane_shaft_B": -24, "bearing_B2": -13,
         "vane_lever_B": 0, "J26_B1": 0, "bearing_B1": 13, "servo_strap_B": -22, "J22": -36, "servo_horn_B": -12,
         "vane_pushrod_B": -16, "servo_vane_B": 0}

    def pull(n):
        for key, v in z.items():
            if n.startswith(key):
                dy = 9 * (1 if m.parts[n].solid.val().Center().y > 0 else -1) if n.startswith("vane_root") else 0
                if n.startswith("J23"):
                    dy = 16 if n.endswith("nut") == (m.parts[n].solid.val().Center().y > 0) else 0
                return 0, dy, v
        return 0, 0, 0
    shot(A(one, (), pull), out / "vane-drive.png", (-654, 0, -88), (-.35, 1, -.25), (0, 0, -1), 88, (1000, 1300))


def label(fn, notes, focus, direction, up, scale, title="", band=0):
    """Write notes on a picture made by shot(): (text, xy of the text, model point it refers to)."""
    im = Image.open(fn).convert("RGB")
    w, h = im.size
    d = -np.array(direction, float) / np.linalg.norm(direction)
    right = np.cross(d, up) / np.linalg.norm(np.cross(d, up))
    top = np.cross(right, d)
    out = Image.new("RGB", (w, h + band), "white")
    out.paste(im, (0, band))
    pen = ImageDraw.Draw(out)
    font, bold = ImageFont.load_default(26), ImageFont.load_default(38)
    pen.text((30, 20), title, font=bold, fill="black")
    for text, (x, y), p in notes:
        q = np.array(p, float) - np.array(focus)
        px, py = w / 2 + q @ right * h / 2 / scale, band + h / 2 - q @ top * h / 2 / scale
        x0, y0, x1, y1 = pen.multiline_textbbox((x, y), text, font=font)
        start = (min(max(px, x0 + 8), x1 - 8), y1 + 6 if py > y1 else y0 - 6)
        pen.line([start, (px, py)], fill=(190, 0, 0), width=3)
        pen.ellipse([px - 6, py - 6, px + 6, py + 6], fill=(190, 0, 0))
        pen.multiline_text((x, y), text, font=font, fill="black")
    out.save(fn)


def wing_exploded(m, fn):
    """Right wing pulled apart along the span, seen upside down because the servo goes in from below."""
    root, joint, tip = 100, 250, 330                     # how far each group slides out
    st = {"J12_1_screw": (0, root, -45), "J12_1_nut": (0, root, 28), "longeron_R": (0, 0, 0), "spar": (0, 0, 0), "wing_pin": (0, 0, 0),
          "saddle_spar_R": (0, 0, 38), "saddle_pin_R": (0, 0, 38), "wing_R_inner": (0, root, 0),
          "wing_joint_rod_R": (0, (root + joint) / 2, 0), "wing_R_outer": (0, joint, 0), "wing_tip_R": (0, tip, 0),
          "servo_aileron_R": (0, joint, 55), "servo_arm_aileron_R": (0, joint + 28, 55), "servo_cover_R": (0, joint, 95),
          "aileron_pushrod_R": (0, joint, 42), "aileron_keeper_R1": (0, joint + 22, 42), "aileron_keeper_R2": (0, joint + 22, 42),
          "aileron_R": (-75, joint, 0), "aileron_horn_R": (-75, joint, 24)}
    for k in (1, 2):
        st |= {f"hinge_wing_R{k}": (-22, joint, 0), f"hinge_pin_R{k}": (-34, joint, 14), f"hinge_aileron_R{k}": (-46, joint, 0),
               f"J24_{k}_screw": (0, joint, 118), f"J24_{k}_insert": (0, joint, 30)}
        for j in ("J13", "J14"):
            st |= {f"{j}_{k}_screw": (0, 0, -45), f"{j}_{k}_nut": (0, 0, 62)}
    keep = box(m.x_le - 5, m.x_le + 185, -30, 600, -60, 60)
    P, acts = {}, []
    for n, off in st.items():
        s = m.parts[n].solid
        if n in ("longeron_R", "spar", "wing_pin"):
            s = s.intersect(keep)
        c = s.val().BoundingBox().center
        P[n] = np.array([c.x, c.y, c.z]) + off
        acts.append(actor(s.val(), color_of(n, m.parts[n].kind), off))
    view = dict(focus=(-m.x_le - 105, 415, 15), direction=(-.66, -.21, .73), up=(0, 0, 1), scale=230)
    shot(acts, fn, *view.values(), (2400, 1000))
    at = lambda n, *d: P[n] + (d or (0, 0, 0))  # noqa: E731
    label(fn, [
        ("Saddles, already on the frame\n(4 x M3x25 and nuts)", (1990, 190), at("saddle_spar_R")),
        ("2  Inner panel", (1490, 340), at("wing_R_inner", 40, 0, 10)),
        ("2  Outer panel", (880, 150), at("wing_R_outer", 60, -40, 10)),
        ("2  Joint rod, 4 mm,\n    glued in both panels", (960, 860), at("wing_joint_rod_R")),
        ("4  Tip cap, glued\n    after the wire is in", (30, 110), at("wing_tip_R")),
        ("5  Aileron", (110, 920), at("aileron_R", 0, 10, 0)),
        ("5  Two pin hinges,\n    glued", (60, 690), at("hinge_wing_R2")),
        ("6  Horn", (420, 920), at("aileron_horn_R")),
        ("6  Push-rod and\n    two keepers", (640, 860), at("aileron_pushrod_R", -28, 0, 0)),
        ("6  Arm and servo", (360, 110), at("servo_aileron_R", 0, 0, 5)),
        ("6  Cover, 2 x M2x6", (610, 110), at("servo_cover_R", 0, -8, 0)),
        ("7  Spar, one 1 m carbon\n    tube for both halves", (1130, 230), (P["spar"][0], 470, P["spar"][2])),
        ("7  Rear pin, 4 mm", (2110, 1000), at("wing_pin", 0, -45, 0)),
        ("8  Retention tab", (1310, 1000), (-m.x_tab, 44.5 + root, 8)),
        ("8  Retention screw\n    M3x25 and nut, through\n    tab and longeron", (1640, 1040), at("J12_1_screw")),
        ("Longeron (fuselage)", (2130, 540), at("longeron_R", 72, 0, 0)),
    ], **view, title="Right wing, exploded and upside down. Numbers are the steps in the assembly guide.", band=130)


def main():
    cfg = yaml.safe_load((ROOT / "config/detail_design.yaml").read_text())
    x_le = json.loads((ROOT / "out/detail/summary.json").read_text())["wing_LE_station"]
    m = DetailModel(cfg, x_le)
    out = ROOT / "docs/detail-design/img"
    out.mkdir(parents=True, exist_ok=True)

    def A(keep, halve=(), offs=None, cutter=None):
        acts = []
        for n, p in m.parts.items():
            if keep(n):
                s = p.solid.cut(cutter, clean=False).val() if n in halve else p.solid.val()
                acts.append(actor(s, color_of(n, p.kind), offs(n) if offs else (0, 0, 0)))
        return acts

    right = box(-10, 800, 0, 300, -200, 200)
    shells = {n for n, p in m.parts.items() if p.kind == "print"} | {"motor_plate", "longeron_R"}
    wingish = ("wing", "spar", "servo_a", "servo_c", "aileron", "hinge", "J12", "J24")
    shot(A(lambda n: True), out / "overview.png", (-380, 0, 0), (-.35, .75, -.55), (1, 0, 0), 440, (1300, 1100))
    shot(A(lambda n: not n.startswith(("lid", "J06"))), out / "interior.png", (-310, 0, 0), (0, .35, -1), (0, -1, 0), 165, (1600, 760))
    shot(A(lambda n: not n.startswith(wingish + ("lid", "shell"))
           and -m.parts[n].solid.val().Center().x > 440, shells, None, right),
         out / "tail-section.png", (-614, 0, 0), (.12, 1, -.22), (0, 0, -1), 130, (1500, 1000))

    def offs(n):
        x = z = 0
        if n.startswith(("lid", "J06")):
            z = -130
        elif n.startswith(("shell", "J01", "J07", "esc")):
            z = 130
        if n.startswith(("nose", "camera", "J27", "J29", "J30", "J31", "J32", "J33", "computer", "tilt", "servo_camera", "servo_arm_camera")):
            x = 110
        elif n.startswith(("duct", "leg", "foot", "J17", "J18", "J19")):
            x = -200
        elif n.startswith("prop"):
            x = -90
        elif n.startswith(("motor", "J15", "J16")):
            x = -50
        elif n.startswith(("centerbody", "stator", "servo_", "vane", "bearing", "J20", "J22", "J23", "J26")):
            x = -370
        elif n.startswith(("tail_fair", "J21")):
            x = -450
        if n in ("battery", "gps", "gps_bridge", "flight_controller"):
            z = -65
        return x, 0, z
    shot(A(lambda n: not n.startswith(wingish), (), offs), out / "exploded.png",
         (-550, 0, 0), (-.35, .9, -.45), (0, 0, -1), 345, (2000, 1000))

    # wing with the lower skin off; cut walls in orange
    below = box(m.x_le - 5, m.x_le + 200, 38, 540, 10.5, 60)
    face = box(m.x_le - 5, m.x_le + 200, 38, 540, 10.3, 10.5)
    acts = []
    for n, p in m.parts.items():
        if n.startswith(("wing_R", "wing_tip_R", "aileron_R")):
            acts += [actor(p.solid.cut(below).val(), color_of(n, p.kind)), actor(p.solid.intersect(face).val(), (.9, .4, .05))]
        elif n.startswith(("spar", "wing_pin", "wing_joint_rod_R", "servo_aileron_R", "servo_arm_aileron_R", "aileron_pushrod_R")):
            acts.append(actor(p.solid.val(), color_of(n, p.kind)))
    shot(acts, out / "wing-inside.png", (-m.x_le - 88, 285, 10), (0, -.0001, 1), (1, 0, 0), 108, (2000, 800))

    wing_exploded(m, out / "wing-exploded.png")

    # propeller alone, vane drive, aileron drive
    shot(A(lambda n: n.startswith(("propeller", "prop_"))), out / "propeller.png", (-m.x_prop, 0, 0), (-1, .35, -.3), (0, 0, -1), 108, (1000, 1000))
    module(m, A, out)
    k = m.ail_kin
    ail = ("aileron_R", "aileron_horn_R", "aileron_pushrod_R", "servo_aileron_R", "servo_arm_aileron_R", "hinge_wing_R",
           "hinge_aileron_R", "hinge_pin_R", "wing_R_outer")
    yc = cfg["wing"]["span"] / 2 - cfg["wing"]["aileron_span"] / 2 - 15
    clip = box(k["xa"] - 40, k["xh"] + 40, yc - 60, yc + 70, -40, 60)
    acts = [actor(m.parts[n].solid.intersect(clip).val(), color_of(n, m.parts[n].kind))
            for n in m.parts if n.startswith(ail)]
    shot(acts, out / "aileron-drive.png", (-(k["xa"] + k["xh"]) / 2 - 8, yc + 3, 12), (-.45, .3, 1), (1, 0, 0), 72, (1200, 1000))


if __name__ == "__main__":
    main()
