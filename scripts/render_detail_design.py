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
from conceptual_design.detail.analysis import aileron_group  # noqa: E402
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
    root, plate, joint, tip = 100, 45, 250, 330                     # how far each group slides out
    up = 60
    st = {"J12_1_screw": (0, plate, -45), "J12_1_insert": (0, plate, 0), "wing_root_R": (0, plate, 0), "longeron_R": (0, 0, 0), "spar": (0, 0, 0), "wing_pin": (0, 0, 0),
          "saddle_spar_R": (0, 0, 38), "saddle_pin_R": (0, 0, 38), "wing_R_inner": (0, root, 0),
          "wing_joint_rod_R": (0, (root + joint) / 2, 0), "wing_R_outer": (0, joint, 0), "wing_tip_R": (0, tip, 0),
          "servo_aileron_R": (0, joint, up), "servo_arm_aileron_R": (0, joint, up), "servo_arm_screw_R": (0, joint, up),
          "aileron_coupler_R": (0, joint, up), "J36_R_insert": (0, joint, up), "J36_R_setscrew": (0, joint, up + 14),
          "servo_cover_R": (0, joint, up + 45), "aileron_shaft_R": (-128, joint, 0), "aileron_hinge_R": (-28, joint, 0),
          "aileron_liner_R": (-160, joint, 0), "aileron_R": (-185, joint, 0), "hinge_pin_R": (-150, joint + 75, 0), "J37_R_setscrew": (-150, joint + 90, 0)}
    for n in m.parts:
        c = m.parts[n].solid.val().Center()
        if c.y > 0 and n.startswith("J35_"):
            st[n] = (-14, joint, up)
        if c.y > 0 and n.startswith("J24_"):
            st[n] = (0, joint, up + 68) if n.endswith("screw") else (0, joint, 18)
    for k in (1, 2):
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
    view = dict(focus=(-m.x_le - 105, 415, 15), direction=(-.66, -.21, .73), up=(0, 0, 1), scale=264.5)
    shot(acts, fn, *view.values(), (2400, 1150))
    at = lambda n, *d: P[n] + (d or (0, 0, 0))  # noqa: E731
    label(fn, [
        ("Saddles, already on the frame\n(4 x M3x25 and nuts)", (1990, 190), at("saddle_spar_R")),
        ("2  Inner panel", (1490, 340), at("wing_R_inner", 40, 0, 10)),
        ("2  Outer panel", (960, 150), at("wing_R_outer", 60, -60, 10)),
        ("2  Joint rod, 4 mm,\n    glued in both panels", (960, 960), at("wing_joint_rod_R")),
        ("4  Hinge beam,\n    glued in", (680, 920), at("aileron_hinge_R", 0, -25, 0)),
        ("5  Tip cap, glued\n    after the wire is in", (30, 110), at("wing_tip_R")),
        ("6  Servo with arm\n    and coupler", (330, 110), at("servo_aileron_R", 0, 0, 5)),
        ("7  Drive shaft,\n    one 30 deg bend", (600, 1060), at("aileron_shaft_R", 0, 0, 0)),
        ("4  Brass slot liner", (470, 1170), at("aileron_liner_R")),
        ("7  Aileron", (250, 1170), at("aileron_R")),
        ("7  Hinge pin and\n    end screw", (30, 960), at("hinge_pin_R")),
        ("8  Cover, 4 x M2x6", (640, 110), at("servo_cover_R", 0, -8, 0)),
        ("9  Spar, one 1 m carbon\n    tube for both halves", (1130, 230), (P["spar"][0], 470, P["spar"][2])),
        ("9  Rear pin, 4 mm", (2110, 1070), at("wing_pin", 0, -45, 0)),
        ("2  Root plate with\n    retention tab, glued", (1290, 1070), (-m.x_tab - 30, 55 + plate, 8)),
        ("10  Retention screw M3x16,\n      through the longeron\n      into the tab", (1640, 1110), at("J12_1_screw")),
        ("Longeron (fuselage)", (2130, 540), at("longeron_R", 72, 0, 0)),
    ], **view, title="Right wing, exploded and upside down. Numbers are the steps in the assembly guide.", band=130)


def wing_root(m, fn):
    """Root plate and retention tab: from the fuselage side, and in place on the longeron."""
    names = [n for n in m.parts if n.startswith(("wing_R_inner", "wing_root_R", "J12_1_insert"))]
    fuse = [n for n in m.parts if n.startswith(("longeron_R", "spar", "wing_pin", "saddle_spar_R", "saddle_pin_R", "J12_1", "J13", "J14", "crossbeam_3"))]
    fuse = [n for n in fuse if m.parts[n].solid.val().Center().y > -1]
    keep = box(m.x_le - 5, m.x_le + 190, -20, 130, -40, 60)
    below = box(m.x_le - 5, m.x_le + 190, 40, 140, 13.2, 60)
    ims = []
    for group, cut, d, up, c, sc in ((names, None, (.25, -.75, .5), (0, 0, 1), (-m.x_le - 95, 60, 9), 62),
                                     (names + fuse, below, (-.5, -.15, .85), (0, 0, 1), (-m.x_le - 92, 50, 6), 50)):
        acts = []
        for n in dict.fromkeys(group):
            s = m.parts[n].solid.intersect(keep)
            if cut is not None and n.startswith("wing_R"):
                s = s.cut(cut)
            acts.append(actor(s.val(), color_of(n, m.parts[n].kind)))
        shot(acts, fn, c, d, up, sc, (1200, 900))
        ims.append(Image.open(fn).convert("RGB"))
    out = Image.new("RGB", (2400, 1000), "white")
    pen = ImageDraw.Draw(out)
    for i, (im, t) in enumerate(zip(ims, ("Right wing root from the fuselage, upside down", "On the longeron, seen from below, lower skin cut"))):
        out.paste(im, (1200 * i, 100))
        pen.text((1200 * i + 30, 25), t, font=ImageFont.load_default(36), fill="black")
    out.save(fn)


def _drive(m):
    loose = ("servo_aileron_R", "servo_arm_aileron_R", "servo_arm_screw_R", "aileron_", "hinge_pin_R", "J36_R", "J37_R", "J35_")
    return [n for n in m.parts if n.startswith(loose) and m.parts[n].solid.val().Center().y > 0]


def aileron_drive(m, fn):
    """The drive in place, wing seen from below with the lower skin cut away."""
    low = box(m.x_le - 5, m.x_le + 200, 400, 560, 10.8, 60)
    acts = [actor(m.parts[n].solid.val(), color_of(n, m.parts[n].kind)) for n in _drive(m)]
    acts += [actor(m.parts[n].solid.cut(low).val(), (.75, .85, .97)) for n in ("wing_R_outer", "wing_tip_R")]
    view = dict(focus=(-(m.x_le + 124), 487, 12), direction=(-.45, -.35, .9), up=(1, 0, 0), scale=66)
    shot(acts, fn, *view.values(), (1900, 1300))
    P = {n: np.array(m.parts[n].solid.val().BoundingBox().center.toTuple()) for n in _drive(m)}
    k = m.ail_kin
    label(fn, [
        ("Servo in its pocket", (1350, 180), P["servo_aileron_R"] + (0, -6, 6)),
        ("Coupler: holds the servo arm\nwith two M2 screws", (1450, 500), P["aileron_coupler_R"] + (0, -5, 3)),
        ("Set screw on a flat\nof the shaft", (40, 560), P["J36_R_setscrew"] + (0, 0, 3)),
        ("2 mm steel shaft,\ninside the wing", (1450, 800), P["aileron_shaft_R"] + (6, -2, 0)),
        ("Hinge beam, glued between\nthe skins: three lugs and\na hood over the shaft", (1400, 1130), P["aileron_hinge_R"] + (2, -22, 3)),
        ("One 2 mm steel pin runs\nthrough all lugs", (1400, 1000), (-k["xh"], 485.6, k["zh"] + 1)),
        ("Bent end of the shaft is\nhidden inside the aileron", (1130, 1290), (-k["xh"] - 4, k["y"] + 2.5, k["zh"] + 2.5)),
        ("Aileron, one solid print", (330, 1370), P["aileron_R"] + (-4, 5, 0)),
    ], **view, title="Aileron drive from below, lower skin cut away. Nothing leaves the wing.", band=100)


def aileron_hinge(m, fn):
    """The closed hinge seen from above, and cut through the slot at three angles."""
    k, ims = m.ail_kin, []
    see = [n for n in m.parts if n.startswith(("wing_R_outer", "wing_tip_R", "aileron_")) and "_L" not in n]
    shot([actor(m.parts[n].solid.val(), color_of(n, m.parts[n].kind)) for n in see], fn,
         (-k["xh"] - 2, 494, k["zh"]), (-.55, -.5, -.67), (0, 0, -1), 26, (2400, 760))
    ims.append(Image.open(fn).convert("RGB"))
    half = box(k["xh"] - 30, k["xh"] + 40, k["y"] + .2, k["y"] + 30, -40, 60).val()
    for th in (-20, 0, 20):
        mv = aileron_group(m, "R", th)
        acts = [actor((mv.get(n) or m.parts[n].solid.val()).intersect(half), color_of(n, m.parts[n].kind)) for n in see]
        shot(acts, fn, (-k["xh"] - 4, k["y"], k["zh"] + 1), (0, -1, 0), (0, 0, -1), 9, (800, 520))
        ims.append(Image.open(fn).convert("RGB"))
    out = Image.new("RGB", (2400, 1480), "white")
    pen = ImageDraw.Draw(out)
    out.paste(ims[0], (0, 90))
    pen.text((30, 20), "Aileron hinge from above: gap closed, shaft covered", font=ImageFont.load_default(38), fill="black")
    for i, t in enumerate(("Aileron 20 deg up", "Neutral", "Aileron 20 deg down")):
        out.paste(ims[i + 1], (800 * i, 950))
        pen.text((800 * i + 40, 890), t + (" (cut through the shaft)" if not i else ""), font=ImageFont.load_default(30), fill="black")
    out.save(fn)


def aileron_motion(m, fn):
    """Three positions side by side: the shaft turns, its bent end tips the aileron."""
    k, ims = m.ail_kin, []
    for th in (-20, 0, 20):
        mv = aileron_group(m, "R", th)
        acts = []
        clip = box(k["xh"] - 90, k["xh"] + 40, 440, k["y"] + 2.6, -40, 60)
        for n in _drive(m):
            s = mv.get(n) or m.parts[n].solid.val()
            if n in ("aileron_R", "aileron_liner_R", "aileron_hinge_R"):
                s = s.intersect(clip.val())
            acts.append(actor(s, color_of(n, m.parts[n].kind)))
        shot(acts, fn, (-(k["xh"] - 30), 470, 12), (-.55, .75, -.38), (0, 0, -1), 34, (800, 640))
        ims.append(Image.open(fn).convert("RGB"))
    out = Image.new("RGB", (2400, 800), "white")
    pen = ImageDraw.Draw(out)
    pen.text((30, 20), "Aileron cut open to show the slot, which is closed on the real part. The bent end tips the aileron.", font=ImageFont.load_default(38), fill="black")
    for i, (im, t) in enumerate(zip(ims, ("Shaft turned 39 deg: aileron 20 deg up", "Neutral", "Shaft turned 39 deg back: aileron 20 deg down"))):
        out.paste(im, (800 * i, 150))
        pen.text((800 * i + 40, 100), t, font=ImageFont.load_default(28), fill="black")
    out.save(fn)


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
    wingish = ("wing", "spar", "servo_a", "servo_c", "aileron", "hinge", "J12", "J24", "J35", "J36", "J37")
    shot(A(lambda n: True), out / "overview.png", (-380, 0, 0), (-.35, .75, -.55), (1, 0, 0), 440, (1300, 1100))
    shot(A(lambda n: not n.startswith(("lid", "J06"))), out / "interior.png", (-310, 0, 0), (0, .35, -1), (0, -1, 0), 165, (1600, 760))
    shot(A(lambda n: not n.startswith(wingish + ("lid", "shell"))
           and -m.parts[n].solid.val().Center().x > 440, shells, None, right),
         out / "tail-section.png", (-614, 0, 0), (.12, 1, -.22), (0, 0, -1), 130, (1500, 1000))

    def offs(n):
        x = z = 0
        if n.startswith(("lid", "J06")):
            z = -130
        elif n.startswith(("shell", "J01", "J07", "J38", "esc", "arming")):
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
        if n.startswith(("wing_R", "wing_root_R", "wing_tip_R", "aileron_R", "aileron_hinge_R")):
            acts += [actor(p.solid.cut(below).val(), color_of(n, p.kind)), actor(p.solid.intersect(face).val(), (.9, .4, .05))]
        elif n.startswith(("spar", "wing_pin", "wing_joint_rod_R", "servo_aileron_R", "servo_arm_aileron_R", "aileron_shaft_R", "aileron_coupler_R")):
            acts.append(actor(p.solid.val(), color_of(n, p.kind)))
    shot(acts, out / "wing-inside.png", (-m.x_le - 88, 285, 10), (0, -.0001, 1), (1, 0, 0), 108, (2000, 800))

    wing_exploded(m, out / "wing-exploded.png")

    # propeller alone, vane drive, aileron drive
    shot(A(lambda n: n.startswith(("propeller", "prop_"))), out / "propeller.png", (-m.x_prop, 0, 0), (-1, .35, -.3), (0, 0, -1), 108, (1000, 1000))
    module(m, A, out)
    aileron_drive(m, out / "aileron-drive.png")
    aileron_motion(m, out / "aileron-motion.png")
    aileron_hinge(m, out / "aileron-hinge.png")
    wing_root(m, out / "wing-root.png")


if __name__ == "__main__":
    main()
