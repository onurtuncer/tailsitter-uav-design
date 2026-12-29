#!/usr/bin/env python3
"""Render the figures of docs/detail-design/img from the solid model (VTK, off screen)."""
import json
import sys
from pathlib import Path

import vtk
import yaml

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
                s = p.solid.cut(cutter).val() if n in halve else p.solid.val()
                acts.append(actor(s, color_of(n, p.kind), offs(n) if offs else (0, 0, 0)))
        return acts

    right = box(-10, 800, 0, 300, -200, 200)
    shells = {n for n, p in m.parts.items() if p.kind == "print"} | {"motor_plate", "longeron_R"}
    wingish = ("wing", "spar", "servo_a", "servo_c", "aileron", "hinge", "J12", "J24")
    shot(A(lambda n: True), out / "overview.png", (-345, 0, 0), (-.35, .75, -.55), (1, 0, 0), 440, (1300, 1100))
    shot(A(lambda n: not n.startswith(("lid", "J06"))), out / "interior.png", (-290, 0, 0), (0, .35, -1), (0, -1, 0), 165, (1600, 760))
    shot(A(lambda n: not n.startswith(wingish + ("lid", "shell"))
           and -m.parts[n].solid.val().Center().x > 400, shells, None, right),
         out / "tail-section.png", (-575, 0, 0), (.12, 1, -.22), (0, 0, -1), 130, (1500, 1000))

    def offs(n):
        x = z = 0
        if n.startswith(("lid", "J06")):
            z = -130
        elif n.startswith(("shell", "J01", "J05", "J07", "esc")):
            z = 130
        if n.startswith("payload_env"):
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
         (-520, 0, 0), (-.35, .9, -.45), (0, 0, -1), 330, (2000, 1000))

    # propeller alone, vane drive, aileron drive
    shot(A(lambda n: n.startswith(("propeller", "prop_"))), out / "propeller.png", (-m.x_prop, 0, 0), (-1, .35, -.3), (0, 0, -1), 108, (1000, 1000))
    vane = ("vane", "servo_vane_T", "servo_horn_T", "servo_strap_T", "bearing_T", "J26_T", "J23")
    cut = box(-10, 800, -300, -3.0, -200, 200)
    shot(A(lambda n: (n.startswith(vane) and not n.endswith(("_B", "_L", "_R")) and m.parts[n].solid.val().Center().z > 10
                      and abs(m.parts[n].solid.val().Center().y) < 14) or n == "centerbody", ("centerbody",), None, cut),
         out / "vane-drive.png", (-606, 0, 55), (.25, -1, -.35), (0, 0, -1), 52, (1200, 1000))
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
