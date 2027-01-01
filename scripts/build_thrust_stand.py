#!/usr/bin/env python3
"""
Build the thrust stand (ADR-0037): checks, parts list, drawings, print files,
pictures and docs/detail-design/reference-thrust-stand.md.

    python scripts/build_thrust_stand.py [--no-drawings] [--no-pictures]

Needs the `cad` extra (CadQuery; Python 3.12).  Pictures need a display or xvfb-run.
"""
import argparse
import csv
import json
import re
import sys
from collections import OrderedDict
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "src"), str(ROOT / "scripts")]
import cadquery as cq  # noqa: E402

from conceptual_design.detail import printing  # noqa: E402
from conceptual_design.detail.analysis import interferences, part_mass  # noqa: E402
from conceptual_design.detail.cad import DetailModel  # noqa: E402
from conceptual_design.detail.colors import color_of  # noqa: E402
from conceptual_design.detail.stand_calcs import run  # noqa: E402
from conceptual_design.detail.stand_cad import DOWN, StandModel, carried, contacts, own_parts  # noqa: E402

REV = "A"
TITLES = {"drum": "Motor drum", "bearing_base": "Bearing base", "bearing_cap": "Bearing cap", "thrust_bracket": "Thrust cell bracket",
          "torque_bracket": "Torque cell bracket", "arm": "Torque arm"}
STANDING = {"drum": "small end down, feet up", "bearing_base": "flange down", "bearing_cap": "screw-head side down", "thrust_bracket": "flange down",
            "torque_bracket": "beam face down", "arm": "flat"}
NOTES = {"drum": ["Ream the shaft bore by hand until the shaft slides in without play. Ream each strut bore in one pass.",
                  "Insert pilots: M5 5.9 x 11, M3 4.1 x 7. 4 perimeters, 40 % gyroid."],
         "bearing_base": ["Seat for LM8UU: lay the bearing in, do not press it.", "Insert pilots M3 4.1. 4 perimeters, 40 % gyroid."],
         "bearing_cap": ["0.3 gap to the base is intended. Tighten only until the bearing no longer turns."],
         "thrust_bracket": ["The pad face that carries the load cell must be flat. 5 perimeters, 40 % gyroid."],
         "torque_bracket": ["The pad face that carries the load cell must be flat. 5 perimeters, 40 % gyroid."],
         "arm": ["Contact screw at 120.0 from the shaft axis, +/-0.1: this is the lever of the torque reading.", "100 % full."]}


def family(n: str) -> str:
    return re.sub(r"_\d$", "", n)


def pictures(m, img):
    from render_detail_design import actor, label, shot
    up = (0, 0, -1)

    def acts(keep=lambda n: True, offs=lambda n: (0, 0, 0)):
        return [actor(p.solid.val(), color_of(n, p.kind), offs(n)) for n, p in m.parts.items() if keep(n)]
    f = (-435, 0, 65)
    d = (-.55, -.85, -.42)
    fn = img / "stand-overview.png"
    shot(acts(), fn, f, d, up, 215, (1900, 1150))
    label(fn, [("Duct, motor and vanes\nof the aircraft", (1450, 130), (-600, -60, -90)), ("Printed drum inside,\ninstead of the tailcone", (1040, 90), (-530, -25, -12)),
               ("8 mm shaft,\nslides and turns", (820, 150), (-400, 0, -4)), ("Linear bearings", (590, 215), (-320, -10, -10)),
               ("Thrust cell, 10 kg", (330, 130), (-229, 30, -6)), ("Torque arm, 120 mm", (560, 440), (-429, -95, -3)),
               ("Torque cell, 1 kg", (590, 700), (-429, -125, 20)), ("Aluminium profile 30 x 60", (40, 480), (-185, -30, 35)),
               ("Plywood board,\nclamped to the bench", (1330, 1030), (-480, -150, 234))], f, d, up, 215, "Thrust stand with the real tail mounted", 0)
    own = set(own_parts(m))
    f = (-385, -20, 5)
    d = (-.35, -.75, -.75)
    fn = img / "stand-core.png"
    shot(acts(lambda n: n in own and not n.startswith(("board", "post", "angle", "S06", "S07"))), fn, f, d, up, 125, (1900, 1150))
    label(fn, [("Drum", (1650, 440), (-545, 0, -34)), ("Shaft holder SHF8", (1270, 300), (-517, 0, -9)), ("Bearing cap", (1080, 400), (-480, 0, -11)),
               ("The arm presses the torque cell here", (420, 1060), (-429, -120, 12)), ("Shaft pushes the thrust cell here", (560, 190), (-240, 0, 0)),
               ("Thrust bracket", (40, 480), (-190, -20, 5)), ("Torque bracket", (1180, 930), (-460, -38, 30))], f, d, up, 125, "", 0)
    st = {"motor": 250, "motor_plate": 150, "prop": 300, "J15": 250, "S03": 200, "drum": 90, "holder_drum": 45, "S01": 20, "strut": 90}

    def pull(n):
        for k in sorted(st, key=len, reverse=True):
            if n.startswith(k):
                return -st[k] + (35 if n.endswith("insert") and n.startswith("S03") else 0), 0, 0
        up_ = {"bearing_cap": -55, "S04": -85, "linear_bearing": -28, "S05": -48, "bearing_base": 0, "S11": -60, "cell_thrust": 0, "S13": 0, "arm": -95, "S08": -95,
               "holder_arm": -95, "S02": -95, "shaft": -28}
        for k, v in up_.items():
            if n.startswith(k):
                if n.endswith(("insert", "tnut")):
                    v = 0
                side = -60 if n.startswith("S13") and n.endswith("screw") else 0
                return (-45 if n.startswith("holder_arm") else -75 if n.startswith("S02") and n.endswith("screw") else 30 if n.startswith("S02") else 0), side, v
        return 0, 0, 0
    keep = lambda n: (n in own or n.startswith(("motor", "prop", "J15"))) and not n.startswith(("board", "post", "angle", "S06", "S07"))  # noqa: E731
    shot(acts(keep, pull), img / "stand-exploded.png", (-560, -20, -5), (-.35, -.8, -.65), up, 225, (2100, 1000))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-drawings", action="store_true")
    ap.add_argument("--no-pictures", action="store_true")
    a = ap.parse_args()
    cfg = yaml.safe_load((ROOT / "config/detail_design.yaml").read_text())
    x_le = json.loads((ROOT / "out/detail/summary.json").read_text())["wing_LE_station"]
    ac = DetailModel(cfg, x_le)
    m, bare = StandModel(cfg, ac), StandModel(cfg, ac, duct=False)
    r = run(cfg, {"bare": carried(bare), "duct": carried(m)})
    clash, motion = interferences(m), contacts(m)
    out = ROOT / "out/stand"
    for d in ("step", "stl"):
        (out / d).mkdir(parents=True, exist_ok=True)
        for f in (out / d).glob("*"):
            f.unlink()
    own = own_parts(m)
    fam, hw = OrderedDict(), OrderedDict()
    for n in own:
        p = m.parts[n]
        if p.kind == "fastener":
            hw[p.note] = hw.get(p.note, 0) + 1
        else:
            fam.setdefault(p.note if p.kind == "cots" else family(n), []).append(n)
    rows, num, prints = [], {}, {}
    ip = ic = 0
    for f, names in fam.items():
        p = m.parts[names[0]]
        if p.kind == "print":
            ip += 1
            num[f] = f"TS-S{ip:02d}"
            s = p.solid.val()
            prints[f] = printing.check(s, DOWN[f])
            cq.exporters.export(cq.Workplane(obj=printing.oriented(s, DOWN[f])), str(out / f"stl/{num[f]}_{f}_x{len(names)}.stl"), tolerance=0.02, angularTolerance=0.1)
            cq.exporters.export(p.solid, str(out / f"step/{num[f]}_{f}.step"))
            rows.append([num[f], TITLES[f], len(names), "print", "PETG", round(part_mass(m, names[0]), 1)])
        else:
            ic += 1
            rows.append([f"TS-SC{ic:02d}", family(names[0]).replace("_", " "), len(names), "buy", p.note, round(part_mass(m, names[0]), 1)])
    for i, (k, n) in enumerate(sorted(hw.items()), 1):
        rows.append([f"TS-SF{i:02d}", k, n, "buy", k, ""])
    with open(out / "bom.csv", "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["No", "Item", "Qty", "Make or buy", "Specification", "Unit g"])
        w.writerows(rows)
    asm = cq.Assembly(name="thrust_stand")
    for n, p in m.parts.items():
        asm.add(p.solid, name=n, color=cq.Color(*color_of(n, p.kind)))
    asm.export(str(out / "step/thrust_stand.step"))
    lim = cfg["printer"]
    unprintable = [k for k, v in prints.items() if v["ledge"] > lim["max_ledge"] or v["bridge"] > lim["max_bridge"]]
    write_reference(cfg, r, rows, prints, clash, motion, len(own))
    if not a.no_drawings:
        from matplotlib.backends.backend_pdf import PdfPages

        from conceptual_design.detail.drawings import assembly_sheet, part_sheet
        todo = [f for f in fam if m.parts[fam[f][0]].kind == "print"]
        with PdfPages(out / "drawings.pdf") as pdf:
            M, x, _ = r["groups"]["duct"]
            assembly_sheet(pdf, cq.Compound.makeCompound([p.solid.val() for p in m.parts.values() if p.kind != "fastener"]), "Thrust stand, general arrangement",
                           "TS-S00", [f"The shaft carries {M:.0f} g with its centre at station {x:.0f}.", "Stations are those of the aircraft; the propeller axis is at y = z = 0.",
                                      "Clamp the board so that the duct hangs past the edge of the bench. Fasteners omitted."], f"1/{len(todo) + 1}", REV, "see BOM")
            for i, f in enumerate(todo, 2):
                p = m.parts[fam[f][0]]
                part_sheet(pdf, p, dict(title=TITLES[f], number=num[f], material="PETG", qty=len(fam[f]), mass=f"{part_mass(m, p.name):.0f} g",
                                        notes=[f"Print {STANDING[f]}, no support. Dry the filament. Tolerance +/-0.2."] + NOTES[f]), f"{i}/{len(todo) + 1}", REV)
    if not a.no_pictures:
        pictures(m, ROOT / "docs/detail-design/img")
    bad = [c for c in r["checks"] if not c.ok]
    print(f"{len(own)} stand solids, {len(r['checks'])} checks, failed {[c.item for c in bad]}, clashes {clash}, motion {motion}, not printable {unprintable}")
    return 1 if bad or clash or motion or unprintable else 0


def write_reference(cfg, r, rows, prints, clash, motion, n):
    g, fr = cfg["rig"], r["freq"]
    M, x, _ = r["groups"]["duct"]
    o = ["# Thrust stand reference", "", "<!-- GENERATED by scripts/build_thrust_stand.py. Do not edit. -->", "",
         "Every number comes from `config/detail_design.yaml`, section `rig:`, and the solid model.", "", "## Result", "", "| Quantity | Value |", "|---|---|",
         f"| Solids in the stand | {n} |", f"| Interferences over 0.5 mm³, aircraft tail mounted | {len(clash)} |",
         f"| Contacts other than the two load cells, arm ±1.5°, shaft 4 mm aft | {len(motion)} |",
         f"| Carried by the shaft with duct and tail | {M:.0f} g, centre at station {x:.0f} |", f"| Shaft sag at that point | {r['sag']:.2f} mm |",
         f"| Largest thrust and torque | {r['F']:.1f} N, {r['Q']:.2f} N·m |", f"| Largest force on the torque cell | {r['Ft']:.1f} N |",
         f"| Shaft shaking speeds, bare propeller | {fr['bare'][0] * 60:.0f} and {fr['bare'][1] * 60:.0f} rpm |",
         f"| Shaft shaking speeds, duct and tail | {fr['duct'][0] * 60:.0f} and {fr['duct'][1] * 60:.0f} rpm |",
         f"| Lowest speed to hold, bare and with duct | {g['rpm_min']['bare']:.0f}, {g['rpm_min']['duct']:.0f} rpm |", "",
         "## Checks", "", "Margin = allowable / (factor x applied) - 1.", "", "| Item | Case | Method | Applied | Allowable | Unit | Factor | Margin |",
         "|---|---|---|---:|---:|---|---:|---:|"]

    def f(v):
        return f"{v:.0f}" if abs(v) >= 100 else f"{v:.3f}" if abs(v) < .1 else f"{v:.2f}"
    for c in r["checks"]:
        o.append(f"| {c.item} | {c.case} | {c.method} | {f(c.applied)} | {f(c.allow)} | {c.unit} | {c.factor:.2f} | {c.margin:+.2f} |")
    o += ["", "## Printing", "", "No part needs support. The STL files already stand the right way up.", "", "| Part | Stand it | Size mm | Largest bridge mm |", "|---|---|---|---:|"]
    for k, v in prints.items():
        o.append(f"| {TITLES[k]} | {STANDING[k]} | {' x '.join(f'{s:.0f}' for s in v['size'])} | {v['bridge']:.1f} |")
    o += ["", "## Parts", "", "| No. | Item | Qty | Make or buy | Specification |", "|---|---|---:|---|---|"]
    o += [f"| {q[0]} | {q[1]} | {q[2]} | {q[3]} | {q[4]} |" for q in rows]
    (ROOT / "docs/detail-design/reference-thrust-stand.md").write_text("\n".join(o) + "\n", encoding="utf-8")


if __name__ == "__main__":
    raise SystemExit(main())
