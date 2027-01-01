#!/usr/bin/env python3
"""
Build the detail mechanical design: solve the wing station, run every check,
export CAD, BOM, drawings and docs/detail-design/reference.md.

    python scripts/build_detail_design.py [--no-drawings]

Needs the `cad` extra (CadQuery; Python 3.12).
"""
import argparse
import csv
import json
import math
import re
import sys
from collections import OrderedDict
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
import cadquery as cq  # noqa: E402

from conceptual_design.detail.analysis import (  # noqa: E402
    camera_clashes, interferences, motion_clashes, part_mass, solve_wing_station, withdraw_clashes)
from conceptual_design.detail.calcs import run_checks  # noqa: E402
from conceptual_design.detail.colors import color_of  # noqa: E402
from conceptual_design.detail.printing import DOWN, check_parts, says, stand  # noqa: E402

REV = "B"
TITLES = {
    "shell_lower_fwd": "Lower shell, forward", "shell_lower_aft": "Lower shell, aft", "lid_fwd": "Lid, forward",
    "lid_aft": "Lid, aft", "longeron": "Longeron", "crossbeam": "Crossbeam", "nose_ring": "Nose ring", "camera_frame": "Camera frame", "camera_cradle": "Camera cradle",
    "camera_strap": "Camera servo strap", "tilt_lever": "Camera tilt lever", "pitot_mast": "Pitot mast", "pitot_block": "Pitot mast inner block",
    "esc_cold_plate": "ESC cold plate", "fc_tray": "Flight controller tray",
    "gps_bridge": "GPS bridge", "battery_tray": "Battery cradle",
    "wing_inner": "Wing panel, inner", "wing_outer": "Wing panel, outer", "wing_tip": "Wing tip cap", "wing_root": "Wing root plate", "aileron": "Aileron",
    "servo_cover": "Aileron servo cover", "aileron_coupler": "Aileron coupler", "aileron_shaft": "Aileron drive shaft", "aileron_liner": "Aileron slot liner",
    "aileron_hinge": "Aileron hinge beam", "hinge_pin": "Aileron hinge pin", "wing_joint_rod": "Wing joint rod", "spar": "Wing spar",
    "wing_pin": "Wing rear pin", "saddle_spar": "Spar saddle", "saddle_pin": "Rear pin saddle", "tailcone": "Tailcone",
    "strut_tube": "Duct strut", "motor_plate": "Motor plate", "duct": "Duct with strut and leg blocks",
    "leg_tube": "Leg tube", "stator_tube": "Stator tube", "centerbody": "Centerbody", "vane_cartridge": "Vane drive cartridge", "tail_fairing": "Tail fairing",
    "servo_strap": "Vane servo strap", "vane_shaft": "Vane shaft", "vane": "Jet vane", "vane_root_a": "Vane root clamp, screw-head half", "vane_root_b": "Vane root clamp, nut half", "vane_lever": "Vane lever",
}


def family(n: str) -> str:
    n = re.sub(r"wing_[LR]_(inner|outer)", r"wing_\1", n)
    n = re.sub(r"^(isolator_(?:fc))_\d$", r"\1", n)
    n = re.sub(r"^bearing_[TBLR]\d$", "bearing", n)
    return re.sub(r"_(L|R|T|B|\d)$", "", n)


def notes_for(fam, part, cfg):
    q, w, h = cfg["tail"], cfg["wing"], cfg["hull"]
    n = []
    leg = math.hypot(q["leg_foot"][0] - q["leg_root"][0], q["leg_foot"][1] - q["leg_root"][1])
    stock = {"strut_tube": (*q["d_strut"], q["L_strut"]), "stator_tube": (*q["d_stator"], q["r_stator_out"] - q["r_stator_in"]),
             "leg_tube": (8, 6, leg), "spar": (8, 6, 2 * w["y_spar_end"]), "wing_pin": (4, 0, 180),
             "wing_joint_rod": (4, 0, 40), "hinge_pin": (w["drive"]["d"], 0, w["aileron_span"] - 15.1),
             "aileron_shaft": (w["drive"]["d"], 0, w["drive"]["L_bent"] - w["drive"]["u_servo"] - 6), "vane_shaft": (q["vane_shaft_d"], 0, 34.8)}.get(fam)
    if stock:
        od, bore, length = stock
        n += [f"CUT LENGTH {length:.1f}.  Stock: OD {od:g}" + (f" x ID {bore:g}" if bore else " solid")
              + ".  Drawn as installed, so view sizes are projections."]
    if part.name in DOWN and fam != "tailcone":
        n += [f"Print {says(part.name)}, " + ("support in the open servo pocket only" if fam == "wing_outer" else "no support")
              + (", 8 mm brim." if fam.startswith(("shell", "lid", "wing_inner", "wing_outer")) else ".")]
    if part.kind == "print":
        n += [f"Printed {part.material}. Linear tolerance +/-0.2, bores for tubes +0.2/+0.1: ream after printing."]
    if part.material == "PETG":
        n += ["0.4 nozzle, 0.2 layers, 3 perimeters minimum in blocks, 25 % gyroid. Dry the filament."]
    if part.material == "LW-ASA":
        n += ["0.5 single-wall skin, foamed to 0.65 g/cm3. Weigh a 50 mm test section first."]
    if any("insert" in x["type"] for x in part.holes):
        n += ["Insert pilots: M3 4.1, M2 2.7. Seat inserts at 245 C, flush to 0.2 below."]
    if part.kind == "cut" and part.material == "CFRP":
        n += ["Cut with a diamond disc, wet. Seal both ends with thin CA. Length +/-0.3."]
    if part.material in ("AL6060", "AL6061"):
        n += ["ISO 2768-m. Deburr all holes; no countersinks unless shown."]
    n += {
        "tailcone": [f"Wall {h['t_tail']}. Print nose end down with 12 mm of support under the front lip. Strut bores {q['d_strut'][0] + .2:.1f}, drilled through in one pass."],
        "duct": [f"Bore dia {2 * q['r_duct_in']:.1f} +0.4/0: prop dia 204 leaves 2.5 radial clearance. Runout to motor axis 0.5 max.",
                 "Print inlet lip down, axis vertical, so the leg sockets need no support. Blocks: 5 perimeters."],
        "motor_plate": ["2x 3.3 on PCD 19, 2x 3.3 on PCD 25 and 4x 3.3 on PCD 68. Flatness 0.05. Motor holes true position 0.1 to the outside diameter."],
        "longeron": ["8 x 8 x 1 EN AW-6060 tube. L and R are mirror images. Two 3.3 holes in the top face, one wall only, with nut blocks behind.",
                     "Bond the nut blocks in with epoxy, pulled up by a greased screw, before any cross screw is fitted."],
        "battery_tray": ["100 % full. Low support under the lugs only. The avionics tape to the underside of the floor."],
        "vane_shaft": ["4 h6 ground pin. Two opposed flats 0.6 deep, 4 long, at the vane root. Round at the lever, where the set screw sets neutral."],
        "wing_inner": ["L panel is the mirror image. Bond to the outer panel on spar and joint rod with 30-min epoxy.",
                       "Geodetic ribs 0.5 thick cross at 90 deg; a 9 x 4.5 slot takes the servo lead. Do not ream the spar bore, only its tight end."],
        "wing_outer": ["L panel is the mirror image. Glue the hinge beam between the skins with the aileron fitted."],
        "wing_root": ["L is the mirror image. Set the M3 insert from the longeron side. 100 % full.",
                      "Glue between the skins with the spar and the rear pin in place, tab square to the spar."],
        "wing_tip": ["L is the mirror image. Glue last, after the servo lead is in."],
        "vane": ["1.5 CFRP sheet, 0/90. Elliptical nose over 3, tail tapered to 0.5 over the last 10."],
        "centerbody": ["One print, forward face down, no support. Set the four M2 inserts from the forward face, 11.7 and 1.5 deep."],
        "camera_frame": ["100 % full."],
        "camera_cradle": ["100 % full. Measure the camera board first."],
        "tilt_lever": ["100 % full. Bond the square end into the cradle, lever up and back with the camera forward."],
        "nose_ring": ["100 % full. Measure the dome first: the spigot must slide into it with 0.1 clearance."],
        "tail_fairing": ["Print wide side down, support inside the cone."],
        "vane_cartridge": ["One print, aft face down. Ream the four pairs of 9.05 +0.02/0 seats in line with a piloted reamer.",
                           "Slides in the centerbody with 0.25 radial clearance. Coaxiality of a seat pair 0.03."],
        "aileron": ["Round nose R2.45 on the hinge axis. L is the mirror image. Free travel +/-20 deg.",
                    "Hinge bore 2.0, reamed by hand. Tap M2.5 x 3 deep at the tip end. Glue the brass liner into the slot."],
        "aileron_hinge": ["L is the mirror image. Ream the lugs in line with 2.0. Glue in with the hinge pin and shaft fitted."],
        "aileron_coupler": ["100 % full. Set the M2 insert from the thick side. Trim the servo arm to fit the slot."],
        "aileron_shaft": [f"Spring steel. Bend {w['drive']['bend']:g} deg, {w['drive']['L_bent']:g} from the end. Inside bend radius 2; the straight parts, extended, meet on the hinge axis.",
                          "File a flat 0.2 deep, 6 long, at the straight end, square to the plane of the bend. L is the mirror image."],
        "aileron_liner": ["Brass strip 0.2 thick, bright, folded once over a 2.1 mm plate to a U. Break all edges.",
                          "Glue in with thin epoxy, the greased drive shaft in place as a spacer."],
        "hinge_pin": ["Spring steel, straight. Round both ends."],
        "servo_cover": ["Two ribs press on the servo. Heads sit below the surface."],
        "vane_lever": ["Turned from d10.5 6061 bar, bore 4 H7. Face the two d5.4 bosses for 0.05 to 0.10 end play. M3 tapped for the set screw."],
        "vane_root_a": ["Print flat on the split face, 100 % full, 0.2 mm layers, no support."],
        "vane_root_b": ["Print flat on the split face, 100 % full, 0.2 mm layers, no support."],
        "spar": [f"One uncut 1 m stock tube, {w['naca']} section, slides out for transport."],
        "strut_tube": ["Goes through the whole fuselage: do not cut in two."],
    }.get(fam, [])
    return n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-drawings", action="store_true")
    a = ap.parse_args()
    cfg = yaml.safe_load((ROOT / "config/detail_design.yaml").read_text())
    m, tab = solve_wing_station(cfg, 309.4)
    r = run_checks(m, tab)
    clash = interferences(m)
    motion = motion_clashes(m) + withdraw_clashes(m) + camera_clashes(m)
    prints = check_parts(m)
    out = ROOT / "out/detail"
    for d in ("step", "stl"):
        (out / d).mkdir(parents=True, exist_ok=True)
        for f in (out / d).glob("*"):
            f.unlink()

    # ---- group identical parts, number them
    fam = OrderedDict()
    for n, p in m.parts.items():
        if p.kind != "fastener":
            fam.setdefault(family(n), []).append(n)
    num, rows = {}, []
    ip = ic = 0
    for f, names in fam.items():
        p = m.parts[names[0]]
        if p.kind == "cots":
            ic += 1
            num[f] = f"TS-C{ic:02d}"
        else:
            ip += 1
            num[f] = f"TS-P{ip:02d}"
        spec = p.note if p.kind == "cots" else {"print": "3D print, ", "cut": "cut stock, "}[p.kind] + p.material
        rows.append([num[f], TITLES.get(f, f.replace("_", " ")), len(names), p.kind, spec,
                     round(part_mass(m, names[0]), 2), round(sum(part_mass(m, x) for x in names), 1)])
    hw = {}
    for n, p in m.parts.items():
        if p.kind == "fastener":
            e = hw.setdefault(p.note, [0, 0.0])
            e[0] += 1
            e[1] += part_mass(m, n)
    # washers and consumables that are not modelled as solids
    extra = [["M3 washer DIN 125 A2 (under every nut on aluminium or foam)", 26, 0.12],
             ["Bearing retaining compound, medium strength", 1, 0.0],
             ["Neutral-cure clear silicone (dome to ring)", 1, 1.0], ["Rubber grommet, 9 mm hole (pitot hoses)", 1, 0.5], ["Threadlocker, medium (blue)", 1, 0.0],
             ["3-pin micro plug and socket pair, 1.25 mm (vane servo wires)", 4, 0.5],
             ["Servo extension lead, 3-pin, 450 mm (ailerons; mass counted in the harness)", 2, 0.0],
             ["Double-sided transfer tape 0.13 mm (servo pockets)", 1, 0.0],
             ["Capacitor 470 uF 35 V, low ESR, at the speed controller (mass counted in the harness)", 1, 0.0],
             ["XT60 plug, battery side of the arming loop (mass counted in the harness)", 1, 0.0], ["Silicone wire 12 AWG, main power (mass counted in the harness)", 1, 0.0],
             ["Epoxy, 30 min", 1, 0.0], ["Thermal pad 1 mm, 58 x 25 mm (ESC)", 1, 3.0]]
    with open(out / "bom.csv", "w", newline="") as fh:
        wr = csv.writer(fh)
        wr.writerow(["number", "item", "qty", "kind", "spec", "unit_g", "total_g"])
        wr.writerows(rows)
        for i, (k, (q_, g)) in enumerate(sorted(hw.items()), 1):
            wr.writerow([f"TS-F{i:02d}", k, q_, "fastener", k, round(g / q_, 2), round(g, 1)])
        for i, (k, q_, g) in enumerate(extra, len(hw) + 1):
            wr.writerow([f"TS-F{i:02d}", k, q_, "hardware", k, g, round(q_ * g, 1)])

    # ---- CAD
    asm = cq.Assembly(name="tailsitter_detail")
    for n, p in m.parts.items():
        asm.add(p.solid, name=n, color=cq.Color(*color_of(n, p.kind)))
    asm.export(str(out / "step/tailsitter_detail_assembly.step"))
    for f, names in fam.items():
        p = m.parts[names[0]]
        if p.kind in ("print", "cut"):
            cq.exporters.export(p.solid, str(out / f"step/{num[f]}_{f}.step"))
        if p.kind == "print":
            for x in names if f in ("wing_inner", "wing_outer", "wing_tip", "wing_root", "aileron", "aileron_hinge", "servo_cover", "saddle_spar", "saddle_pin") else names[:1]:
                s_ = m.parts[x].solid
                if x in DOWN:                      # checked parts come out standing on the bed, ready to slice
                    s_ = cq.Workplane(obj=stand(m, x))
                cq.exporters.export(s_, str(out / f"stl/{x}.stl"),
                                    tolerance=0.05, angularTolerance=0.1)

    # ---- machine-readable summary
    summ = {k: r[k] for k in ("M", "cg", "prop", "land", "tip", "vib", "ctl", "trim", "spar_defl", "F_pin", "F_vane", "hover")}
    summ.update(wing_LE_station=m.x_le, spar_station=m.x_spar, n_parts=len(m.parts),
                n_checks=len(r["checks"]), n_failed=sum(not c.ok for c in r["checks"]), clashes=clash, motion_clashes=motion,
                min_margins=sorted(((round(c.margin, 2), c.item, c.case, c.method) for c in r["checks"]))[:12],
                joints={k: dict(n=j["n"], size=j["size"], T=j["T"], F=j["F"]) for k, j in r["joints"].items()})
    (out / "summary.json").write_text(json.dumps(summ, indent=1, default=float))
    write_reference(cfg, m, tab, r, rows, hw, extra, clash, motion, prints)

    if not a.no_drawings:
        from matplotlib.backends.backend_pdf import PdfPages
        from conceptual_design.detail.drawings import assembly_sheet, part_sheet, propeller_sheet, vane_module_sheet
        todo = [f for f in fam if m.parts[fam[f][0]].kind in ("print", "cut")]
        with PdfPages(out / "drawings.pdf") as pdf:
            big = [p.solid.val() for p in m.parts.values() if p.kind != "fastener"]
            tot = len(todo) + 3
            assembly_sheet(pdf, cq.Compound.makeCompound(big), "Tail-sitter, general arrangement", "TS-A00",
                           [f"All-up mass {r['M']:.2f} kg, CG at station {r['cg']:.0f} from the nose tip.",
                            f"Wing leading edge at station {m.x_le:.1f}. Fasteners omitted for clarity.",
                            "Body axes: x forward, y right, z down; stations positive aft."], f"1/{tot}", REV,
                           f"{r['M'] * 1000:.0f} g")
            for i, f in enumerate(todo, 2):
                p = m.parts[fam[f][-1 if f in ("longeron", "crossbeam") else 0]] if f != "longeron" else m.parts["longeron_L"]
                meta = dict(title=TITLES.get(f, f), number=num[f], material=p.material, qty=len(fam[f]),
                            mass=f"{part_mass(m, p.name):.1f} g", notes=notes_for(f, p, cfg),
                            hidden=f not in ("wing_inner", "wing_outer"))
                part_sheet(pdf, p, meta, f"{i}/{tot}", REV)
            propeller_sheet(pdf, m, num["propeller"], f"{tot - 1}/{tot}", REV)
            vane_module_sheet(pdf, m, f"{tot}/{tot}", REV)
    bad = [c for c in r["checks"] if not c.ok]
    print(f"{len(m.parts)} solids, {r['M']:.3f} kg, CG {r['cg']:.1f}, {len(r['checks'])} checks, "
          f"{len(bad)} failed, {len(clash)} clashes, {len(motion)} contacts in motion, "
          f"not printable: {[k for k, v in prints.items() if not v['ok']]}")
    return 1 if bad or clash or motion or not all(v["ok"] for v in prints.values()) else 0


def write_reference(cfg, m, tab, r, rows, hw, extra, clash, motion, prints):
    Hv = r["hover"]
    P, L, T, V, C = r["prop"], r["land"], r["tip"], r["vib"], r["ctl"]
    o = ["# Detail design reference", "", "<!-- GENERATED by scripts/build_detail_design.py. Do not edit. -->", "",
         "Every number below comes from `config/detail_design.yaml` and the solid model.", "",
         "## Result", "", "| Quantity | Value |", "|---|---|",
         f"| All-up mass | {r['M']:.3f} kg |", f"| CG station | {r['cg']:.1f} mm |",
         f"| Wing leading edge station | {m.x_le:.1f} mm |",
         f"| Inertia Ixx, Iyy, Izz | {C['I'][0]:.4f}, {C['I'][1]:.4f}, {C['I'][2]:.4f} kg m² |",
         f"| Solids in the model | {len(m.parts)} |", f"| Interferences over 0.5 mm³ | {len(clash)} |",
         f"| Contacts while surfaces sweep ±20° and the vane cartridge is withdrawn | {len(motion)} |",
         f"| Strength checks, failed | {len(r['checks'])}, {sum(not c.ok for c in r['checks'])} |", "",
         "## Propulsion check", "",
         "Battery, speed controller, motor and propeller solved together (ADR-0035). The propeller is from the Hobbywing bench table for the HQ 8x4.5x3, no duct.", "",
         "| Quantity | Value |", "|---|---|", f"| Thrust coefficient | {P['CT']:.3f} |",
         f"| Speed to hover | {P['rpm_hover']:.0f} rpm |", f"| Electrical power to hover | {P['P_hover']:.0f} W |",
         f"| Current and voltage in the landing hover | {P['I_hover']:.0f} A, {P['V_hover']:.1f} V |",
         f"| Maximum thrust, full battery and at landing | {P['T_max']:.1f} N, {P['T_land']:.1f} N |",
         f"| **Thrust-to-weight, full battery and at landing** | {P['TW']:.2f}, {P['TW_land']:.2f} |",
         f"| Battery used in the mission | {P['E_used']:.0f} of {P['E_nom']:.0f} Wh |",
         f"| Battery temperature after landing on a 40 °C day | {P['T_batt']:.0f} °C |",
         f"| Voltage loss of the bench motor, times its data-sheet resistance | {P['loss_ratio']:.1f} |", "",
         "## Cruise trim", "",
         "Vortex lattice of wing and duct plus a slender hull, level flight at cruise speed (ADR-0036). Propeller inflow and legs are left out.", "",
         "| Quantity | Value |", "|---|---|",
         f"| Hull angle | {r['trim']['alpha']:.1f}° |",
         f"| Pitching moment of wing, duct, hull | {r['trim']['M_wing']:+.2f}, {r['trim']['M_duct']:+.2f}, {r['trim']['M_hull']:+.2f} N·m |",
         f"| Left for the vanes | {r['trim']['M']:+.2f} N·m |", f"| Most the vanes can hold in cruise | {r['trim']['vane']:.2f} N·m |",
         f"| Static margin of the whole aircraft | {100 * r['trim']['static_margin']:.0f} % of chord |",
         f"| Stall speed | {r['trim']['V_stall']:.1f} m/s |", f"| CG below the thrust line | {r['trim']['z_cg']:.1f} mm |", "",
         "## Hover control", "",
         "Flow in the duct exit with four movable vanes and nothing else (ADR-0023).", "",
         "| Quantity | Value |", "|---|---|",
         f"| Exit velocity, dynamic pressure | {Hv['V']:.1f} m/s, {Hv['q']:.0f} Pa |",
         f"| Swirl angle at hub, middle, tip | {Hv['swirl'][0]:.0f}°, {Hv['swirl'][1]:.0f}°, {Hv['swirl'][2]:.0f}° |",
         f"| Propeller reaction | {Hv['Q']:.2f} N·m |",
         f"| Most the vanes can cancel, all at 20° | {Hv['vane_roll']:.2f} N·m |",
         f"| **Reaction left over, vehicle spins** | {Hv['short']:.2f} N·m |",
         f"| Force of one vane at 0°, 20° | {Hv['F0']:.2f}, {Hv['F20']:.2f} N |",
         f"| Pitch or yaw moment at 10°, 20°, no roll moment held | {Hv['pitch10']:.2f}, {Hv['pitch20']:.2f} N·m |",
         f"| Roll moment from swirl alone, vanes at 0° | {Hv['roll0']:.2f} N·m |",
         f"| Hover crosswind that uses all vane travel, no roll moment held | {Hv['wind'][0]:.1f} to {Hv['wind'][1]:.1f} m/s |",
         f"| Linkage play at the vane | {Hv['play']:.1f}°, servo gear play not included |", "",
         "## Load cases", "", "| Case | Definition |", "|---|---|",
         f"| LC1 | Symmetric manoeuvre, {cfg['loads']['n_limit']} g limit |",
         f"| LC3 | Touchdown at {cfg['loads']['v_sink']} m/s on two diagonal legs: {L['F']:.0f} N total, {L['P']:.0f} N per leg, "
         f"{L['n']:.1f} g, {L['stroke']:.0f} mm stroke |",
         "| LC4 | Maximum thrust and torque, vanes stalled, residual unbalance |",
         "| LC5 | 10 g equipment retention |", "| LC6 | 35 m/s dynamic pressure |",
         f"| Factors | {cfg['loads']['sf_ult']} ultimate, times {cfg['loads']['sf_fitting']} at joints |", "",
         "## Checks", "", "Margin = allowable / (factor x applied) - 1.", "",
         "| Item | Case | Method | Applied | Allowable | Unit | Factor | Margin |", "|---|---|---|---:|---:|---|---:|---:|"]
    def f(x):
        return f"{x:.0f}" if abs(x) >= 100 else f"{x:.2f}"
    for c in r["checks"]:
        o.append(f"| {c.item} | {c.case} | {c.method} | {f(c.applied)} | {f(c.allow)} | {c.unit} | {c.factor:.2f} | {c.margin:+.2f} |")
    o += ["", "## Bolted joints", "",
          "Torque is the lowest of the screw, insert and head-bearing limits. K = 0.20, dry.", "",
          "| Joint | Qty | Screw | Material | Held by | Clamped parts | Torque N·m | Preload N |", "|---|---:|---|---|---|---|---:|---:|"]
    for k, j in r["joints"].items():
        ln = "/".join(f"{x:g}" for x in sorted(j["L"]))
        into = (" in " + ", ".join(sorted(x.replace("_", " ") for x in j["into"]))) if j["into"] else ""
        o.append(f"| {k} | {j['n']} | {j['size']}x{ln} | {'Al 7075' if j['light'] else ('12.9' if k.startswith('J15') else 'A2')} | "
                 f"{'nyloc nut' if j['anchor'] == 'nut' else j['anchor']}{into} | "
                 f"{', '.join(sorted(x.replace('_', ' ') for x in j['clear']))} | {j['T']:.2f} | {j['F']:.0f} |")
    o += ["| J25 prop nut | 1 | M6 | A2 | nyloc nut on the propeller adapter | propeller | 2.50 | 2500 |", "",
          "## Vibration and stability", "", "| Quantity | Value |", "|---|---|",
          f"| 1/rev at hover, at maximum | {V['f_1rev']:.0f} Hz, {V['f_1rev_max']:.0f} Hz |",
          f"| Centerbody on stator tubes, pinned to fixed ends | {V['f_centerbody'][0]:.0f} to {V['f_centerbody'][1]:.0f} Hz |",
          f"| Duct assembly on strut tubes, pinned to fixed ends | {V['f_duct'][0]:.0f} to {V['f_duct'][1]:.0f} Hz |",
          f"| Isolator stiffness to buy, FC | {V['k_fc']:.1f} N/mm each |",
          f"| Transmissibility at 1/rev | {V['Tr']:.2f} |",
          f"| Static tip-over angle | {T['angle']:.1f}° |",
          f"| Broadside wind to tip over, before and after splayed legs | {T['V_old']:.1f}, {T['V_tip']:.1f} m/s |",
          f"| Vane authority at 10° in hover: pitch, yaw, roll | {C['ddot_pitch']:.0f}, {C['ddot_yaw']:.0f}, {C['ddot_roll']:.0f} °/s² |",
          ]
    pr = cfg["printer"]
    o += ["", "## Printing the fuselage", "",
          f"Bed {pr['bed'][0]:.0f} x {pr['bed'][1]:.0f} x {pr['bed'][2]:.0f} mm. The STL files already stand the right way up.", "",
          "A ledge is held on one side, a bridge on both. Low support stands on the bed only. Outer wing panels also need support in the open servo pocket.", "",
          "| Part | Stand it | Size mm | Largest ledge mm | Largest bridge mm | Low support mm |", "|---|---|---|---:|---:|---:|"]
    for k, v in prints.items():
        o.append(f"| {k.replace('_', ' ')} | {v['how']} | {' x '.join(f'{x:.0f}' for x in v['size'])} | {v['ledge']:.1f} | "
                 f"{v['bridge']:.1f} | {v['support']:.0f} |")
    o += ["", "## Parts", "", "| No. | Item | Qty | Specification | Unit g | Total g |", "|---|---|---:|---|---:|---:|"]
    for x in rows:
        o.append(f"| {x[0]} | {x[1]} | {x[2]} | {x[4]} | {x[5]} | {x[6]} |")
    o += ["", "## Fasteners and hardware", "", "| Item | Qty | Total g |", "|---|---:|---:|"]
    for k, (q_, g) in sorted(hw.items()):
        o.append(f"| {k} | {q_} | {g:.1f} |")
    for k, q_, g in extra:
        o.append(f"| {k} | {q_} | {q_ * g:.1f} |")
    d = ROOT / "docs/detail-design"
    d.mkdir(parents=True, exist_ok=True)
    (d / "reference.md").write_text("\n".join(o) + "\n")


if __name__ == "__main__":
    raise SystemExit(main())
