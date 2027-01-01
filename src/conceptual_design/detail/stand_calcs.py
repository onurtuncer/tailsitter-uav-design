"""detail/stand_calcs.py -- loads, strength, shaking speeds and reading errors of the thrust stand (ADR-0037)."""
from __future__ import annotations

import math
from typing import Dict, List

import numpy as np

from .check import Check
from .power import Drive


def shaft_speeds(E: float, d: float, span: float, over: float, M: float, J: float) -> List[float]:
    """Two natural frequencies [Hz] of a rigid body (M kg, J kg m2) on the free end of a shaft in two bearings; lengths in m."""
    EI = E * math.pi / 64 * d ** 4
    C = np.array([[over ** 2 * (span + over) / (3 * EI), over * (2 * span + 3 * over) / (6 * EI)],
                  [over * (2 * span + 3 * over) / (6 * EI), (span + 3 * over) / (3 * EI)]])
    w2 = 1 / np.linalg.eigvals(C @ np.diag([M, J])).real
    return sorted(float(math.sqrt(w) / (2 * math.pi)) for w in w2)


def run(c: dict, groups: Dict[str, tuple]) -> Dict[str, object]:
    """`groups`: bare / duct -> (mass g, centre station mm, transverse inertia g mm2) of what the shaft carries."""
    g, grav, out = c["rig"], c["loads"]["g"], []
    mats = c["materials"]

    def add(item, case, method, applied, allow, unit, factor):
        out.append(Check("Stand", item, case, method, applied, allow, unit, factor))
    d = Drive(c)
    top = d.full(1.0)
    F = top["T"] / 1000 * grav
    hov = d.at_thrust(c["tail"]["hover_T"] / grav * 1000, .9)["Q"]
    Q = max(top["Q"], hov + g["vane_torque"])
    b, sh, ct, cu = g["bearing"], g["shaft"], g["cell_thrust"], g["cell_torque"]
    span = b["x"][1] - b["x"][0]
    M, x, J = groups["duct"]
    W, over = M / 1000 * grav, x - b["x"][1]
    Ft = Q * 1000 / cu["arm"]
    add("Thrust cell", "Full battery, throttle capped", "force on the 10 kg bar", F, ct["cap"] * grav, "N", 1.5)
    add("Torque cell", "Full thrust, or hover with the vanes adding", f"{Q:.2f} N·m on a {cu['arm']:g} mm arm", Ft, cu["cap"] * grav, "N", 1.5)
    add("Shaft", "Duct and tail mounted", "bending at the bearing next to the drum", W * over / (math.pi / 32 * sh["d"] ** 3), mats["STEEL"]["s_y"], "MPa", 2.0)
    R1, R2 = W * (span + over) / span, W * over / span
    add("Linear bearing next to the drum", "Duct and tail mounted", "static load", R1, b["C0"], "N", 2.0)
    h = g["holder"]
    N = h["T_clamp"] * 1000 / (.2 * 4)
    add("Shaft holder on the drum", "Full thrust", "axial slip of the clamp, friction 0.15", F, 2 * .15 * N, "N", 2.0)
    add("Shaft holder on the arm", "Largest torque", "turning slip of the clamp, friction 0.15", Q * 1000, .15 * N * sh["d"], "N·mm", 2.0)
    sP = mats["PETG"]["s_layer"]
    add("Drum foot, PETG", "Largest torque", "bending of four 7 mm feet across the layers",
        Q * 1000 / 4 / c["tail"]["r_plate_bolt"] * (c["tail"]["x_plate"] - g["drum"]["x_body"]) / (9 * 12 ** 2 / 6), sP, "MPa", 1.72)
    arm = g["arm_t"] * 22 ** 2 / 6
    add("Torque arm, PETG", "Largest torque", "bending at the shaft", Q * 1000 / arm, mats["PETG"]["s_plane"], "MPa", 1.72)
    add("Thrust bracket, PETG", "Full thrust", "pad root, tension across the layers", F * 14 / (30.5 * 16.3 ** 2 / 6), sP, "MPa", 1.72)
    add("Thrust bracket, sideways", "Full thrust", "pull at the axis, pad 62 mm beside it", F * 62.5 / (10 * 56 ** 2 / 6), mats["PETG"]["s_plane"], "MPa", 1.72)
    add("Torque bracket, PETG", "Largest torque", "shelf root, tension across the layers", Ft * 85 / (26 * 16.3 ** 2 / 6), sP, "MPa", 1.72)
    pr, po = g["profile"], g["post"]
    hz = g["beam"]["z"] + pr["h"]
    m_post = F * (hz + po["L"]) / 4                                  # thrust at the axis, shared by four post ends
    add("Post", "Full thrust", "bending", m_post / pr["Z"], mats["AL6060"]["s_y"], "MPa", 1.5)
    add("Corner bracket", "Full thrust", "sliding of one M6 T-nut, friction 0.15", m_post / g["angle"]["hole"], .15 * 6.0e3 / (.2 * 6), "N", 1.5)
    bd = g["board"]
    add("Bench clamps, each of two", "Full thrust", "holds the board down at its rear edge, weight not counted",
        F * (hz + po["L"]) / (bd["x"][1] - bd["x"][0]) / 2, 500.0, "N", 2.0)
    fr: Dict[str, List[float]] = {}
    for k, (m_, x_, j_) in groups.items():
        fr[k] = shaft_speeds(sh["E"] * 1e6, sh["d"] / 1e3, span / 1e3, (x_ - b["x"][1]) / 1e3, m_ / 1e3, j_ * 1e-9)
        below = [f * 60 for f in fr[k] if f * 60 < 12000]
        add("Shaking speed, " + {"bare": "bare propeller", "duct": "duct and tail"}[k], "Lowest speed to hold", "highest shaft mode below the working range",
            max(below), g["rpm_min"][k], "rpm", 1.2)
    tq = (R1 + R2) * b["mu"] * sh["d"] / 2000
    add("Torque lost in the bearings", "Duct and tail mounted", "balls dragged sideways, before vibration frees them", tq, g["torque_error"], "N·m", 1.0)
    ax = 2 * b["seal"] + .005 * (R1 + R2)
    add("Thrust lost in the bearings", "First step, 5 N", "rolling friction and grease, seals taken out; 10 % allowed", ax, .1 * c["stand"]["steps"][0], "N", 1.0)
    return dict(checks=out, F=F, Q=Q, Ft=Ft, freq=fr, groups=groups, R=(R1, R2), sag=W * (over / 1e3) ** 2 * (span + over) / 1e3 / (3 * sh["E"] * 1e6 * math.pi / 64 * (sh["d"] / 1e3) ** 4) * 1e3,
                cell_hz=math.sqrt(ct["cap"] * grav / (g["cell"]["stiff_travel"] / 1e3) / (M / 1e3)) / 2 / math.pi)
