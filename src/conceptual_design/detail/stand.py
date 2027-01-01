"""detail/stand.py -- what the thrust stand should show, and how its results go back into the model.

See docs/detail-design/how-to-test-thrust.md.
"""
from __future__ import annotations

import copy
from typing import Dict, List, Sequence

import numpy as np

from .power import Drive, mission

Row = Dict[str, float]          # T N, Q N m, rpm, V, I (battery side of the speed controller), V0 battery at rest before the step


def predicted(c: dict, M: float) -> List[Row]:
    """Each thrust step and the hover thrust, the capped maximum on a full pack, and full throttle at landing charge."""
    d, g, st = Drive(c), c["loads"]["g"], c["stand"]
    points = [(d.at_thrust(T / g * 1000, st["soc"]), T, st["soc"]) for T in sorted([*st["steps"], M * g])]
    points += [(o, o["T"] / 1000 * g, soc) for soc in (1.0, st["soc_low"]) for o in [d.full(soc)]]
    return [dict(T=T, Q=o["Q"], rpm=o["rpm"], V=o["V"], I=o["I"], V0=d.ocv(soc)) for o, T, soc in points]


def uncapped(c: dict) -> Dict[str, float]:
    """Full throttle on a full pack if nothing held the current: what the throttle cap is there to prevent."""
    k = copy.deepcopy(c)
    k["power"]["motor"]["I_esc"] = 1e3
    k["power"]["motor"].pop("rpm_max", None)
    d = Drive(k)
    o = d.full(1.0)
    return dict(I_motor=d.motor(o["rpm"])[0], share=d.motor(Drive(c).full(1.0)["rpm"])[1] / Drive(c).full(1.0)["V"])


def table(c: dict, M: float) -> str:
    """The prediction table of the how-to, as markdown."""
    rows = predicted(c, M)
    out = ["| Step | Thrust N | rpm | Torque N·m | Battery V | Battery A | Power W | Hold s |", "|---|---|---|---|---|---|---|---|"]
    for k, r in enumerate(rows, 1):
        name = "full throttle, landing charge" if k == len(rows) else "top, full battery, throttle capped" if k == len(rows) - 1 else f"{k} (hover)" if abs(r["T"] - M * c["loads"]["g"]) < 1e-6 else f"{k}"
        hold = c["stand"]["hold_short"] if r["T"] > c["stand"]["T_long"] else c["stand"]["hold"]
        out.append(f"| {name} | {r['T']:.1f} | {r['rpm']:.0f} | {r['Q']:.2f} | {r['V']:.1f} | {r['I']:.0f} | {r['V'] * r['I']:.0f} | {hold:.0f} |")
    return "\n".join(out)


def limits(c: dict, M: float) -> Dict[str, float]:
    """Pass limits: least thrust at landing charge, most hover power the mission and the pack can take."""
    def ok(f: float) -> bool:
        k = copy.deepcopy(c)
        for r in k["power"]["prop_test"]:
            r[1] *= f
        m = mission(k, M)
        b = c["power"]["battery"]
        return m["soc_land"] >= b["soc_min"] and m["T_batt"] <= b["T_max"]
    lo, hi = 1.0, 2.0
    for _ in range(30):
        mid = .5 * (lo + hi)
        lo, hi = (mid, hi) if ok(mid) else (lo, mid)
    k = copy.deepcopy(c)
    for r in k["power"]["prop_test"]:
        r[1] *= lo
    return dict(T_land=c["power"]["TW_min"] * M * c["loads"]["g"], P_hover=mission(k, M)["P_hover"])


def updated(c: dict, rows: Sequence[Row]) -> dict:
    """The configuration with the stand results in it.  The last row must be full throttle at landing charge."""
    k, g, mo = copy.deepcopy(c), c["loads"]["g"], c["power"]["motor"]
    k["power"]["prop_test"] = [[round(r["T"] / g * 1000), round(r["V"] * r["I"]), round(r["rpm"])] for r in rows]
    k["power"]["test_motor"] = dict(KV=mo["KV"], R=mo["R"], I0=mo["I0"], V=round(rows[-1]["V"], 2))
    i, sag = np.array([r["I"] for r in rows]), np.array([r["V0"] - r["V"] for r in rows])
    b = k["power"]["battery"]
    b["R_cell"] = round((float(i @ sag / (i @ i)) - b["R_leads"]) / b["cells"], 5)
    return k


def torque_gap(c: dict, rows: Sequence[Row]) -> float:
    """Measured torque over the torque the electrical power implies; far from 1 means a wrong KV, I0 or cell."""
    kQ = Drive(c).kQ
    return float(np.mean([r["Q"] / (kQ * r["rpm"] ** 2) for r in rows]))
