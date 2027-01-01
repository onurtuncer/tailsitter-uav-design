"""detail/power.py -- battery, speed controller, motor and propeller solved together (ADR-0035).

The propeller comes from a vendor bench table.  The same table gives the real
voltage loss of a motor of this kind, which is two to three times its
data-sheet resistance; the ratio is carried over to the chosen motor.
"""
from __future__ import annotations

import math
from typing import Dict, Tuple

import numpy as np

KT = 30.0 / math.pi          # N m/A = KT / KV


class Drive:
    def __init__(self, c: dict):
        self.c, p = c, c["power"]
        t, mt, mo, b = p["prop_test"], p["test_motor"], p["motor"], p["battery"]
        full, rows = t[-1], t
        self.kT = float(np.mean([g / n ** 2 for g, _, n in rows]))                        # g / rpm^2
        kt = KT / mt["KV"]
        amps = full[1] / mt["V"]
        self.kQ = (amps - mt["I0"]) * kt / full[2] ** 2                                       # N m / rpm^2
        self.loss_ratio = (mt["V"] - full[2] / mt["KV"]) / amps / mt["R"]
        self.KV, self.I0, self.R = mo["KV"], mo["I0"], mo["R"] * self.loss_ratio
        self.cells, self.Rb = b["cells"], b["cells"] * b["R_cell"] + b["R_leads"]
        self.I_max = mo["I_esc"]
        self.n_max = mo.get("rpm_max", float("inf"))

    def motor(self, n: float, KV=None, I0=None, R=None) -> Tuple[float, float]:
        """(current, voltage) at the motor for propeller speed n."""
        KV, I0, R = KV or self.KV, self.I0 if I0 is None else I0, R or self.R
        i = I0 + self.kQ * n * n * KV / KT
        return i, n / KV + i * R

    def ocv(self, soc: float) -> float:
        s, v = zip(*self.c["power"]["battery"]["ocv"])
        return self.cells * float(np.interp(soc, s, v))

    def draw(self, P: float, E: float) -> Tuple[float, float]:
        """(current, terminal voltage) when the pack at open-circuit voltage E delivers P."""
        d = E * E - 4 * self.Rb * P
        if d < 0:
            return float("inf"), 0.0
        i = (E - math.sqrt(d)) / (2 * self.Rb)
        return i, E - i * self.Rb

    def at_thrust(self, grams: float, soc: float) -> Dict[str, float]:
        n = math.sqrt(grams / self.kT)
        i, v = self.motor(n)
        ib, vb = self.draw(i * v, self.ocv(soc))
        return dict(rpm=n, P=i * v, I=ib, V=vb, Q=self.kQ * n * n, heat=ib * ib * self.Rb if vb else float("inf"))

    def full(self, soc: float) -> Dict[str, float]:
        """Largest thrust at a state of charge: voltage, the current limit of the speed controller, or the speed cap of the motor."""
        lo, hi = 1000.0, min(40000.0, self.n_max)
        for _ in range(60):
            n = .5 * (lo + hi)
            i, v = self.motor(n)
            ib, vb = self.draw(i * v, self.ocv(soc))
            lo, hi = (n, hi) if v <= vb and max(i, ib) <= self.I_max else (lo, n)
        return dict(self.at_thrust(self.kT * lo * lo, soc), T=self.kT * lo * lo)


def mission(c: dict, M: float) -> Dict[str, float]:
    """Hover out, cruise, hover back: charge, pack temperature and thrust margin at each end."""
    d, p, cr, L = Drive(c), c["power"], c["cruise"], c["loads"]
    b, g = p["battery"], M * 1000
    E_nom = b["cells"] * b["V_nom"] * b["Ah"] * 3600
    C, UA = c["cots"]["battery"]["mass"] / 1000 * b["cp"], b["UA"]
    P_cr = M * L["g"] * cr["V"] / (cr["LD"] * cr["eta"])
    soc, T, E = 1.0, b["T_amb"], 0.0
    first = d.full(1.0)
    for leg, t in (("hover", cr["t_leg"]), ("cruise", cr["t"]), ("hover", cr["t_leg"])):
        n = max(1, int(t / 5))
        for _ in range(n):
            P = (d.at_thrust(g, soc)["P"] if leg == "hover" else P_cr) + cr["P_avionics"]
            i, _ = d.draw(P, d.ocv(soc))
            q = i * i * d.Rb
            T += (q - UA * (T - b["T_amb"])) * t / n / C
            soc -= (P + q) * t / n / E_nom
            E += (P + q) * t / n
    hov, last = d.at_thrust(g, soc), d.full(soc)
    return dict(rpm_hover=hov["rpm"], P_hover=hov["P"], I_hover=hov["I"], V_hover=hov["V"], Q_hover=hov["Q"], I_motor=d.motor(hov["rpm"])[0],
                T_max=first["T"] / 1000 * L["g"], TW=first["T"] / g, rpm_max=first["rpm"], Q_max=first["Q"] * 1000, I_max=first["I"],
                P_max=first["P"], T_land=last["T"] / 1000 * L["g"], TW_land=last["T"] / g, soc_land=soc, E_used=E / 3600, E_nom=E_nom / 3600,
                T_batt=T, P_cruise=P_cr, loss_ratio=d.loss_ratio, CT=d.kT * L["g"] / 1000 * 3600 / (L["rho"] * .2032 ** 4),
                tip_speed=math.pi * c["cots"]["prop"]["d"] / 1000 * first["rpm"] / 60)
