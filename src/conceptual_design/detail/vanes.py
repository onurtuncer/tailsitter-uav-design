"""
detail/vanes.py -- hover control in the duct exit: propeller swirl and vanes (ADR-0023).

A single propeller turns the airframe as hard as the motor turns the propeller.
Nothing but the four vanes can take that reaction out, so this module compares
the two:

  propeller  torque Q  ->  free-vortex swirl, V_theta * r = Q / m_dot
  movable vanes         ->  finite-span lift in that swirl

Units SI unless a name says otherwise.  Positive swirl is the propeller's sense
(+x), positive roll moment on the airframe is +x, so the reaction is -Q.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict

NU = 1.46e-5


@dataclass
class Exit:
    """Duct exit flow at one operating point."""

    rho: float
    V: float          # axial velocity [m/s]
    mdot: float
    Q: float          # propeller torque [N m]
    r_hub: float
    r_tip: float

    @property
    def q(self) -> float:
        return 0.5 * self.rho * self.V ** 2

    @property
    def area(self) -> float:
        return math.pi * (self.r_tip ** 2 - self.r_hub ** 2)

    def swirl(self, r: float) -> float:
        """Swirl angle [rad] just behind the propeller."""
        return math.atan2(self.Q / (self.mdot * r), self.V)


def hover_exit(T: float, Q: float, rho: float, r_hub: float, r_tip: float) -> Exit:
    """Full annulus at ambient exit pressure: T = m_dot V (no jet contraction)."""
    A = math.pi * (r_tip ** 2 - r_hub ** 2)
    V = math.sqrt(T / (rho * A))
    return Exit(rho, V, rho * A * V, Q, r_hub, r_tip)


def cruise_exit(V0: float, T: float, Q: float, rho: float, r_hub: float, r_tip: float) -> Exit:
    A = math.pi * (r_tip ** 2 - r_hub ** 2)
    V = 0.5 * (V0 + math.sqrt(V0 ** 2 + 4 * T / (rho * A)))
    return Exit(rho, V, rho * A * V, Q, r_hub, r_tip)


def lift_slope(aspect: float) -> float:
    """Helmbold low-aspect-ratio slope [1/rad]."""
    return 2 * math.pi * aspect / (2 + math.sqrt(4 + aspect ** 2))


def vane_moment(ex: Exit, v: dict, delta: float) -> Dict[str, float]:
    """All four vanes turned by delta [rad] in the sense that opposes the propeller reaction.

    The vanes stand in the propeller swirl, so they carry load at delta = 0.
    Returns roll moment [N m] and the force of one vane.  Lift saturates at cl_max.
    """
    slope = lift_slope(v["ar_eff_factor"] * (v["r_tip"] - v["r_root"]) / v["chord"])
    M = F = 0.0
    n = 40
    dr = (v["r_tip"] - v["r_root"]) / n
    for i in range(n):
        r = v["r_root"] + (i + .5) * dr
        sw = ex.swirl(r)
        cl = max(-v["cl_max"], min(v["cl_max"], slope * (sw + delta)))
        dF = ex.q / math.cos(sw) ** 2 * v["chord"] * dr * cl
        F += dF
        M += v["n"] * dF * r
    return dict(M=M, F=F, slope=slope)
