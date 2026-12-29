"""
detail/vanes.py -- hover control in the duct exit: swirl, straighteners, vanes (ADR-0023).

A single propeller turns the airframe as hard as the motor turns the propeller.
The reaction only disappears if the air leaves the duct without swirl.  This
module follows the swirl ring by ring:

  propeller  torque Q  ->  free-vortex swirl, V_theta * r = Q / m_dot
  fixed fins            ->  Carter deviation behind a circular-arc cascade
  movable vanes         ->  finite-span lift in what swirl is left

Units SI unless a name says otherwise.  Positive swirl is the propeller's sense
(+x), positive roll moment on the airframe is +x, so the reaction is -Q.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Sequence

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


def fin_angles(ex: Exit, r: float, overturn: float) -> Dict[str, float]:
    """Metal angles [rad from axial]: nose meets the design swirl, tail is overturned."""
    return dict(le=ex.swirl(r), te=-overturn)


def fin_exit_swirl(design: Exit, ex: Exit, r: float, n: int, chord: float, overturn: float, m_dev: float) -> float:
    """Swirl angle leaving the fins.  Exit angle = tail metal angle + Carter deviation."""
    a = fin_angles(design, r, overturn)
    camber = a["le"] - a["te"]
    sigma = n * chord / (2 * math.pi * r)
    return a["te"] + m_dev * camber / math.sqrt(sigma)


def rings(ex: Exit, n: int = 40) -> List[Sequence[float]]:
    dr = (ex.r_tip - ex.r_hub) / n
    return [(ex.r_hub + (i + .5) * dr, dr) for i in range(n)]


def residual_torque(design: Exit, ex: Exit, fins: dict | None) -> float:
    """Angular momentum still in the air behind the fins [N m]."""
    if fins is None:
        return ex.Q
    return sum(2 * math.pi * r * dr * ex.rho * ex.V ** 2 * r
               * math.tan(fin_exit_swirl(design, ex, r, fins["n"], fins["chord"], fins["overturn"], fins["m_dev"]))
               for r, dr in rings(ex))


def vane_moment(design: Exit, ex: Exit, fins: dict | None, v: dict, delta: float) -> Dict[str, float]:
    """All four vanes turned by delta [rad] in the roll-assisting sense.

    Returns roll moment [N m], the force of one vane and the largest section
    angle of attack.  Lift saturates at cl_max.
    """
    slope = lift_slope(v["ar_eff_factor"] * (v["r_tip"] - v["r_root"]) / v["chord"])
    M = F = a_max = 0.0
    n = 40
    dr = (v["r_tip"] - v["r_root"]) / n
    for i in range(n):
        r = v["r_root"] + (i + .5) * dr
        sw = ex.swirl(r) if fins is None else fin_exit_swirl(
            design, ex, r, fins["n"], fins["chord"], fins["overturn"], fins["m_dev"])
        alpha = sw + delta
        cl = max(-v["cl_max"], min(v["cl_max"], slope * alpha))
        dF = ex.q / math.cos(sw) ** 2 * v["chord"] * dr * cl
        F += dF
        M += v["n"] * dF * r
        a_max = max(a_max, abs(alpha))
    return dict(M=M, F=F, alpha_max=a_max, slope=slope)


def trim_roll(design: Exit, ex: Exit, fins: dict | None, v: dict, d_max: float) -> Dict[str, float]:
    """Vane angle that cancels the leftover propeller reaction, if there is one."""
    # torque recovered by the fins: what they took out of the swirl
    rec = ex.Q - residual_torque(design, ex, fins)
    need = ex.Q - rec
    lo, hi = -d_max, d_max
    g = lambda d: vane_moment(design, ex, fins, v, d)["M"] - need  # noqa: E731
    if g(hi) < 0:
        return dict(ok=False, delta=hi, recovered=rec, need=need, have=g(hi) + need)
    for _ in range(60):
        mid = .5 * (lo + hi)
        lo, hi = (mid, hi) if g(mid) < 0 else (lo, mid)
    return dict(ok=True, delta=.5 * (lo + hi), recovered=rec, need=need, have=need)


def solve_overturn(design: Exit, fins: dict) -> float:
    """Tail overturning that leaves no net torque at the design point [rad]."""
    lo, hi = 0.0, math.radians(20)
    for _ in range(60):
        mid = .5 * (lo + hi)
        lo, hi = (mid, hi) if residual_torque(design, design, {**fins, "overturn": mid}) > 0 else (lo, mid)
    return .5 * (lo + hi)
