"""detail/section.py -- wing section geometry: NACA 4-digit and 5-digit, standard or reflex camber (ADR-0036)."""
from __future__ import annotations

import math
from typing import List, Tuple

from conceptual_design.airfoil_selection import naca4_camber, naca4_thickness, parse_naca4

# Abbott and von Doenhoff, camber constants for a design lift coefficient of 0.3: position digit -> r, k1, (k2/k1)
STANDARD = {1: (.0580, 361.4), 2: (.1260, 51.64), 3: (.2025, 15.957), 4: (.2900, 6.643), 5: (.3910, 3.230)}
REFLEX = {2: (.1300, 51.990, .000764), 3: (.2170, 15.793, .00677), 4: (.3180, 6.520, .0303), 5: (.4410, 3.191, .1355)}


def camber(name: str, x: float) -> Tuple[float, float]:
    """Camber line and its slope at chord fraction x."""
    if len(name) == 4:
        M, P, _ = parse_naca4("NACA " + name)
        return naca4_camber(x, M, P)
    lift, pos, reflex = (int(c) for c in name[:3])
    s = lift / 2.0
    if reflex:
        r, k, kk = REFLEX[pos]
        line = -kk * (1 - r) ** 3 * x - r ** 3 * x + r ** 3
        slope = -kk * (1 - r) ** 3 - r ** 3
        f = 1.0 if x < r else kk
        return s * k / 6 * (f * (x - r) ** 3 + line), s * k / 6 * (3 * f * (x - r) ** 2 + slope)
    r, k = STANDARD[pos]
    if x < r:
        return s * k / 6 * (x ** 3 - 3 * r * x * x + r * r * (3 - r) * x), s * k / 6 * (3 * x * x - 6 * r * x + r * r * (3 - r))
    return s * k * r ** 3 / 6 * (1 - x), -s * k * r ** 3 / 6


def coordinates(name: str, n: int = 70) -> Tuple[List[float], List[float], List[float], List[float]]:
    """Upper x, y and lower x, y for unit chord, thickness laid off square to the camber line."""
    t = int(name[-2:]) / 100.0
    xu, yu, xl, yl = [], [], [], []
    for i in range(n):
        x = (1 - math.cos(math.pi * i / (n - 1))) / 2
        zc, dz = camber(name, x)
        h, th = naca4_thickness(x, t), math.atan(dz)
        xu.append(x - h * math.sin(th))
        yu.append(zc + h * math.cos(th))
        xl.append(x + h * math.sin(th))
        yl.append(zc - h * math.cos(th))
    return xu, yu, xl, yl
