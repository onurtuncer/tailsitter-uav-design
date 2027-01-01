"""detail/trim.py -- cruise trim: vortex lattice of the wing and the ring duct, slender body for the hull (ADR-0036).

Axes here: x aft, y right, z up, metres.  Moments about the CG, nose up positive.
Left out: propeller inflow, legs, hub and friction.  tests/ holds the known-answer cases.
"""
from __future__ import annotations

import math
from typing import Callable, Dict, List

import numpy as np

from .section import camber


def horseshoes(P, A, B):
    """Velocity at points P from unit horseshoe vortices A -> B whose wakes leave along +x."""
    r1, r2 = P[:, None] - A[None], P[:, None] - B[None]
    n1, n2 = np.linalg.norm(r1, axis=2), np.linalg.norm(r2, axis=2)
    eps, x = 1e-12, np.array([1.0, 0, 0])
    V = np.cross(r1, r2) * ((n1 + n2) / (n1 * n2 * (n1 * n2 + (r1 * r2).sum(2)) + eps))[..., None]
    V += np.cross(r1, x) / (n1 * (n1 - r1[..., 0]) + eps)[..., None]
    V -= np.cross(r2, x) / (n2 * (n2 - r2[..., 0]) + eps)[..., None]
    return V / (4 * math.pi)


def lattice(g):
    le, te = g[:-1], g[1:]
    q, c = le + .25 * (te - le), le + .75 * (te - le)
    N = np.cross(te[:, 1:] - le[:, :-1], le[:, 1:] - te[:, :-1])
    N = N / np.linalg.norm(N, axis=2)[..., None]
    return tuple(a.reshape(-1, 3) for a in (q[:, :-1], q[:, 1:], .5 * (c[:, :-1] + c[:, 1:]), N))


def wing_grid(x0: float, chord: float, span: float, line: Callable[[float], float], incidence: float = 0.0,
              x_turn: float = 0.3, nc: int = 16, ns: int = 40):
    """Mean surface of a rectangular wing, leading edge at x0, turned nose up about x_turn."""
    f = (1 - np.cos(np.linspace(0, np.pi, nc + 1))) / 2
    z = np.array([line(v) for v in f]) * chord
    y = -span / 2 * np.cos(np.linspace(0, np.pi, ns + 1))
    X, s, c = (f - x_turn) * chord, math.sin(incidence), math.cos(incidence)
    xx, zz = X * c + z * s + x0 + x_turn * chord, -X * s + z * c
    return np.stack([np.repeat(xx[:, None], ns + 1, 1), np.repeat(y[None], nc + 1, 0), np.repeat(zz[:, None], ns + 1, 1)], 2)


def ring_grid(x0: float, chord: float, radius: float, nc: int = 6, nt: int = 36):
    x, t = np.linspace(0, chord, nc + 1) + x0, np.linspace(0, -2 * np.pi, nt + 1) + .03
    return np.stack([np.repeat(x[:, None], nt + 1, 1), np.repeat((radius * np.cos(t))[None], nc + 1, 0),
                     np.repeat((radius * np.sin(t))[None], nc + 1, 0)], 2)


def loads(grids: List[np.ndarray], alpha: float, x_cg: float, V: float = 20.0, rho: float = 1.225) -> np.ndarray:
    """(lift, nose-up moment) of each surface at body angle alpha."""
    L = [lattice(g) for g in grids]
    A, B, C, N = (np.concatenate([q[i] for q in L]) for i in range(4))
    U = V * np.array([math.cos(alpha), 0, math.sin(alpha)])
    G = np.linalg.solve((horseshoes(C, A, B) * N[:, None]).sum(2), -(N @ U))
    mid = .5 * (A + B)
    F = rho * G[:, None] * np.cross(U + np.einsum("nmk,m->nk", horseshoes(mid, A, B), G), B - A)
    out, i = [], 0
    for q in L:
        k = len(q[0])
        f, r = F[i:i + k], mid[i:i + k] - np.array([x_cg, 0, 0])
        i += k
        out.append((f[:, 2].sum() * math.cos(alpha) - f[:, 0].sum() * math.sin(alpha), (r[:, 2] * f[:, 0] - r[:, 0] * f[:, 2]).sum()))
    return np.array(out)


def cruise_trim(c: dict, hull, x_le: float, x_cg: float, weight: float) -> Dict[str, float]:
    """Body angle for level flight, moment left for the vanes, and static margin.  Stations in mm, weight in N."""
    w, q, V, rho = c["wing"], c["tail"], c["cruise"]["V"], c["loads"]["rho"]
    ch, qd = w["chord"] / 1000, .5 * rho * V * V
    a, b = q["x_duct"]
    grids = [wing_grid(x_le / 1000, ch, w["span"] / 1000, lambda f: camber(w["naca"], f)[0],
                       math.radians(w["incidence"]), w["x_frac_spar"]),
             ring_grid(a / 1000, (b - a) / 1000, q["r_duct_in"] / 1000)]
    s = np.linspace(0, hull.h["L"], 400)
    area = np.array([math.pi * hull.r(v) ** 2 for v in s])
    vol = float(((area[1:] + area[:-1]) / 2 * np.diff(s)).sum()) * 1e-9
    base = math.pi * (hull.h["r_end"] / 1000) ** 2 * (hull.h["L"] - x_cg) / 1000
    k_hull = 2 * qd * 0.9 * (vol - base)          # closed by the flow that leaves the duct hub

    def total(al):
        t = loads(grids, al, x_cg / 1000, V, rho)
        return t[:, 0].sum(), t[:, 1].sum() + k_hull * al, t

    a1, a2 = -.10, .20
    l1, l2 = total(a1)[0], total(a2)[0]
    al = a1 + (weight - l1) / (l2 - l1) * (a2 - a1)
    L, M, t = total(al)
    L2, M2, _ = total(al + .02)
    return dict(alpha=math.degrees(al), M=M, M_wing=t[0, 1], M_duct=t[1, 1], M_hull=k_hull * al, L_duct=t[1, 0],
                static_margin=-(M2 - M) / (L2 - L) / ch)
