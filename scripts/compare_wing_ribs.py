#!/usr/bin/env python3
"""Compare rib layouts of the printed wing with a shell model of one half (ADR-0031). Takes about 6 minutes.

The spar line, skins, web, end faces and ribs are modelled. The wire slot, servo pocket,
aileron and root cut-out are not.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np
import yaml
from scipy.ndimage import minimum_filter

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from conceptual_design.detail.shell_fe import Shell  # noqa: E402

X0, X1, NX = 0.012, 0.93, 48           # chordwise extent of the hollow cell and its mesh


def skin_z(w, f):
    """Upper and lower skin height (z down) of the NACA 4-digit section."""
    M, P, T = (int(q) / d for q, d in ((w["naca"][0], 100), (w["naca"][1], 10), (w["naca"][2:], 100)))
    y = 5 * T * (.2969 * math.sqrt(f) - .126 * f - .3516 * f ** 2 + .2843 * f ** 3 - .1036 * f ** 4)
    c = M / P ** 2 * (2 * P * f - f * f) if f < P else M / (1 - P) ** 2 * (1 - 2 * P + 2 * P * f - f * f)
    return -(c + y) * w["chord"], -(c - y) * w["chord"]


def half_wing(cfg, geodetic, pitch, t_skin, t_rib):
    w, mat = cfg["wing"], cfg["materials"]
    m = Shell(mat["LW-ASA"]["E"], 0.35)
    h = (X1 - X0) * w["chord"] / NX
    ny = 2 * round((w["span"] / 2 - 53) / h / 2)
    ns = round((w["x_frac_spar"] - X0) / (X1 - X0) * NX)
    z = [skin_z(w, X0 + (X1 - X0) * i / NX) for i in range(NX + 1)]
    U, L = ([[m.node(i * h, j * h, z[i][k]) for j in range(ny + 1)] for i in range(NX + 1)] for k in (0, 1))
    mid = [m.node(ns * h, j * h, sum(z[ns]) / 2) for j in range(ny + 1)]
    for i in range(NX):
        for j in range(ny):
            for g in (U, L):
                m.quad(g[i][j], g[i + 1][j], g[i + 1][j + 1], g[i][j + 1], t_skin, (i + j) % 2)
        for j in (0, ny):
            m.quad(U[i][j], U[i + 1][j], L[i + 1][j], L[i][j], w["t_face"])
    for j in range(ny):
        for i, t in ((0, 0.9), (NX, 1.5)):                       # solid nose and tail of the section
            m.quad(U[i][j], U[i][j + 1], L[i][j + 1], L[i][j], t)
        for a, b in ((U[ns], mid), (mid, L[ns])):
            m.quad(a[j], a[j + 1], b[j + 1], b[j], 1.0)
        m.beam_y(mid[j], mid[j + 1], mat["CFRP"]["E"] * math.pi / 64 * (8 ** 4 - 6 ** 4))
    k = round(pitch / h)
    if geodetic:
        for s in (1, -1):
            for c in range(-3 * NX, ny + 3 * NX, k):
                for i in range(NX):
                    a, b = c + s * (i - NX // 2), c + s * (i + 1 - NX // 2)
                    if min(a, b) >= 0 and max(a, b) <= ny:
                        m.quad(U[i][a], U[i + 1][b], L[i + 1][b], L[i][a], t_rib)
    else:
        for c in range(k, ny - 2, k):
            jj = [[min(max(c + round(q / h + 2), 0), ny) for q in z[i]] for i in range(NX + 1)]
            for i in range(NX):
                m.quad(U[i][jj[i][0]], U[i + 1][jj[i + 1][0]], L[i + 1][jj[i + 1][1]], L[i][jj[i][1]], t_rib)
    return m, U, L, mid, ns, ny, h


def study(cfg, mass, geodetic, pitch, t_skin, t_rib):
    w, ld = cfg["wing"], cfg["loads"]
    m, U, L, mid, ns, ny, h = half_wing(cfg, geodetic, pitch, t_skin, t_rib)
    X = np.array(m.nodes)
    N = 6 * len(X)
    root = [6 * n + q for n in np.flatnonzero(X[:, 1] < 1e-6) for q in range(6)]
    q = 0.5 * ld["rho"] * ld["V_max"] ** 2 * 1e-6
    strip = [h * (0.5 if j == ny else 1) for j in range(ny + 1)]

    # pitching moment as shear flow round the section, so that it dents nothing
    F = np.zeros(N)
    loop = ([(U[i], U[i + 1]) for i in range(NX)] + [(U[NX], L[NX])]
            + [(L[i + 1], L[i]) for i in range(NX)] + [(L[0], U[0])])
    area = abs(sum(X[a[0], 0] * X[b[0], 2] - X[b[0], 0] * X[a[0], 2] for a, b in loop)) / 2
    for j in range(1, ny + 1):
        for a, b in loop:
            f = (X[b[j]] - X[a[j]]) * abs(ld["Cm0"]) * q * w["chord"] ** 2 * strip[j] / (2 * area) / 2
            for n in (a[j], b[j]):
                F[6 * n:6 * n + 3] += f
    m.factor(root)
    u = m.solve(F)
    tip = [u[6 * U[i][ny] + 2] + u[6 * L[i][ny] + 2] for i in (0, NX)]
    twist = abs(math.degrees((tip[1] - tip[0]) / 2 / (NX * h)))
    v_buckle = ld["V_max"] * math.sqrt(m.buckling(u))

    F = np.zeros(N)                                              # 1 g lift on the spar line
    for j in range(1, ny + 1):
        F[6 * mid[j] + 2] = -mass * ld["g"] / w["span"] * strip[j]
    n_buckle = m.buckling(m.solve(F))

    F = np.zeros(N)                                              # suction q on the upper skin, spar line held
    for i in range(1, NX):
        F[[6 * U[i][j] + 2 for j in range(1, ny)]] = -q * h * h
    m.factor(sorted({*root, *(6 * n + k for n in (*mid, *U[ns], *L[ns]) for k in range(6))}))
    u = m.solve(F)
    d = np.array([[-u[6 * n + 2] for n in row] for row in U])
    k = round(50 / h)
    ripple = (d - minimum_filter(d, k))[4:-4, k:-k].max()
    grams = sum(np.linalg.norm(np.cross(X[b] - X[a], X[c] - X[a])) / 2 * t for (a, b, c), t in m.tris) * (
        cfg["materials"]["LW-ASA"]["rho"] / 1000)
    return grams, twist, ripple, v_buckle, n_buckle


def main():
    cfg = yaml.safe_load((ROOT / "config/detail_design.yaml").read_text())
    mass = json.loads((ROOT / "out/detail/summary.json").read_text())["M"]
    print(f"{'layout':32s}{'2 halves g':>11s}{'twist deg':>11s}{'ripple mm':>11s}{'torsion m/s':>13s}{'bending g':>11s}")
    for name, *a in (("parallel leaning ribs", False, 47, .5, .6), ("parallel, 0.6 skin", False, 47, .6, .6),
                     ("geodetic 50 mm", True, 50, .5, .5), ("geodetic 60 mm, 0.4 skin", True, 60, .4, .5)):
        g, tw, r, v, n = study(cfg, mass, *a)
        print(f"{name:32s}{2 * g:11.0f}{tw:11.2f}{r:11.2f}{v:13.0f}{n:11.2f}", flush=True)


if __name__ == "__main__":
    main()
