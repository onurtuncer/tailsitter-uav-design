"""The shell element against two textbook plates, 60 x 60 x 0.5 mm."""
import math

import numpy as np
import pytest

from conceptual_design.detail.shell_fe import Shell

E, NU, A, T, N = 700.0, 0.35, 60.0, 0.5, 12
D = E * T ** 3 / 12 / (1 - NU ** 2)


@pytest.fixture()
def plate():
    m = Shell(E, NU)
    g = [[m.node(A * i / N, A * j / N, 0) for j in range(N + 1)] for i in range(N + 1)]
    for i in range(N):
        for j in range(N):
            m.quad(g[i][j], g[i + 1][j], g[i + 1][j + 1], g[i][j + 1], T, (i + j) % 2)
    edge = [g[i][j] for i in range(N + 1) for j in range(N + 1) if i in (0, N) or j in (0, N)]
    return m, g, edge


def test_clamped_plate_under_pressure(plate):
    m, _, edge = plate
    m.factor([6 * n + k for n in edge for k in range(6)])
    F = np.zeros(m.K.shape[0])
    F[2::6] = 1e-3 * (A / N) ** 2
    assert m.solve(F)[2::6].max() == pytest.approx(0.00126 * 1e-3 * A ** 4 / D, rel=0.03)


def test_hinged_plate_buckles_in_compression(plate):
    m, g, edge = plate
    mid = g[N // 2][N // 2]
    m.factor([6 * n + 2 for n in edge] + [6 * mid, 6 * mid + 1, 6 * g[N][N // 2] + 1])
    F = np.zeros(m.K.shape[0])
    for j in range(N + 1):
        f = A / N * T * (0.5 if j in (0, N) else 1)
        F[6 * g[0][j]], F[6 * g[N][j]] = f, -f
    assert m.buckling(m.solve(F)) == pytest.approx(4 * math.pi ** 2 * D / (T * A * A), rel=0.03)
