"""detail/shell_fe.py -- small linear shell finite-element model with buckling.

Flat triangles: constant-strain membrane plus a DSG3 thick-plate element with
stabilised shear.  Six unknowns per node: displacements x, y, z, then rotations.
Isotropic material.  Units: N, mm, MPa.  Meant for comparing layouts.
"""
from __future__ import annotations

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as spl


def _triangle(X, t, E, nu, stress=None):
    """Stiffness and membrane stress matrix, or with `stress` the geometric stiffness."""
    e1, n = X[1] - X[0], np.cross(X[1] - X[0], X[2] - X[0])
    A2 = np.linalg.norm(n)
    e1, n = e1 / np.linalg.norm(e1), n / A2
    R = np.array([e1, np.cross(n, e1), n])
    x = (X - X[0]) @ R.T
    (a, b), (c, d) = x[1, :2], x[2, :2]
    A = A2 / 2
    T = np.kron(np.eye(6), R)
    dN = np.array([[b - d, d, -b], [c - a, -c, a]]) / A2
    if stress is not None:
        S = np.array([[stress[0], stress[2]], [stress[2], stress[1]]])
        K = np.zeros((18, 18))
        K[2::6, 2::6] = dN.T @ S @ dN * A * t
        return T.T @ K @ T
    C = E / (1 - nu ** 2) * np.array([[1, nu, 0], [nu, 1, 0], [0, 0, (1 - nu) / 2]])
    Bm, Bb, Bs = np.zeros((3, 18)), np.zeros((3, 18)), np.zeros((2, 18))
    gap = [np.array([[A, 0], [0, A]]), np.array([[a * d, b * d], [-a * c, -b * c]]) / 2,
           np.array([[-b * c, -b * d], [a * c, a * d]]) / 2]
    for i in range(3):
        k = 6 * i
        nx, ny = dN[:, i]
        Bm[:, k], Bm[:, k + 1] = (nx, 0, ny), (0, ny, nx)
        Bb[:, k + 4], Bb[:, k + 3] = (nx, 0, ny), (0, -ny, -nx)
        Bs[:, k + 2] = dN[:, i]
        Bs[:, k + 4], Bs[:, k + 3] = gap[i][:, 0] / A2, -gap[i][:, 1] / A2
    h2 = max(a * a + b * b, c * c + d * d, (a - c) ** 2 + (b - d) ** 2)
    G = E / 2 / (1 + nu)
    K = (A * t * Bm.T @ C @ Bm + A * t ** 3 / 12 * Bb.T @ C @ Bb
         + A * G * 5 / 6 * t ** 3 / (t * t + 0.1 * h2) * Bs.T @ Bs)
    K[[5, 11, 17], [5, 11, 17]] += 1e-3 * E * t * A             # drilling
    return T.T @ K @ T, C @ Bm @ T


class Shell:
    def __init__(self, E: float, nu: float):
        self.E, self.nu = E, nu
        self.nodes, self.tris, self.beams = [], [], []

    def node(self, x, y, z) -> int:
        self.nodes.append((x, y, z))
        return len(self.nodes) - 1

    def quad(self, a, b, c, d, t, flip=False):
        self.tris += [((a, b, d), t), ((b, c, d), t)] if flip else [((a, b, c), t), ((a, c, d), t)]

    def beam_y(self, i, j, EI):
        """Tube along y that slides in its sleeve: bending and a little torsion, no axial force."""
        self.beams.append((i, j, EI))

    def _assemble(self, stress=None):
        X = np.array(self.nodes, float)
        rows, cols, vals, S = [], [], [], []
        for k, (e, t) in enumerate(self.tris):
            K = _triangle(X[list(e)], t, self.E, self.nu, None if stress is None else stress[k])
            if stress is None:
                K, s = K
                S.append(s)
            dof = np.concatenate([np.arange(6) + 6 * n for n in e])
            rows.append(np.repeat(dof, 18))
            cols.append(np.tile(dof, 18))
            vals.append(K.ravel())
        for i, j, EI in self.beams if stress is None else []:
            L = abs(X[j, 1] - X[i, 1])
            Z = np.zeros((12, 12))
            for u, th, g in ((2, 3, 1), (0, 5, -1)):
                ix = [u, th, 6 + u, 6 + th]
                Z[np.ix_(ix, ix)] += EI / L ** 3 * np.array(
                    [[12, 6 * L * g, -12, 6 * L * g], [6 * L * g, 4 * L * L, -6 * L * g, 2 * L * L],
                     [-12, -6 * L * g, 12, -6 * L * g], [6 * L * g, 2 * L * L, -6 * L * g, 4 * L * L]])
            Z[np.ix_([4, 10], [4, 10])] += 0.1 * EI / L * np.array([[1, -1], [-1, 1]])
            dof = np.concatenate([np.arange(6) + 6 * i, np.arange(6) + 6 * j])
            rows.append(np.repeat(dof, 12))
            cols.append(np.tile(dof, 12))
            vals.append(Z.ravel())
        N = 6 * len(X)
        K = sp.csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), (N, N))
        return K if stress is not None else (K, S)

    def factor(self, fixed):
        """Factorise with the listed unknowns held; solve() and buckling() then use this support."""
        self.K, self.S = self._assemble()
        self.free = np.setdiff1d(np.arange(self.K.shape[0]), fixed)
        self.Kf = self.K[self.free][:, self.free]
        self.lu = spl.splu(self.Kf.tocsc())

    def solve(self, F):
        u = np.zeros(self.K.shape[0])
        u[self.free] = self.lu.solve(F[self.free])
        return u

    def buckling(self, u) -> float:
        """Factor on the load behind `u` at which the shell first buckles."""
        s = [b @ u[np.concatenate([np.arange(6) + 6 * n for n in e])] for b, (e, _) in zip(self.S, self.tris)]
        Kg = self._assemble(s)[self.free][:, self.free]
        inv = spl.LinearOperator(self.Kf.shape, matvec=self.lu.solve)
        return 1 / spl.eigsh(-Kg, k=4, M=self.Kf, Minv=inv, which="LA", return_eigenvectors=False).max()
