"""The LQR gain and its cost-to-go, as src/control/path_follower.cpp works them out.

Used for two things: LQR itself as a controller to compare with, and the
price of what lies beyond the end of a training drive (x' P x, the same
"rest" MPC adds after its 6 s).
"""

from __future__ import annotations

import numpy as np

from settings import DT, Settings


def solve(v: float, curvature: float, dt: float, q_y: float, q_th: float, r: float):
    """(k_y, k_th), (p11, p12, p22): the discrete Riccati equation, iterated."""
    c = v * curvature * curvature
    aa = -v * c
    f1 = 1.0 + aa * dt * dt / 2.0
    f2 = dt + aa * dt ** 3 / 6.0
    A = np.array([[f1, v * f2], [-c * f2, f1]])
    B = np.array([[v * dt * dt / 2.0], [f2]])
    Q = np.diag([q_y * dt, q_th * dt])
    R = r * dt
    P = Q.copy()
    K = np.zeros((1, 2))
    for _ in range(20000):
        K = (B.T @ P @ A) / (R + (B.T @ P @ B).item())
        new = Q + A.T @ P @ (A - B @ K)
        new = 0.5 * (new + new.T)
        done = np.max(np.abs(new - P)) <= 1e-10 * max(new[0, 0], new[1, 1])
        P = new
        if done:
            break
    return (float(K[0, 0]), float(K[0, 1])), (float(P[0, 0]), float(P[0, 1]), float(P[1, 1]))


class LqrTable:
    """Gains and cost-to-go for every curvature, by interpolation in |curvature|."""

    def __init__(self, s: Settings, points: int = 25):
        self.s = s
        self.grid = np.linspace(0.0, s.max_curvature * 1.05, points)
        rows = [solve(s.speed, k, DT, s.q_y, s.q_th, s.r) for k in self.grid]
        self.gains = np.array([g for g, _ in rows])        # (points, 2)
        self.costs = np.array([p for _, p in rows])        # (points, 3)

    def gain(self, curvature: np.ndarray) -> np.ndarray:
        k = np.abs(np.asarray(curvature, dtype=np.float64))
        return np.stack([np.interp(k, self.grid, self.gains[:, i]) for i in range(2)], axis=-1)

    def cost_to_go(self, curvature: np.ndarray) -> np.ndarray:
        k = np.abs(np.asarray(curvature, dtype=np.float64))
        return np.stack([np.interp(k, self.grid, self.costs[:, i]) for i in range(3)], axis=-1)
