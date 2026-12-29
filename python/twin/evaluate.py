"""Scores a model of the robot on runs it was not fitted to.

The test is a simulation, not a one-step prediction. At many moments of a run
the model is shown the last WARMUP steps of commands and of what the robot
did, then only the commands for the next 6 s, and has to say what the robot
does. Its speeds are added up to a pose and compared with the pose the log's
own speeds add up to, 1, 2 and 6 s ahead (50, 100 and 300 steps; 6 s is as
far as MPC plans).

A model is anything with

    rollout(u_hist, y_hist, u_future) -> y_future

for batches: u_hist (B, W, 2) are the commands of steps k-W .. k-1, y_hist
(B, W+1, 2) what the robot did at steps k-W .. k, u_future (B, N, 2) the
commands of steps k .. k+N-1, and the answer (B, N, 2) is y at k+1 .. k+N.
"""

from __future__ import annotations

import numpy as np

from drive_logs import DT, Run

WARMUP = 50
HORIZONS = (50, 100, 300)


def windows(run: Run, horizon: int, stride: int, warmup: int = WARMUP, from_rest_only: bool = False):
    """Stacked (u_hist, y_hist, u_future, y_future) for every start in a run.

    A run begins at rest, so the time before its first step counts as
    standing still with nothing asked for. That lets the first window start
    at the first command, which is where setting off from rest gets tested.
    """
    u = np.concatenate([np.zeros((warmup, 2)), run.u])
    y = np.concatenate([np.zeros((warmup, 2)), run.y])
    starts = np.arange(warmup, len(u) - horizon, stride)
    if from_rest_only:
        starts = starts[:1]
    if len(starts) == 0:
        empty = np.zeros((0, 0, 2))
        return empty, empty, empty, empty
    u_hist = np.stack([u[k - warmup:k] for k in starts])
    y_hist = np.stack([y[k - warmup:k + 1] for k in starts])
    u_fut = np.stack([u[k:k + horizon] for k in starts])
    y_fut = np.stack([y[k + 1:k + horizon + 1] for k in starts])
    return u_hist, y_hist, u_fut, y_fut


def pose(y: np.ndarray):
    """(B, N, 2) speeds -> x, y, heading after each step, from the origin."""
    heading = np.cumsum(y[..., 1], axis=-1) * DT
    before = heading - y[..., 1] * DT
    x = np.cumsum(y[..., 0] * np.cos(before), axis=-1) * DT
    side = np.cumsum(y[..., 0] * np.sin(before), axis=-1) * DT
    return x, side, heading


def score(model, runs: list[Run], horizons=HORIZONS, stride: int = 10,
          from_rest_only: bool = False) -> dict:
    """RMS and worst-in-20 errors of the predicted pose at each horizon.

    from_rest_only: score only the window that starts at each run's first
    command, where the robot sets off from rest.
    """
    longest = max(horizons)
    pos_err, head_err, v_err, w_err = [], [], [], []
    for run in runs:
        u_hist, y_hist, u_fut, y_fut = windows(run, longest, stride, from_rest_only=from_rest_only)
        if len(u_hist) == 0:
            continue
        y_pred = model.rollout(u_hist, y_hist, u_fut)
        px, py, ph = pose(y_pred)
        tx, ty, th = pose(y_fut)
        pos_err.append(np.hypot(px - tx, py - ty))
        head_err.append(ph - th)
        v_err.append(y_pred[..., 0] - y_fut[..., 0])
        w_err.append(y_pred[..., 1] - y_fut[..., 1])
    pos = np.concatenate(pos_err)
    head = np.concatenate(head_err)
    out = {"windows": int(len(pos)),
           "v_rms_mm_s": float(np.sqrt(np.mean(np.concatenate(v_err) ** 2)) * 1000.0),
           "w_rms_deg_s": float(np.rad2deg(np.sqrt(np.mean(np.concatenate(w_err) ** 2))))}
    for n in horizons:
        out[f"pos_rms_mm@{n}"] = float(np.sqrt(np.mean(pos[:, n - 1] ** 2)) * 1000.0)
        out[f"pos_p95_mm@{n}"] = float(np.percentile(pos[:, n - 1], 95) * 1000.0)
        out[f"head_rms_deg@{n}"] = float(np.rad2deg(np.sqrt(np.mean(head[:, n - 1] ** 2))))
        out[f"head_p95_deg@{n}"] = float(np.rad2deg(np.percentile(np.abs(head[:, n - 1]), 95)))
    return out


def table(rows: dict[str, dict], horizons=HORIZONS) -> str:
    head = f"{'model':<28}" + "".join(f"  pos mm @{n * DT:.0f}s  head deg @{n * DT:.0f}s" for n in horizons)
    lines = [head, "-" * len(head)]
    for name, s in rows.items():
        lines.append(f"{name:<28}" + "".join(
            f"  {s[f'pos_rms_mm@{n}']:10.1f}  {s[f'head_rms_deg@{n}']:12.2f}" for n in horizons))
    return "\n".join(lines)
