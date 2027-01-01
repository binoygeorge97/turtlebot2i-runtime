"""The simple model to beat: a dead time, then a first-order lag, per channel.

    y[k+1] = a * y[k] + (1 - a) * (gain * u[k - delay] + offset)

with one such line for the forward speed and one for the turn rate. "a" is
exp(-DT / time constant). It is fitted so that the model, run on the commands
alone from the first step of each run (a simulation, not a one-step
prediction), comes as close as it can to what the robot did. For a given delay
and time constant the model is linear in gain and offset, so those two come
from least squares and the other two from a grid.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass

import numpy as np

from drive_logs import DT, Run


@dataclass
class Channel:
    delay_steps: int = 0
    time_constant_s: float = 0.0   # 0 = no lag
    gain: float = 1.0
    offset: float = 0.0

    @property
    def a(self) -> float:
        return float(np.exp(-DT / self.time_constant_s)) if self.time_constant_s > 0 else 0.0


@dataclass
class FittedModel:
    v: Channel
    w: Channel

    def to_dict(self) -> dict:
        return {"v": asdict(self.v), "w": asdict(self.w)}


KINEMATICS_ONLY = FittedModel(Channel(), Channel())  # the robot does what it is told, at once


def _delayed(u: np.ndarray, delay: int, before: np.ndarray | None = None) -> np.ndarray:
    """u shifted late by `delay` steps. `before` are the commands that came
    just before u[0] (at least `delay` of them), zeros if not given."""
    if delay == 0:
        return u
    head = np.zeros(delay) if before is None else np.asarray(before)[-delay:]
    return np.concatenate([head, u[:-delay]]) if delay < len(u) else np.resize(head, len(u))


def _lag(drive: np.ndarray, a: float, y0: float) -> np.ndarray:
    """out[k] is the state after step k: out[k] = a * out[k-1] + (1-a) * drive[k]."""
    out = np.empty(len(drive))
    y = y0
    for k, d in enumerate(drive):
        y = a * y + (1.0 - a) * d
        out[k] = y
    return out


def _moving(u: np.ndarray) -> np.ndarray:
    """1 where anything is being asked of the robot, else 0. u is (n, 2)."""
    return (np.abs(u).sum(axis=1) > 0).astype(float)


def simulate_channel(ch: Channel, u: np.ndarray, moving: np.ndarray, y0: float = 0.0,
                     u_before: np.ndarray | None = None,
                     moving_before: np.ndarray | None = None) -> np.ndarray:
    """Predictions for the steps after each command: out[k] is y[k+1].

    The offset counts only while something is asked for, so a robot that is
    told nothing stands still.
    """
    drive = (ch.gain * _delayed(u, ch.delay_steps, u_before) +
             ch.offset * _delayed(moving, ch.delay_steps, moving_before))
    return _lag(drive, ch.a, y0)


def simulate(model: FittedModel, u: np.ndarray, y0: np.ndarray | None = None,
             u_before: np.ndarray | None = None) -> np.ndarray:
    """(n, 2) predictions of y[k+1] for k = 0..n-1 from the commands u[0..n-1].

    y0 is y[0]; u_before are the commands just before u[0] (zeros if not given).
    """
    y0 = np.zeros(2) if y0 is None else y0
    moving = _moving(u)
    moving_before = None if u_before is None else _moving(u_before)
    cols = []
    for i, ch in enumerate((model.v, model.w)):
        cols.append(simulate_channel(ch, u[:, i], moving, float(y0[i]),
                                     None if u_before is None else u_before[:, i], moving_before))
    return np.stack(cols, axis=1)


def commands_vary(runs: list[Run], index: int) -> bool:
    """False when the command, whenever it is not zero, is always the same
    value. Then a gain cannot be told from an offset, and only the gain is fitted."""
    values = np.concatenate([run.u[:, index][_moving(run.u) > 0] for run in runs])
    return bool(len(values)) and float(np.ptp(values)) > 0.02 * float(np.max(np.abs(values)))


def fit_channel(runs: list[Run], index: int, max_delay: int = 15,
                time_constants: np.ndarray | None = None,
                with_offset: bool | None = None) -> tuple[Channel, float]:
    """Best delay, time constant, gain and offset for one channel; and its RMS error."""
    if with_offset is None:
        with_offset = commands_vary(runs, index)
    if time_constants is None:
        time_constants = np.concatenate([[0.0], np.arange(0.02, 0.61, 0.01)])
    best: tuple[float, Channel] | None = None
    for delay in range(max_delay + 1):
        for tau in time_constants:
            a = float(np.exp(-DT / tau)) if tau > 0 else 0.0
            cols_u, cols_1, targets = [], [], []
            for run in runs:
                u = run.u[:-1, index]
                moving = _delayed(_moving(run.u[:-1]), delay)
                cols_u.append(_lag(_delayed(u, delay), a, 0.0))
                cols_1.append(_lag(moving, a, 0.0))
                targets.append(run.y[1:, index])
            A = np.stack([np.concatenate(cols_u), np.concatenate(cols_1)], axis=1)
            t = np.concatenate(targets)
            if not with_offset:
                A = A[:, :1]
            sol, *_ = np.linalg.lstsq(A, t, rcond=None)
            rms = float(np.sqrt(np.mean((A @ sol - t) ** 2)))
            if best is None or rms < best[0]:
                offset = float(sol[1]) if with_offset else 0.0
                best = (rms, Channel(delay, float(tau), float(sol[0]), offset))
    assert best is not None
    return best[1], best[0]


def fit(runs: list[Run]) -> tuple[FittedModel, dict]:
    v, v_rms = fit_channel(runs, 0)
    w, w_rms = fit_channel(runs, 1)
    return FittedModel(v, w), {"v_rms_m_s": v_rms, "w_rms_rad_s": w_rms}


class FittedSimulator:
    """A FittedModel in the shape evaluate.py scores (see there)."""

    def __init__(self, model: FittedModel, average: int = 5):
        self.model = model
        self.average = average  # gyro samples averaged for the turn rate "now"

    def rollout(self, u_hist: np.ndarray, y_hist: np.ndarray, u_future: np.ndarray) -> np.ndarray:
        out = np.empty_like(u_future)
        for b in range(len(u_future)):
            y0 = np.array([y_hist[b, -1, 0], y_hist[b, -self.average:, 1].mean()])
            out[b] = simulate(self.model, u_future[b], y0, u_hist[b])
        return out
