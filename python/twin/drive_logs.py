"""Reads the drive program's --log files as data for identifying the robot.

One step is one packet from the base: 20 ms. For every step a run has

    u = (v_cmd, w_cmd)   what the controller handed to the wheel corrections
                         (the log's v_target_mm_s, w_target_deg_s), m/s and rad/s
    y = (v, w)           what the robot did: forward speed from the two encoders
                         and turn rate from the gyro heading, m/s and rad/s

so a model of the robot is a map from the commands so far to y, and the pose
follows from y by adding up. The wheel speeds and the turn rate the encoders
alone would give are kept too (left, right, w_enc).

Needs numpy only. The log is cumulative within one start of the drive program,
so a file can hold several moves; the run index says which one is the run.
"""

from __future__ import annotations

import csv
import os
from dataclasses import dataclass, field

import numpy as np

DT = 0.02            # seconds per step: the base's packet period
WHEEL_BASE_M = 0.230  # kobuki::kWheelBaseM


@dataclass
class Run:
    name: str
    u: np.ndarray        # (n, 2) v_cmd m/s, w_cmd rad/s
    y: np.ndarray        # (n, 2) v m/s, w rad/s (gyro)
    left: np.ndarray     # (n,) m/s
    right: np.ndarray    # (n,) m/s
    w_enc: np.ndarray    # (n,) rad/s, from the encoders alone
    heading: np.ndarray  # (n,) rad, gyro heading, starts at 0
    kind: np.ndarray     # (n,) the log's "kind" letter
    info: dict = field(default_factory=dict)

    def __len__(self) -> int:
        return len(self.u)

    @property
    def seconds(self) -> float:
        return len(self) * DT


def read_log(path: str) -> dict[int, dict[str, np.ndarray]]:
    """The rows of one log file, split by the "move" column."""
    moves: dict[int, dict[str, list]] = {}
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            cols = moves.setdefault(int(row["move"]), {})
            for key, value in row.items():
                cols.setdefault(key, []).append(value)
    out = {}
    for move, cols in moves.items():
        arrays = {}
        for key, values in cols.items():
            try:
                arrays[key] = np.asarray(values, dtype=np.float64)
            except ValueError:
                arrays[key] = np.asarray(values)
        out[move] = arrays
    return out


def run_from_rows(name: str, rows: dict[str, np.ndarray], info: dict | None = None) -> Run:
    base_ms = rows["base_ms"].astype(np.int64)
    steps = np.diff(base_ms) % 65536
    info = dict(info or {})
    if len(steps) and np.any(steps != 20):
        # A lost packet would shift everything after it by one step. In the
        # stop after a move (kind f, the robot already at rest) the rows from
        # the gap on are dropped; anywhere else the run is refused.
        gap = int(np.argmax(steps != 20)) + 1
        if np.any(rows["kind"][gap - 1:] != "f"):
            raise ValueError(f"{name}: {int(np.sum(steps != 20))} base steps are not 20 ms")
        info["rows_dropped_after_gap"] = len(base_ms) - gap
        rows = {key: values[:gap] for key, values in rows.items()}
    left = rows["left_mm_s"] / 1000.0
    right = rows["right_mm_s"] / 1000.0
    heading = np.deg2rad(rows["gyro_heading_deg"])
    heading = np.unwrap(heading)
    heading = heading - heading[0]
    # The turn rate that adds up to the logged heading exactly. The heading is
    # logged to 0.01 degrees, so one sample is coarse (0.5 deg/s steps); the
    # error has no drift.
    w = np.diff(heading, prepend=heading[0]) / DT
    u = np.stack([rows["v_target_mm_s"] / 1000.0, np.deg2rad(rows["w_target_deg_s"])], axis=1)
    y = np.stack([0.5 * (left + right), w], axis=1)
    return Run(name=name, u=u, y=y, left=left, right=right,
               w_enc=(right - left) / WHEEL_BASE_M, heading=heading,
               kind=rows["kind"], info=info)


def load_indexed_runs(folder: str, index: str) -> dict[str, Run]:
    """Every run listed in a run index (runs_index*.csv), by its run name."""
    runs: dict[str, Run] = {}
    files: dict[str, dict] = {}
    with open(os.path.join(folder, index), newline="") as f:
        for entry in csv.DictReader(f):
            path = os.path.join(folder, entry["file"])
            if path not in files:
                files[path] = read_log(path)
            rows = files[path][int(entry["move_in_file"])]
            runs[entry["run"]] = run_from_rows(entry["run"], rows, dict(entry))
    return runs


def load_log_moves(path: str, prefix: str | None = None) -> dict[str, Run]:
    """Every move of one log file as its own run (for logs without an index)."""
    prefix = prefix or os.path.splitext(os.path.basename(path))[0]
    return {f"{prefix}#{move}": run_from_rows(f"{prefix}#{move}", rows)
            for move, rows in read_log(path).items()}


def pose_steps(v: np.ndarray, w: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Adds speeds up to a pose, starting at the origin pointing along x.

    Returns x, y, heading after each step (same length as v).
    """
    heading = np.cumsum(w) * DT
    before = heading - w * DT
    x = np.cumsum(v * np.cos(before)) * DT
    y = np.cumsum(v * np.sin(before)) * DT
    return x, y, heading
