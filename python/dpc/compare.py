#!/usr/bin/env python3
"""Drives the paths the robot has driven, with every controller, on every robot model.

usage: compare.py --twin FOLDER --out DIR [--dpc LABEL=FILE ...] [--models DIR] [--noisy 8]

The controllers: LQR, MPC, MPC told of the turning lag (0.26 s), and each
controller trained by python/dpc/train_dpc.py that is named with --dpc. MPC
is driven by its network copy (models/path_policy_mpc.txt), which on the
robot and in simulation was never more than 0.4 mm from MPC itself; that
saves writing MPC's solver a second time.

The paths, each from rest with keen weights, as driven on 2026-12-27:

    line15   2 m line, 10 cm to the right, swing held to 15 degrees
    line8    the same, swing held to 8 degrees
    open     1.5 m line, 10 cm to the right, no swing limit (40 degrees)
    curve    30 cm, a 45 degree arc of 1 m radius to the right, 30 cm

The robot models: every twin in FOLDER, and "kinematics only". A controller
that is good only on the model it was trained through has learned that
model's mistakes; this is where it shows.

Each drive is done once on the model as it is, and --noisy times with what
the models leave unexplained added (plants.Wobble).

Writes DIR/compare.json and prints the tables. Draws DIR/dpc_compare.png if
matplotlib is there.
"""

from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np
import torch

import paths
import plants
import policies
import rollout
from lqr import LqrTable
from settings import DT, Settings

CASES = {   # name: (path, start e_y, swing limit, words)
    "line15": (lambda: paths.line(2.0), 0.10, 15.0, "2 m line 10 cm to the right, swing up to 15"),
    "line8": (lambda: paths.line(2.0), 0.10, 8.0, "2 m line 10 cm to the right, swing up to 8"),
    "open": (lambda: paths.line(1.5), 0.10, 40.0, "1.5 m line 10 cm to the right, no swing limit"),
    "curve": (lambda: paths.line_arc_line(0.3, 1.0, -45.0, 0.3), 0.0, 40.0,
              "30 cm, 45 degree arc of 1 m radius to the right, 30 cm"),
}


class MaskedWobble(plants.Wobble):
    """Wobble for some robots of the batch only."""

    def __init__(self, rng: torch.Generator, on: torch.Tensor):
        super().__init__(rng)
        self.on = on[:, None]

    def start(self, batch: int) -> None:
        super().start(batch)
        self.n = self.n * self.on

    def step(self) -> torch.Tensor:
        return super().step() * self.on


def measure(trace: dict, column: int, start_e_y: float) -> dict:
    """What extras/astra_drive/path_log.py reads off a log, for one drive."""
    n = int(trace["driving"][:, column].sum())
    e_y = trace["e_y"][:n, column].astype(np.float64)
    e_th = np.rad2deg(trace["e_th"][:n, column].astype(np.float64))
    share = trace["share"][:n, column]
    along = trace["along"][:n, column]
    out = {"seconds": n * DT, "swing_deg": float(np.abs(e_th).max()),
           "largest_mm": float(np.abs(e_y).max() * 1000.0), "end_mm": float(e_y[-1] * 1000.0),
           "end_deg": float(e_th[-1]), "at_limit_s": float((np.abs(share) > 0.98).sum() * DT),
           "busy": float(np.abs(np.diff(share)).mean())}
    if abs(start_e_y) >= 0.01:
        inside = np.abs(e_y) < 0.01
        last_out = int(np.nonzero(~inside)[0].max())
        out["within_1cm_cm"] = float(along[min(last_out + 1, n - 1)] * 100.0)
        out["within_1cm_s"] = (last_out + 1) * DT
        other_side = e_y[np.sign(e_y) != np.sign(start_e_y)]
        out["past_mm"] = float(np.abs(other_side).max() * 1000.0) if len(other_side) else 0.0
    return out


def drive_all(policy, plant, s: Settings, table: LqrTable, noisy: int, seed: int = 7) -> dict:
    """Every case on one model with one controller: one clean drive and `noisy` with wobble."""
    names = list(CASES)
    copies = 1 + noisy
    path = paths.stack([paths.stack([CASES[c][0]()] * copies) for c in names])
    batch = len(path)
    e_y = torch.tensor([CASES[c][1] for c in names]).repeat_interleave(copies)
    swing = torch.tensor([CASES[c][2] for c in names]).repeat_interleave(copies)
    start = rollout.Start(e_y, torch.zeros(batch), torch.zeros(batch, 2), swing)
    on = torch.tensor(([0.0] + [1.0] * noisy) * len(names))
    steps = int(float(path.length.max()) / s.speed / DT * 1.03) + 100
    with torch.no_grad():
        d = rollout.rollout(policy, plant, path, start, steps, s, table,
                            MaskedWobble(torch.Generator().manual_seed(seed), on), trace=True)
    out = {}
    for i, c in enumerate(names):
        rows = [dict(measure(d.trace, i * copies + j, CASES[c][1]), cost=float(d.cost[i * copies + j]))
                for j in range(copies)]
        out[c] = {"clean": rows[0]}
        if noisy:
            out[c]["noisy_mean"] = {k: float(np.mean([r[k] for r in rows[1:]])) for k in rows[0]}
            out[c]["noisy_worst_swing_deg"] = float(max(r["swing_deg"] for r in rows[1:]))
        t = d.trace
        col = i * copies
        n = int(t["driving"][:, col].sum())
        out[c]["trace"] = {"e_y_mm": (t["e_y"][:n:5, col] * 1000.0).round(2).tolist(),
                           "e_th_deg": np.rad2deg(t["e_th"][:n:5, col]).round(3).tolist(),
                           "share": t["share"][:n:5, col].round(4).tolist(), "step_s": 5 * DT}
    return out


def spread(values: list[float], digits: int = 1) -> str:
    lo, hi = min(values), max(values)
    return f"{lo:.{digits}f}" if round(lo, digits) == round(hi, digits) else f"{lo:.{digits}f} to {hi:.{digits}f}"


def main() -> int:
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--twin", required=True)
    a.add_argument("--out", required=True)
    a.add_argument("--dpc", action="append", default=[], metavar="LABEL=FILE")
    a.add_argument("--models", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "models"))
    a.add_argument("--noisy", type=int, default=8)
    a.add_argument("--threads", type=int, default=1)
    o = a.parse_args()
    torch.set_num_threads(o.threads)

    s = Settings()
    table = LqrTable(s)
    twin = plants.load_all(o.twin)
    mpc_file = os.path.join(o.models, "path_policy_mpc.txt")
    controllers = {"LQR": policies.LqrPolicy(s), "MPC": policies.read_policy(mpc_file, s),
                   "MPC, told of the lag": policies.read_policy(mpc_file, s, lag_s=0.26)}
    for item in o.dpc:
        label, file = item.split("=", 1)
        controllers[label] = policies.load(file, s)

    results: dict = {}
    for name, policy in controllers.items():
        results[name] = {}
        for plant_name, plant in twin.items():
            results[name][plant_name] = drive_all(policy, plant, s, table, o.noisy)
        print(f"drove: {name}", flush=True)
    os.makedirs(o.out, exist_ok=True)
    with open(os.path.join(o.out, "compare.json"), "w") as f:
        json.dump({"cases": {c: v[3] for c, v in CASES.items()}, "results": results}, f)

    groups = {"kinematics only": ["kinematics only"], "fitted lag": ["fitted lag"],
              "fitted + GRU": [n for n in twin if n.startswith("fitted + GRU (")],
              "GRU": [n for n in twin if n.startswith("GRU (")]}
    groups = {k: v for k, v in groups.items() if v}
    for c, (_, e_y0, swing, words) in CASES.items():
        print(f"\n### {words}\n")
        for group, members in groups.items():
            print(f"On the model: {group}" + (f" ({len(members)} seeds)" if len(members) > 1 else ""))
            if e_y0:
                print("| Steered by | Swing | Swing, with wobble (mean, worst) | Within 1 cm after | Past the line | Cost |")
                print("| --- | --- | --- | --- | --- | --- |")
            else:
                print("| Steered by | Largest sideways error | With wobble | Largest swing | End | Cost |")
                print("| --- | --- | --- | --- | --- | --- |")
            for name in controllers:
                if name == "LQR" and swing < 40.0:
                    continue   # LQR has no swing limit to hold
                rows = [results[name][m][c] for m in members]
                clean = [r["clean"] for r in rows]
                noisy = [r.get("noisy_mean", r["clean"]) for r in rows]
                worst = max(r.get("noisy_worst_swing_deg", r["clean"]["swing_deg"]) for r in rows)
                if e_y0:
                    print(f"| {name} | {spread([r['swing_deg'] for r in clean])} | "
                          f"{spread([r['swing_deg'] for r in noisy])}, {worst:.1f} | "
                          f"{spread([r['within_1cm_cm'] for r in clean])} cm "
                          f"({spread([r['within_1cm_s'] for r in clean])} s) | "
                          f"{spread([r['past_mm'] for r in clean])} mm | {spread([r['cost'] for r in clean])} |")
                else:
                    print(f"| {name} | {spread([r['largest_mm'] for r in clean])} mm | "
                          f"{spread([r['largest_mm'] for r in noisy])} mm | "
                          f"{spread([r['swing_deg'] for r in clean])} | "
                          f"{spread([abs(r['end_mm']) for r in clean])} mm, "
                          f"{spread([abs(r['end_deg']) for r in clean], 2)} deg | "
                          f"{spread([r['cost'] for r in clean], 2)} |")
            print()
    try:
        import dpc_figure
        if o.dpc:
            print("picture:", dpc_figure.draw(results, os.path.join(o.out, "dpc_compare.png")))
    except ImportError as why:
        print(f"no picture ({why})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
