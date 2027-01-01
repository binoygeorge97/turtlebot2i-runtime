#!/usr/bin/env python3
"""Fits models of the robot to drive logs and scores them on held-back runs.

    python3 python/twin/identify.py --logs DIR --index runs_index.csv \\
        --test 4,M4,M5 --val A --exclude 1,M1 --out twin_out

    --logs DIR       folder with the drive program's --log files
    --index FILE     the run index in that folder (which move of which file is a run);
                     the pair may be given several times, for several folders
    --log FILE       a log without an index: every move in it becomes a run named
                     FILE#MOVE (may be given several times)
    --test A,B       runs held back for scoring; never fitted to
    --val A          runs used to decide when to stop training the networks
    --exclude A,B    runs left out altogether (wheels-up runs: another robot, in effect)
    --seeds 0,1,2    one network is trained per seed, to see how much luck is in it
    --no-gru         fit and score the simple models only (needs numpy alone)

Models, simplest first:
  kinematics only     the robot does what it is told, at once
  fitted delay + lag  fitted_model.py
  GRU                 gru_model.py, a recurrent network on commands and its own answers
  fitted + GRU        the same network learning only a correction to the fitted model

Prints the scores (evaluate.py) and writes into --out: scores.json,
fitted_model.json, the networks' weights, and twin_fit.png.
"""

from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import evaluate  # noqa: E402
import fitted_model  # noqa: E402
from drive_logs import DT, Run, load_indexed_runs, load_log_moves, pose_steps  # noqa: E402


def names(text: str) -> list[str]:
    return [n for n in text.split(",") if n]


def whole_run(model, run: Run) -> np.ndarray:
    """The model run on the commands alone from the run's first step to its last."""
    warm = evaluate.WARMUP
    u_hist = np.zeros((1, warm, 2))
    y_hist = np.zeros((1, warm + 1, 2))
    return model.rollout(u_hist, y_hist, run.u[None, :-1])[0]


def end_error(model, runs: list[Run]) -> dict:
    """How far off the model is at the end of each run, simulated from rest."""
    out = {}
    for run in runs:
        pred = whole_run(model, run)
        px, py, ph = pose_steps(pred[:, 0], pred[:, 1])
        tx, ty, th = pose_steps(run.y[1:, 0], run.y[1:, 1])
        out[run.name] = {"seconds": run.seconds, "distance_m": float(np.hypot(tx[-1], ty[-1])),
                         "pos_mm": float(np.hypot(px[-1] - tx[-1], py[-1] - ty[-1]) * 1000.0),
                         "head_deg": float(np.rad2deg(ph[-1] - th[-1]))}
    return out


def main() -> int:
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--logs", action="append", default=[])
    a.add_argument("--index", action="append", default=[])
    a.add_argument("--log", action="append", default=[])
    a.add_argument("--test", type=names, required=True)
    a.add_argument("--val", type=names, default=[])
    a.add_argument("--exclude", type=names, default=[])
    a.add_argument("--seeds", type=lambda s: [int(x) for x in names(s)], default=[0, 1, 2])
    a.add_argument("--hidden", type=int, default=32)
    a.add_argument("--epochs", type=int, default=60)
    a.add_argument("--no-gru", action="store_true")
    a.add_argument("--out", default="twin_out")
    o = a.parse_args()

    runs: dict[str, Run] = {}
    if len(o.logs) != len(o.index):
        a.error("give one --index for every --logs")
    for folder, index in zip(o.logs, o.index):
        runs.update(load_indexed_runs(folder, index))
    for path in o.log:
        runs.update(load_log_moves(path))
    for wanted in o.test + o.val + o.exclude:
        if wanted not in runs:
            a.error(f"no run called {wanted}; there are: {', '.join(runs)}")
    held = set(o.test) | set(o.val) | set(o.exclude)
    train = [r for n, r in runs.items() if n not in held]
    val = [runs[n] for n in o.val]
    test = [runs[n] for n in o.test]
    if not train or not test:
        a.error("need at least one run to fit to and one to test on")
    os.makedirs(o.out, exist_ok=True)

    def seconds(rs):
        return sum(r.seconds for r in rs)

    print(f"fitting to {len(train)} runs ({seconds(train):.0f} s): {', '.join(r.name for r in train)}")
    print(f"stopping by {len(val)} ({seconds(val):.0f} s), testing on {len(test)} ({seconds(test):.0f} s): "
          f"{', '.join(o.test)}")
    for i, what in ((0, "forward speed"), (1, "turn rate")):
        if not fitted_model.commands_vary(train, i):
            print(f"note: the {what} command never varies in these runs, apart from zero. "
                  f"No model can learn from them how the robot answers another {what}.")

    fitted, fit_info = fitted_model.fit(train)
    with open(os.path.join(o.out, "fitted_model.json"), "w") as f:
        json.dump({"dt_s": DT, **fitted.to_dict(), **fit_info}, f, indent=2)
    for label, ch in (("forward speed", fitted.v), ("turn rate", fitted.w)):
        print(f"fitted {label}: nothing for {ch.delay_steps} steps ({ch.delay_steps * DT:.2f} s), then a lag of "
              f"{ch.time_constant_s:.2f} s; gain {ch.gain:.3f}, offset {ch.offset:+.4f}")

    models = {"kinematics only": fitted_model.FittedSimulator(fitted_model.KINEMATICS_ONLY),
              "fitted delay + lag": fitted_model.FittedSimulator(fitted)}
    if not o.no_gru:
        import torch

        import gru_model
        if not val:
            a.error("training a network needs --val runs to decide when to stop")
        for kind, base in (("GRU", None), ("fitted + GRU", fitted)):
            for seed in o.seeds:
                print(f"training {kind}, seed {seed}")
                net = gru_model.GruTwin(o.hidden, base)
                gru_model.train(net, train, val, epochs=o.epochs, seed=seed)
                models[f"{kind} (seed {seed})"] = net
                torch.save(net.state_dict(),
                           os.path.join(o.out, f"{kind.replace(' + ', '_plus_').lower()}_seed{seed}.pt"))

    scores = {name: {"anywhere": evaluate.score(m, test),
                     "from_rest": evaluate.score(m, test, from_rest_only=True),
                     "whole_run": end_error(m, test)} for name, m in models.items()}
    with open(os.path.join(o.out, "scores.json"), "w") as f:
        json.dump(scores, f, indent=2)

    print("\nHeld-back runs, windows starting anywhere (RMS error of the predicted pose):")
    print(evaluate.table({n: s["anywhere"] for n, s in scores.items()}))
    print("\nHeld-back runs, setting off from rest only:")
    print(evaluate.table({n: s["from_rest"] for n, s in scores.items()}))
    print("\nWhole held-back runs simulated from the commands alone, error at the end:")
    for name, s in scores.items():
        print(f"  {name:<24}" + "   ".join(
            f"{run}: {e['pos_mm']:5.1f} mm, {e['head_deg']:+5.2f} deg" for run, e in s["whole_run"].items()))

    try:
        import figure
        path = figure.draw(models, scores, test, os.path.join(o.out, "twin_fit.png"))
        print(f"\npicture: {path}")
    except ImportError as why:   # no matplotlib: the numbers above are the result
        print(f"\nno picture ({why})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
