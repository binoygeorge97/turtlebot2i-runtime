#!/usr/bin/env python3
"""Checks the fitting and scoring code on a made-up robot whose answer is known.

    python3 python/twin/selftest.py           # numpy only
    python3 python/twin/selftest.py --gru     # also trains a tiny network (needs PyTorch)
"""

from __future__ import annotations

import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import evaluate  # noqa: E402
import fitted_model as fm  # noqa: E402
from drive_logs import DT, Run  # noqa: E402

failed = 0


def check(what: str, ok: bool) -> None:
    global failed
    failed += 0 if ok else 1
    print(("ok    " if ok else "FAILED ") + what)


def made_up_run(name: str, truth: fm.FittedModel, seed: int, seconds: float = 30.0, vary_v: bool = True) -> Run:
    """Random steps in both commands, answered by `truth` plus sensor noise."""
    rng = np.random.default_rng(seed)
    n = int(seconds / DT)
    u = np.zeros((n, 2))
    k = 0
    while k < n:
        hold = int(rng.integers(15, 100))
        u[k:k + hold] = (rng.uniform(0.025, 0.05) if vary_v else 0.0375, rng.uniform(-0.1, 0.1))
        k += hold
    y = np.zeros((n, 2))
    y[1:] = fm.simulate(truth, u[:-1])
    y += rng.normal(0.0, [0.0005, 0.004], size=y.shape)
    heading = np.cumsum(y[:, 1]) * DT
    return Run(name=name, u=u, y=y, left=y[:, 0], right=y[:, 0], w_enc=y[:, 1], heading=heading,
               kind=np.full(n, "m"))


truth = fm.FittedModel(fm.Channel(2, 0.10, 0.97, 0.001), fm.Channel(4, 0.18, 0.95, 0.002))
train = [made_up_run(f"t{i}", truth, i) for i in range(4)]
test = [made_up_run("held", truth, 99)]

found, _ = fm.fit(train)
for label, got, want in (("forward speed", found.v, truth.v), ("turn rate", found.w, truth.w)):
    check(f"{label}: delay {got.delay_steps} steps (true {want.delay_steps})", got.delay_steps == want.delay_steps)
    check(f"{label}: lag {got.time_constant_s:.2f} s (true {want.time_constant_s:.2f})",
          abs(got.time_constant_s - want.time_constant_s) <= 0.02)
    check(f"{label}: gain {got.gain:.3f} (true {want.gain:.3f})", abs(got.gain - want.gain) < 0.02)

good = evaluate.score(fm.FittedSimulator(found), test)
naive = evaluate.score(fm.FittedSimulator(fm.KINEMATICS_ONLY), test)
check(f"fitted model 6 s ahead: {good['pos_rms_mm@300']:.2f} mm, {good['head_rms_deg@300']:.2f} deg; "
      f"kinematics only: {naive['pos_rms_mm@300']:.2f} mm, {naive['head_rms_deg@300']:.2f} deg",
      good["pos_rms_mm@300"] < naive["pos_rms_mm@300"] and good["head_rms_deg@300"] < naive["head_rms_deg@300"])

same_speed = [made_up_run(f"s{i}", truth, 10 + i, vary_v=False) for i in range(2)]
check("one forward speed only: seen as not varying", not fm.commands_vary(same_speed, 0))
check("... and the fit then leaves the offset out", fm.fit(same_speed)[0].v.offset == 0.0)

if "--gru" in sys.argv:
    import gru_model
    net = gru_model.GruTwin(16)
    gru_model.train(net, train[:3], train[3:], epochs=80, horizon=100, stride=10, log=lambda *_: None)
    learned = evaluate.score(net, test)
    check(f"tiny network after 80 epochs, 2 s ahead: {learned['head_rms_deg@100']:.2f} deg "
          f"(kinematics only {naive['head_rms_deg@100']:.2f})",
          learned["head_rms_deg@100"] < naive["head_rms_deg@100"])
    base = gru_model.GruTwin(16, found)
    untouched = evaluate.score(base, test)
    check("fitted + GRU before any training answers exactly as the fitted model",
          abs(untouched["pos_rms_mm@300"] - good["pos_rms_mm@300"]) < 1e-3)

print(f"{failed} failed")
sys.exit(1 if failed else 0)
