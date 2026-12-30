#!/usr/bin/env python3
"""Checks the DPC code against answers that are known. Needs no twin and no robot.

    python3 python/dpc/selftest.py [--train]

1. The LQR gains agree with the closed form on a line.
2. The drive loop, with LQR steering a robot that does as told, reproduces
   the drive the C++ follower makes (30.7 cm to come within 1 cm from 10 cm
   off, a swing of 25.6 degrees).
3. A network's input is what PathPolicy::make_input gives (the numbers of
   tests/test_policy.cpp).
4. A policy file written here reads back as the same network, and the copy
   of MPC in models/ holds a swing limit of 15 degrees in the loop.
5. The price of a drive can be traced back to the controller's weights.
--train also trains a controller for 150 rounds through a lag and checks that
it has learned to steer to the line.
"""

from __future__ import annotations

import os
import sys
import tempfile

import numpy as np
import torch

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import paths  # noqa: E402
import plants  # noqa: E402
import policies  # noqa: E402
import rollout  # noqa: E402
from lqr import LqrTable, solve  # noqa: E402
from settings import DT, Settings  # noqa: E402

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "twin"))
import fitted_model  # noqa: E402

failed = 0


def check(what: str, ok: bool, detail: str = "") -> None:
    global failed
    failed += not ok
    print(("pass  " if ok else "FAIL  ") + what + (f"   ({detail})" if detail else ""))


def line_drive(policy, plant, s, table, swing=40.0):
    start = rollout.Start(torch.tensor([0.10]), torch.zeros(1), torch.zeros(1, 2), torch.tensor([swing]))
    with torch.no_grad():
        d = rollout.rollout(policy, plant, paths.line(2.0), start, 2900, s, table, trace=True)
    n = int(d.trace["driving"].sum())
    e_y = d.trace["e_y"][:n, 0]
    outside = int(np.nonzero(np.abs(e_y) >= 0.01)[0].max())
    return (float(np.rad2deg(np.abs(d.trace["e_th"][:n, 0]).max())), float(d.trace["along"][outside + 1, 0]),
            float(e_y[-1]))


def main() -> int:
    s = Settings()
    table = LqrTable(s)
    (k_y, k_th), _ = solve(s.speed, 0.0, DT, s.q_y, s.q_th, s.r)
    closed = (np.sqrt(s.q_y / s.r), np.sqrt(s.q_th / s.r + 2 * s.speed * np.sqrt(s.q_y / s.r)))
    check("LQR gains agree with the closed form", abs(k_y / closed[0] - 1) < 0.01 and abs(k_th / closed[1] - 1) < 0.01,
          f"{k_y:.3f} {k_th:.3f} against {closed[0]:.3f} {closed[1]:.3f}")

    swing, within, end = line_drive(policies.LqrPolicy(s), plants.Kinematic(), s, table)
    check("LQR on a robot that does as told drives as the C++ follower does",
          abs(swing - 25.6) < 0.3 and abs(within - 0.307) < 0.005 and abs(end) < 0.0005,
          f"swing {swing:.1f}, within 1 cm after {within * 100:.1f} cm")

    ahead = torch.zeros(1, 30)
    ahead[0, 5:] = 1.0
    ahead[0, 7] = 0.0
    x = paths.policy_input(torch.tensor([0.10]), torch.tensor([-0.5]), torch.tensor([0.4]), ahead,
                           torch.tensor([20.0]), torch.tensor([0.05]))[0].numpy()
    want = {0: 2.0, 1: -2.0, 2: 0.2, 3: 0.0, 4: 0.0, 5: 0.4, 9: 0.5, 10: 0.5, 11: 0.5}
    check("a network's input is what PathPolicy::make_input gives",
          all(abs(x[i] - v) < 1e-6 for i, v in want.items()), str(np.round(x, 3)))

    torch.manual_seed(0)
    net = policies.MlpPolicy(s, inputs=12, hidden=(8, 8))
    with tempfile.TemporaryDirectory() as folder:
        file = os.path.join(folder, "p.txt")
        policies.write_policy(file, net)
        back = policies.read_policy(file, s)
    probe = torch.randn(64, 12)
    with torch.no_grad():
        same = float((net.net(probe) - back.net(probe)).abs().max())
    check("a policy file reads back as the same network", back.teacher == "dpc" and same < 1e-6, f"{same:.1e}")

    mpc_file = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "models", "path_policy_mpc.txt")
    if os.path.exists(mpc_file):
        swing, within, _ = line_drive(policies.read_policy(mpc_file, s), plants.Kinematic(), s, table, 15.0)
        check("the copy of MPC holds a swing limit of 15 degrees in the loop",
              abs(swing - 15.0) < 0.1 and abs(within - 0.404) < 0.01, f"swing {swing:.2f}, {within * 100:.1f} cm")

    lag = plants.FittedPlant(fitted_model.FittedModel(fitted_model.Channel(0, 0.16, 1.0, 0.0),
                                                      fitted_model.Channel(0, 0.25, 1.0, 0.0)))
    rng = torch.Generator().manual_seed(1)
    pa = paths.random_paths(64, s, rng, 1.0)
    st = rollout.random_starts(64, pa, s, rng)
    d = rollout.rollout(net, lag, pa, st, 100, s, table, plants.Wobble(rng))
    (d.cost + d.beyond + d.over_swing).mean().backward()
    grads = [p.grad for p in net.parameters()]
    check("the price of a drive can be traced back to every weight",
          all(g is not None and torch.isfinite(g).all() for g in grads) and
          all(float(g.abs().sum()) > 0 for g in grads))

    if "--train" in sys.argv:
        import subprocess
        with tempfile.TemporaryDirectory() as folder:
            import json
            with open(os.path.join(folder, "fitted_model.json"), "w") as f:
                json.dump({"dt_s": DT, **lag.model.to_dict()}, f)
            out = os.path.join(folder, "dpc.txt")
            subprocess.run([sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)), "train_dpc.py"),
                            "--twin", folder, "--through", "fitted", "--iters", "150", "--batch", "256",
                            "--out", out], check=True, stdout=subprocess.DEVNULL)
            swing, within, end = line_drive(policies.read_policy(out, s), lag, s, table, 15.0)
        check("150 rounds of training steer to the line, about within the swing limit",
              abs(end) < 0.003 and swing < 19.0 and within < 0.9,
              f"swing {swing:.1f} for 15, within 1 cm after {within * 100:.0f} cm, ends {end * 1000:.1f} mm off")

    print(f"\n{failed} failed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
