#!/usr/bin/env python3
"""Trains a controller for the path follower through a model of the robot (DPC).

usage: train_dpc.py --twin FOLDER --out FILE [--through fitted+gru] [--policy mlp11]
                    [--iters 3000] [--batch 512] [--horizon 300] [--seed 1]

FOLDER is what python/twin/identify.py wrote: the fitted lag and the network
twins. Nothing here talks to the robot, and nothing here asks LQR or MPC what
they would do: the controller starts from random weights and is improved by
driving. On every round

    1. a batch of drives is drawn: a path (straight, an arc, pieces joined),
       a place beside it (2 mm to 30 cm, 0.2 to 60 degrees), a swing limit
       (5 to 40 degrees), from rest or already moving;
    2. the controller drives each for `horizon` steps of 20 ms on the robot
       model (rollout.py), and the drive is priced with MPC's cost and limits;
    3. the price is traced back through every step of every drive to the
       controller's weights, and they are moved a little downhill.

--through says which robot model:
    kinematic     does as told at once (the model LQR and MPC plan with)
    fitted        the fitted lag
    fitted+gru    the three correction networks on the fitted lag, one per drive
    gru           the three plain network twins, one per drive
--policy says which controller:
    mlp11   feed-forward, the 11 inputs the copies of LQR and MPC get
            (models/path_policy_dpc.txt)
    mlp12   the same plus how fast the heading error is changing, measured
            over three packets (models/dpc_turn_rate/)
    gru     recurrent: the 11 inputs, its own last answer, the heading error's
            change over one packet, and a memory of 32 numbers
A feed-forward controller is written as a policy file the drive program
reads ("teacher dpc"); a recurrent one as PyTorch weights (.pt), which only
python/dpc can run so far.

Each drive's price is divided by what LQR would charge from its start
(plus a little), so that a drive that starts 3 mm off counts as much as one
that starts 30 cm off. Otherwise the far starts are all the training sees.

Needs numpy and PyTorch. Half an hour to an hour on a few cores for the default.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time

import torch

import paths
import plants
import policies
import rollout
from lqr import LqrTable
from settings import DT, Settings


def make_plant(through: str, twin: dict, rng: torch.Generator):
    if through == "kinematic":
        return twin["kinematics only"]
    if through == "fitted":
        return twin["fitted lag"]
    prefix = {"fitted+gru": "fitted + GRU", "gru": "GRU"}[through]
    members = [p for name, p in twin.items() if name.startswith(prefix + " (")]
    if not members:
        sys.exit(f"no '{prefix}' twins in the folder")
    return plants.Ensemble(members, prefix + ", all seeds", rng)


def make_policy(kind: str, s: Settings, hidden: list[int]):
    if kind == "mlp11":
        return policies.MlpPolicy(s, inputs=11, hidden=tuple(hidden))
    if kind == "mlp12":
        return policies.MlpPolicy(s, inputs=12, hidden=tuple(hidden))
    return policies.GruPolicy(s, hidden=hidden[0])


def price(drive: rollout.Drive, start: rollout.Start, where, table: LqrTable, o,
          training: bool = True) -> torch.Tensor:
    """What one drive costs, relative to what LQR would charge from its start.

    While training, an answer beyond the turn rate limit is charged a little
    as well. It changes nothing on the robot (the answer is clipped), but a
    network whose answers wander far beyond the limit has no slope left to
    find its way back by. It is left out when controllers are compared."""
    p = torch.as_tensor(table.cost_to_go(where.numpy()), dtype=torch.float32)
    lqr = p[:, 0] * start.e_y ** 2 + 2.0 * p[:, 1] * start.e_y * start.e_th + p[:, 2] * start.e_th ** 2
    floor = float(table.costs[0, 0]) * o.small_m ** 2
    total = drive.cost + drive.beyond + o.swing_price * drive.over_swing
    if training:
        total = total + o.limit_price * drive.over_limit
    return total / (lqr + floor)


def main() -> int:
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--twin", required=True)
    a.add_argument("--out", required=True)
    a.add_argument("--through", default="fitted+gru",
                   choices=["kinematic", "fitted", "fitted+gru", "gru"])
    a.add_argument("--policy", default="mlp11", choices=["mlp11", "mlp12", "gru"])
    a.add_argument("--hidden", nargs="+", type=int, default=[64, 64])
    a.add_argument("--iters", type=int, default=3000)
    a.add_argument("--batch", type=int, default=512)
    a.add_argument("--horizon", type=int, default=300, help="steps of 20 ms a training drive lasts")
    a.add_argument("--rate", type=float, default=2e-3)
    a.add_argument("--wobble", type=float, default=1.0, help="0 = the models as they are, no noise")
    a.add_argument("--swing-price", type=float, default=2.0, help="per degree(+squared) past the swing limit, per second")
    a.add_argument("--limit-price", type=float, default=1.0, help="for answers beyond the turn rate limit")
    a.add_argument("--small-m", type=float, default=0.005, help="a start this far off counts as much as any")
    a.add_argument("--models", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "models"),
                   help="where the copies of LQR and MPC are, to compare with")
    a.add_argument("--seed", type=int, default=1)
    a.add_argument("--threads", type=int, default=0)
    o = a.parse_args()

    if o.threads:
        torch.set_num_threads(o.threads)
    torch.manual_seed(o.seed)
    rng = torch.Generator().manual_seed(o.seed)
    s = Settings()
    table = LqrTable(s)
    plant = make_plant(o.through, plants.load_all(o.twin), rng)
    policy = make_policy(o.policy, s, o.hidden)
    travel = o.horizon * DT * s.speed
    print(f"controller {o.policy} ({policy.parameters_count()} numbers to learn), trained through: {plant.name}; "
          f"{o.iters} rounds of {o.batch} drives of {o.horizon * DT:.0f} s", flush=True)

    def drives(batch: int, generator: torch.Generator, who=None, training: bool = True):
        saved, plant.rng = getattr(plant, "rng", None), generator
        pa = paths.random_paths(batch, s, generator, travel)
        st = rollout.random_starts(batch, pa, s, generator)
        wobble = plants.Wobble(generator, o.wobble) if o.wobble > 0 else None
        d = rollout.rollout(who or policy, plant, pa, st, o.horizon, s, table, wobble)
        plant.rng = saved
        return price(d, st, pa.at(torch.zeros(batch)), table, o, training), d

    def held_back(who=None) -> tuple[float, float]:
        """The same 2048 drives every time, never trained on."""
        with torch.no_grad():
            cost, d = drives(2048, torch.Generator().manual_seed(12345), who, training=False)
        return float(cost.mean()), float(d.over_swing.mean())

    # What the controllers there already are score on the held-back drives.
    references = {"LQR": held_back(policies.LqrPolicy(s))[0]}
    for label, file, lag in (("copy of MPC", "path_policy_mpc.txt", 0.0),
                             ("copy of MPC, told of the lag", "path_policy_mpc.txt", 0.26)):
        try:
            references[label] = held_back(policies.read_policy(os.path.join(o.models, file), s, lag))[0]
        except (OSError, ValueError) as why:
            print(f"no {label} to compare with ({why})")
    print("price of the held-back drives with: " + ", ".join(f"{k} {v:.4f}" for k, v in references.items()),
          flush=True)

    opt = torch.optim.Adam(policy.parameters(), lr=o.rate)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, o.iters, eta_min=o.rate / 100.0)
    best = (float("inf"), None, -1)
    history = []
    started = time.time()
    running = 0.0
    for it in range(1, o.iters + 1):
        cost, _ = drives(o.batch, rng)
        loss = cost.mean()
        opt.zero_grad()
        loss.backward()
        torch.nn.utils.clip_grad_norm_(policy.parameters(), 1.0)
        opt.step()
        sched.step()
        running += loss.item()
        if it % 100 == 0 or it == o.iters:
            val, over = held_back()
            history.append({"round": it, "train": running / (100 if it % 100 == 0 else it % 100), "held_back": val})
            if val < best[0]:
                best = (val, {k: v.clone() for k, v in policy.state_dict().items()}, it)
            print(f"round {it:5d}  price {history[-1]['train']:.4f}  held back {val:.4f} "
                  f"(past the swing limit {over:.4f})  {time.time() - started:.0f} s", flush=True)
            running = 0.0
    policy.load_state_dict(best[1])
    print(f"kept round {best[2]}: held back {best[0]:.4f}")

    if isinstance(policy, policies.MlpPolicy):
        policies.write_policy(o.out, policy)
    else:
        torch.save({"hidden": policy.hidden, "state": policy.state_dict()}, o.out)
    with open(o.out + ".json", "w") as f:
        json.dump({"through": o.through, "plant": plant.name, "policy": o.policy, "hidden": o.hidden,
                   "rounds": o.iters, "batch": o.batch, "horizon_steps": o.horizon, "wobble": o.wobble,
                   "swing_price": o.swing_price, "limit_price": o.limit_price, "small_m": o.small_m,
                   "seed": o.seed, "kept_round": best[2], "held_back": best[0], "references": references,
                   "history": history}, f, indent=1)
    print("wrote", o.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
