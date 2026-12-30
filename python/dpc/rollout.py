"""One drive of a controller on a robot model: the loop a controller is trained through.

Each 20 ms step is what the follower and the robot do between two packets:

    the controller is shown where the robot is on its path     (policies.Obs)
    its answer is clipped to the turn rate there is            (as the follower clips)
    the robot model says what the robot does with it           (plants.py)
    the robot's place on the path moves by plain geometry      (paths.py)

Everything in the loop is differentiable, so the cost of a whole drive can
be traced back to the controller's weights. That is differentiable
predictive control (DPC): where MPC works out the best turn rates for one
place on every packet, DPC works out, once and beforehand, the best
*controller* for all the places it is shown.

The cost is MPC's own (src/control/path_mpc.hpp), per 20 ms step:

    ( q_y e_y^2 + q_th e_th^2 + r u^2 ) dt        u = turn rate on top of
                                                      what the path needs
    + what lies beyond the end of the drive, priced with LQR's cost-to-go

and the limits:

    the turn rate limit   kept exactly: the answer is clipped, here as on
                          the robot
    the swing limit       MPC writes |e_th| <= swing into its plan. A
                          network cannot promise that, so going past the
                          limit is charged (a penalty), steeply enough that
                          staying inside is cheaper everywhere it can be done.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import torch

from lqr import LqrTable
from paths import Paths, preview
from policies import Obs
from settings import DT, Settings


@dataclass
class Start:
    e_y: torch.Tensor        # (B,) m
    e_th: torch.Tensor       # (B,) rad
    u0: torch.Tensor         # (B, 2) what the robot had been told for a while; zeros = at rest
    swing_deg: torch.Tensor  # (B,)


@dataclass
class Drive:
    cost: torch.Tensor        # (B,) the running cost, summed
    beyond: torch.Tensor      # (B,) LQR's cost-to-go from where the drive ended
    over_swing: torch.Tensor  # (B,) penalty for going past the swing limit
    over_limit: torch.Tensor  # (B,) penalty for answers beyond the turn rate limit
    trace: dict | None = None  # per step, (steps, B) each, when asked for


def rollout(policy, plant, paths: Paths, start: Start, steps: int, s: Settings, table: LqrTable,
            wobble=None, trace: bool = False) -> Drive:
    batch = len(paths)
    policy.reset(batch)
    plant.start(batch, start.u0)
    if wobble is not None:
        wobble.start(batch)
    e_y, e_th = start.e_y, start.e_th
    along = torch.zeros(batch)
    # The heading at the last three packets, for the turn rate the follower
    # measures: as if the robot had been turning steadily at what it was told.
    th = torch.zeros(batch)
    past = [th - start.u0[:, 1] * DT * (i + 1) for i in range(3)]
    last_share = start.u0[:, 1] / s.w_limit
    swing = torch.deg2rad(start.swing_deg)
    # A robot that starts pointing further off than the swing limit cannot
    # keep it. As in MPC's plan, the limit then starts from where the robot
    # points (and a little, for the turning already under way) and comes
    # down as fast as turning back nearly flat out does.
    side = torch.sign(start.e_th)
    allowed = start.e_th.abs() + np.deg2rad(2.0)
    end = paths.length - s.speed * s.stop_lag_s
    zero = torch.zeros(batch)
    cost, over_swing, over_limit = zero, zero, zero
    kept: dict[str, list] = {k: [] for k in ("e_y", "e_th", "along", "share", "v", "w", "driving")}

    for _ in range(steps):
        here = paths.at(along)
        ahead = preview(paths, along, s)
        path_rate = s.speed * here
        obs = Obs(e_y, e_th, here, ahead, start.swing_deg,
                  (th - past[2]) / (3 * DT) - path_rate, (th - past[0]) / DT - path_rate, last_share)
        raw = policy.act(obs)
        share = raw.clamp(-1.0, 1.0)
        driving = (along < end).float()          # zero is sent a little before the end
        u = torch.stack([torch.full((batch,), s.speed), share * s.w_limit], dim=1) * driving[:, None]
        y = plant.step(u)
        if wobble is not None:
            y = y + wobble.step() * driving[:, None]
        v, w = y[:, 0], y[:, 1]

        extra = share * s.w_limit - path_rate
        cost = cost + driving * (s.q_y * e_y ** 2 + s.q_th * e_th ** 2 + s.r * extra ** 2) * DT
        over = torch.rad2deg(torch.relu(e_th.abs() - torch.maximum(swing, allowed)))
        allowed = (allowed - (0.85 * s.w_limit + side * path_rate) * DT).clamp(min=0.0)
        over_swing = over_swing + driving * (over + over ** 2) * DT
        over_limit = over_limit + driving * torch.relu(raw.abs() - 1.0) ** 2 * DT
        if trace:
            for key, value in (("e_y", e_y), ("e_th", e_th), ("along", along), ("share", share),
                               ("v", v), ("w", w), ("driving", driving)):
                kept[key].append(value.detach())

        # Where that takes the robot (see paths.py).
        mid = e_th + 0.5 * (w - here * v) * DT
        ds = v * torch.cos(mid) / (1.0 - here * e_y).clamp(min=0.2) * DT
        e_y = e_y + v * torch.sin(mid) * DT
        e_th = e_th + w * DT - here * ds
        along = along + ds
        past = [th, past[0], past[1]]
        th = th + w * DT
        last_share = share

    p = torch.as_tensor(table.cost_to_go(paths.at(along).detach().numpy()), dtype=torch.float32)
    beyond = p[:, 0] * e_y ** 2 + 2.0 * p[:, 1] * e_y * e_th + p[:, 2] * e_th ** 2
    beyond = beyond * (along < end).float()
    out = Drive(cost, beyond, over_swing, over_limit)
    if trace:
        out.trace = {k: torch.stack(v).numpy() for k, v in kept.items()}
        out.trace["end_e_y"] = e_y.detach().numpy()
        out.trace["end_e_th"] = e_th.detach().numpy()
    return out


def random_starts(batch: int, paths: Paths, s: Settings, rng: torch.Generator) -> Start:
    """Places at every size of error from millimetres and tenths of a degree up
    to the whole range (close to the path is where the robot spends its
    time), a third of them setting off from rest."""
    def unit():
        return torch.rand(batch, generator=rng)

    def log_between(a, b):
        return a * torch.exp(np.log(b / a) * unit())

    e_y = log_between(0.002, s.max_e_y_m) * (2.0 * unit() - 1.0)
    e_th = torch.deg2rad(log_between(0.2, s.max_e_th_deg)) * (2.0 * unit() - 1.0)
    here = paths.at(torch.zeros(batch))
    w0 = torch.where(unit() < 0.5, s.speed * here, (2.0 * unit() - 1.0) * s.w_limit)
    moving = (unit() > 0.33).float()
    u0 = torch.stack([torch.full((batch,), s.speed), w0], dim=1) * moving[:, None]
    swing = torch.where(unit() < 0.25, torch.full((batch,), s.max_swing_deg),
                        s.min_swing_deg + (s.max_swing_deg - s.min_swing_deg) * unit())
    return Start(e_y, e_th, u0, swing)
