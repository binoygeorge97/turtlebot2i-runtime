"""Paths of lines and arcs, many at once, the way the follower sees them.

A path is a row of pieces, each with a curvature (0 = a line, 1/radius = an
arc, + bends left) and the path length at which it ends. The last piece goes
on for ever, as the follower takes it past the end of a path.

The robot's place on a path is kept as the follower measures it:

    s      path length behind the robot                          (m)
    e_y    sideways distance from the path, + is left of it      (m)
    e_th   heading minus the path's direction, + is turned left  (rad)

and moves by plain geometry when the robot drives at v and turns at w:

    ds    = v cos(e_th) / (1 - k e_y) * dt
    e_y  += v sin(e_th) * dt
    e_th += w * dt - k * ds
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import torch

from settings import (BASE_INPUTS, CURVATURE_SCALE_M, HEADING_SCALE_RAD, PREVIEW, SWING_SCALE_DEG,
                      TURN_RATE_SCALE_RAD_S, Y_SCALE_M, Settings)


@dataclass
class Paths:
    curvature: torch.Tensor   # (B, S) per piece, 1/m
    ends: torch.Tensor        # (B, S) path length where each piece ends; the last is inf
    length: torch.Tensor      # (B,) where the path that is driven ends (inf = never)

    def __len__(self) -> int:
        return self.curvature.shape[0]

    def at(self, s: torch.Tensor) -> torch.Tensor:
        """The curvature at path length s. s is (B,) or (B, K)."""
        flat = s.reshape(len(self), -1)
        piece = (flat.unsqueeze(-1) > self.ends[:, None, :-1]).sum(dim=-1)
        return torch.gather(self.curvature, 1, piece).reshape(s.shape)


def from_pieces(pieces: list[tuple[float, float]], batch: int = 1) -> Paths:
    """One path, repeated. pieces: (length_m, curvature_per_m) in order."""
    curvature = torch.tensor([[k for _, k in pieces]], dtype=torch.float32).repeat(batch, 1)
    ends = np.cumsum([length for length, _ in pieces])
    total = float(ends[-1])
    ends[-1] = np.inf
    return Paths(curvature, torch.tensor(ends[None, :], dtype=torch.float32).repeat(batch, 1),
                 torch.full((batch,), total))


def stack(many: list[Paths]) -> Paths:
    """Several paths as one batch. Shorter ones get pieces that are never reached."""
    most = max(p.curvature.shape[1] for p in many)

    def padded(t: torch.Tensor, fill: float) -> torch.Tensor:
        extra = most - t.shape[1]
        return t if extra == 0 else torch.cat([t, torch.full((t.shape[0], extra), fill)], dim=1)

    return Paths(torch.cat([padded(p.curvature, 0.0) for p in many]),
                 torch.cat([padded(p.ends, float("inf")) for p in many]),
                 torch.cat([p.length for p in many]))


def line(length_m: float, batch: int = 1) -> Paths:
    return from_pieces([(length_m, 0.0)], batch)


def line_arc_line(first_m: float, radius_m: float, degrees: float, last_m: float, batch: int = 1) -> Paths:
    arc = radius_m * abs(np.deg2rad(degrees))
    return from_pieces([(first_m, 0.0), (arc, np.sign(degrees) / radius_m), (last_m, 0.0)], batch)


def random_paths(batch: int, s: Settings, rng: torch.Generator, travel_m: float) -> Paths:
    """What tools/path_policy_data.cpp draws: straight, one arc, or up to three
    pieces joined somewhere in what the robot will drive and look ahead over."""
    def unit(*shape):
        return torch.rand(*shape, generator=rng)

    def some_curvature(n):
        arc = (unit(n) < 0.5).float()
        sign = torch.where(unit(n) < 0.5, -1.0, 1.0)
        return arc * sign * (0.02 + 0.98 * unit(n)) * s.max_curvature

    reach = travel_m + s.horizon * s.stride
    kind = unit(batch)
    one_arc = torch.where(unit(batch) < 0.5, -1.0, 1.0) * (0.02 + 0.98 * unit(batch)) * s.max_curvature
    pieces = torch.stack([some_curvature(batch) for _ in range(3)], dim=1)
    pieces = torch.where((kind < 0.40)[:, None], torch.zeros_like(pieces), pieces)
    pieces = torch.where(((kind >= 0.40) & (kind < 0.55))[:, None], one_arc[:, None].expand(-1, 3), pieces)
    first = unit(batch) * reach
    second = torch.where(unit(batch) < 0.4, first + unit(batch) * (reach - first),
                         torch.full((batch,), float("inf")))
    ends = torch.stack([first, second, torch.full((batch,), float("inf"))], dim=1)
    return Paths(pieces, ends, torch.full((batch,), float("inf")))


def preview(paths: Paths, along: torch.Tensor, s: Settings) -> torch.Tensor:
    """The curvature where the robot will be in the middle of each step MPC
    plans: (B, horizon). The follower's `steering_.curvature`."""
    k = torch.arange(s.horizon, dtype=torch.float32) + 0.5
    return paths.at(along[:, None] + k[None, :] * s.stride)


def policy_input(e_y: torch.Tensor, e_th: torch.Tensor, curvature_here: torch.Tensor,
                 ahead: torch.Tensor, swing_deg: torch.Tensor,
                 e_th_rate: torch.Tensor | None = None) -> torch.Tensor:
    """PathPolicy::make_input, for a batch: (B, 11), or (B, 12) with the rate
    the heading error is changing at."""
    steps = ahead.shape[1]
    bins = [ahead[:, b * steps // PREVIEW:(b + 1) * steps // PREVIEW].mean(dim=1) for b in range(PREVIEW)]
    cols = [e_y / Y_SCALE_M, e_th / HEADING_SCALE_RAD, curvature_here * CURVATURE_SCALE_M,
            ahead[:, 0] * CURVATURE_SCALE_M] + [b * CURVATURE_SCALE_M for b in bins] + \
           [swing_deg / SWING_SCALE_DEG]
    assert len(cols) == BASE_INPUTS
    if e_th_rate is not None:
        cols.append(e_th_rate / TURN_RATE_SCALE_RAD_S)
    return torch.stack(cols, dim=1)
