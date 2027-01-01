"""The controllers that can steer a simulated drive, and the file a trained one is kept in.

Every controller here answers the same question the follower asks once per
packet: given where the robot is on its path (an Obs), which turn rate, as a
share of the turn rate there is? The answer is clipped to -1..1 by whoever
asks, as the follower clips it.

MlpPolicy    a feed-forward network. With 11 inputs it is exactly what
             src/control/path_policy.hpp runs (the copies of LQR and MPC are
             read into one, to drive beside the others). With 12 it is also
             given how fast the heading error is changing, measured as the
             follower measures it, which is how a controller can know about
             the turning lag.
GruPolicy    a recurrent network: it is given the same things plus its own
             last answer and the unsmoothed turn rate, and keeps a memory.
LqrPolicy    the LQR law, as the follower applies it.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import torch
from torch import nn

from lqr import LqrTable
from paths import policy_input
from settings import BASE_INPUTS, Settings


@dataclass
class Obs:
    e_y: torch.Tensor             # (B,) m
    e_th: torch.Tensor            # (B,) rad
    curvature_here: torch.Tensor  # (B,) 1/m
    ahead: torch.Tensor           # (B, horizon) the path's curvature over MPC's plan
    swing_deg: torch.Tensor       # (B,)
    e_th_rate: torch.Tensor       # (B,) rad/s: heading error's change over the last 3 packets
    e_th_rate_1: torch.Tensor     # (B,) the same over the last packet alone
    last_share: torch.Tensor      # (B,) what was sent on the packet before


class MlpPolicy(nn.Module):
    def __init__(self, s: Settings, inputs: int = BASE_INPUTS + 1, hidden: tuple[int, ...] = (64, 64),
                 teacher: str = "dpc", lag_s: float = 0.0, fixed_swing_deg: float | None = None):
        super().__init__()
        assert inputs in (BASE_INPUTS, BASE_INPUTS + 1)
        self.s = s
        self.inputs = inputs
        self.teacher = teacher
        self.lag_s = lag_s                      # MPC's "told of the lag": see path_follower.hpp
        self.fixed_swing_deg = fixed_swing_deg  # the copy of LQR is always given 40
        sizes = [inputs, *hidden, 1]
        parts: list[nn.Module] = []
        for i in range(len(sizes) - 1):
            parts.append(nn.Linear(sizes[i], sizes[i + 1]))
            if i < len(sizes) - 2:
                parts.append(nn.ReLU())
        self.net = nn.Sequential(*parts)

    def reset(self, batch: int) -> None:
        pass

    def act(self, o: Obs) -> torch.Tensor:
        e_y, e_th = o.e_y, o.e_th
        if self.lag_s:
            e_y = e_y + self.lag_s * self.s.speed * o.e_th
            e_th = e_th + self.lag_s * o.e_th_rate
        swing = o.swing_deg if self.fixed_swing_deg is None else torch.full_like(o.swing_deg, self.fixed_swing_deg)
        rate = None
        if self.inputs > BASE_INPUTS:
            rate = o.e_th_rate.clamp(-2.0 * self.s.w_limit, 2.0 * self.s.w_limit)
        return self.net(policy_input(e_y, e_th, o.curvature_here, o.ahead, swing, rate)).squeeze(1)

    def parameters_count(self) -> int:
        return sum(p.numel() for p in self.parameters())


class GruPolicy(nn.Module):
    def __init__(self, s: Settings, hidden: int = 32):
        super().__init__()
        self.s = s
        self.hidden = hidden
        self.cell = nn.GRUCell(BASE_INPUTS + 2, hidden)
        self.out = nn.Sequential(nn.Linear(hidden + BASE_INPUTS, 32), nn.ReLU(), nn.Linear(32, 1))
        self.teacher = "dpc"

    def reset(self, batch: int) -> None:
        self.h = torch.zeros(batch, self.hidden)

    def act(self, o: Obs) -> torch.Tensor:
        base = policy_input(o.e_y, o.e_th, o.curvature_here, o.ahead, o.swing_deg)
        limit = 3.0 * self.s.w_limit
        x = torch.cat([base, (o.e_th_rate_1.clamp(-limit, limit) / self.s.w_limit)[:, None],
                       o.last_share[:, None]], dim=1)
        self.h = self.cell(x, self.h)
        return self.out(torch.cat([self.h, base], dim=1)).squeeze(1)

    def parameters_count(self) -> int:
        return sum(p.numel() for p in self.parameters())


class LqrPolicy:
    teacher = "lqr"

    def __init__(self, s: Settings):
        self.s = s
        self.table = LqrTable(s)

    def reset(self, batch: int) -> None:
        pass

    def act(self, o: Obs) -> torch.Tensor:
        gain = torch.as_tensor(self.table.gain(o.curvature_here.detach().numpy()), dtype=torch.float32)
        k_y, k_th = gain[:, 0], gain[:, 1]
        clip = np.deg2rad(self.s.max_approach_deg) * k_th / k_y
        e_y = torch.maximum(torch.minimum(o.e_y, clip), -clip)
        return (self.s.speed * o.curvature_here - k_y * e_y - k_th * o.e_th) / self.s.w_limit


# ---- The policy file (src/control/path_policy.hpp reads it) --------------------------

def head(s: Settings, teacher: str) -> str:
    return ("tb_path_policy 1\n"
            f"teacher {teacher}\n"
            f"speed_m_s {s.speed:.9g}\n"
            f"turn_limit_rad_s {s.w_limit:.9g}\n"
            f"y_tolerance_m {s.y_tolerance_m:.9g}\n"
            f"heading_tolerance_deg {s.heading_tolerance_deg:.9g}\n"
            f"horizon {s.horizon}\n"
            f"step_s {s.step_s:.9g}\n"
            f"max_e_y_m {s.max_e_y_m:.9g}\n"
            f"max_e_th_deg {s.max_e_th_deg:.9g}\n"
            f"max_curvature_per_m {s.max_curvature * 1.005:.9g}\n"
            f"swing_deg {s.min_swing_deg:.9g} {s.max_swing_deg:.9g}\n")


def write_policy(path: str, policy: MlpPolicy) -> None:
    linears = [m for m in policy.net if isinstance(m, nn.Linear)]
    with open(path, "w") as f:
        f.write(head(policy.s, policy.teacher))
        f.write(f"layers {len(linears)}\n")
        for i, layer in enumerate(linears):
            w = layer.weight.detach().numpy()
            b = layer.bias.detach().numpy()
            f.write(f"layer {w.shape[1]} {w.shape[0]} {'linear' if i == len(linears) - 1 else 'relu'}\n")
            for row in w:
                f.write(" ".join("%.9g" % x for x in row) + "\n")
            f.write(" ".join("%.9g" % x for x in b) + "\n")
        f.write("end\n")


def read_policy(path: str, s: Settings, lag_s: float = 0.0) -> MlpPolicy:
    """A policy file as a network. Refuses one made for other settings."""
    words = open(path).read().split()
    if words[:2] != ["tb_path_policy", "1"] or words[2] != "teacher":
        raise ValueError(f"{path}: not a path policy file")
    teacher = words[3]
    made_for = {words[i]: float(words[i + 1]) for i in range(4, words.index("swing_deg"), 2)}
    for key, mine in (("speed_m_s", s.speed), ("turn_limit_rad_s", s.w_limit),
                      ("y_tolerance_m", s.y_tolerance_m), ("heading_tolerance_deg", s.heading_tolerance_deg),
                      ("horizon", s.horizon), ("step_s", s.step_s)):
        if abs(made_for[key] - mine) > 1e-3 * abs(mine):
            raise ValueError(f"{path}: made for {key} {made_for[key]}, not {mine}")
    at = words.index("layers")
    count = int(words[at + 1])
    at += 2
    layers = []
    for _ in range(count):
        n_in, n_out = int(words[at + 1]), int(words[at + 2])
        at += 4
        w = np.array(words[at:at + n_in * n_out], dtype=np.float32).reshape(n_out, n_in)
        at += n_in * n_out
        b = np.array(words[at:at + n_out], dtype=np.float32)
        at += n_out
        layers.append((w, b))
    if words[at] != "end":
        raise ValueError(f"{path}: cut short")
    policy = MlpPolicy(s, inputs=layers[0][0].shape[1], hidden=tuple(w.shape[0] for w, _ in layers[:-1]),
                       teacher=teacher, lag_s=lag_s,
                       fixed_swing_deg=40.0 if teacher == "lqr" else None)
    with torch.no_grad():
        for layer, (w, b) in zip([m for m in policy.net if isinstance(m, nn.Linear)], layers):
            layer.weight.copy_(torch.from_numpy(w))
            layer.bias.copy_(torch.from_numpy(b))
    return policy.eval()


def load(path: str, s: Settings, lag_s: float = 0.0):
    """A controller from its file: a policy file, or a recurrent one's PyTorch weights (.pt)."""
    if path.endswith(".pt"):
        saved = torch.load(path, map_location="cpu")
        policy = GruPolicy(s, hidden=saved["hidden"])
        policy.load_state_dict(saved["state"])
        return policy.eval()
    return read_policy(path, s, lag_s)
