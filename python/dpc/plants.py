"""The robot models a controller is trained through, one 20 ms step at a time.

Each is a twin from python/twin, wrapped so that a whole batch of robots can
be stepped together and gradients flow from what the robot did back to what
it was told:

    start(batch, u0)   the robot has been told u0 = (v, w) for a while
                       (zeros: it stands still)
    step(u) -> y       told u = (v_cmd, w_cmd) for the next 20 ms, it does
                       y = (v, w)

Kinematic        does as told, at once (the model LQR and MPC plan with)
FittedPlant      the fitted lag per channel (python/twin/fitted_model.py)
GruPlant         a recurrent network twin, plain or as a correction on the
                 fitted lag (python/twin/gru_model.py)
Ensemble         several models side by side, each driving a share of the batch

The models are deterministic. What they leave unexplained in the logs is
added by Wobble: on the six random identification drives the turn rate
differs from the fitted model by 0.78 deg/s (rms) and the forward speed by
1.5 mm/s, and the turn rate's difference at one step resembles the one
before (correlation 0.75). A controller that is given the measured turn
rate has to learn how little one sample of it says.
"""

from __future__ import annotations

import json
import os
import sys

import numpy as np
import torch

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "twin"))
import fitted_model  # noqa: E402
import gru_model  # noqa: E402
from settings import DT  # noqa: E402


class Kinematic:
    name = "kinematics only"

    def start(self, batch: int, u0: torch.Tensor) -> None:
        pass

    def step(self, u: torch.Tensor) -> torch.Tensor:
        return u


class FittedPlant:
    """y = a y + (1 - a) (gain u + offset), for forward speed and turn rate."""

    def __init__(self, model: fitted_model.FittedModel, name: str = "fitted lag"):
        assert model.v.delay_steps == 0 and model.w.delay_steps == 0, "a dead time is not handled here"
        self.name = name
        self.model = model
        self.a = torch.exp(-DT / torch.tensor([model.v.time_constant_s, model.w.time_constant_s]))
        self.g = torch.tensor([model.v.gain, model.w.gain])
        self.o = torch.tensor([model.v.offset, model.w.offset])

    def start(self, batch: int, u0: torch.Tensor) -> None:
        self.y = self._steady(u0)

    def _steady(self, u: torch.Tensor) -> torch.Tensor:
        moving = (u.abs().sum(dim=1, keepdim=True) > 0).float()
        return self.g * u + self.o * moving

    def step(self, u: torch.Tensor) -> torch.Tensor:
        self.y = self.a * self.y + (1.0 - self.a) * self._steady(u)
        return self.y


class GruPlant:
    WARMUP = 25   # steps of history the twins were trained to start from

    def __init__(self, net: gru_model.GruTwin, name: str):
        self.net = net.eval()
        for p in self.net.parameters():
            p.requires_grad_(False)
        self.name = name
        self.fitted = None if net.fitted is None else FittedPlant(net.fitted)
        self.u_scale = torch.tensor(gru_model.U_SCALE, dtype=torch.float32)
        self.y_scale = torch.tensor(gru_model.Y_SCALE, dtype=torch.float32)

    def start(self, batch: int, u0: torch.Tensor) -> None:
        # The history the network is warmed up on: told u0 and doing what
        # the fitted lag settles at (u0 itself for the plain network: the
        # logs show the robot holds what it is asked within 2.5%).
        if self.fitted is not None:
            self.fitted.start(batch, u0)
            y0 = self.fitted.y
        else:
            y0 = u0
        h = torch.zeros(batch, self.net.hidden)
        x = torch.cat([u0 / self.u_scale, y0 / self.y_scale], dim=1)
        for _ in range(self.WARMUP):
            h = self.net.cell(x, h)
        self.h = h
        self.y = y0 / self.y_scale   # in network units

    def step(self, u: torch.Tensor) -> torch.Tensor:
        self.h = self.net.cell(torch.cat([u / self.u_scale, self.y], dim=1), self.h)
        y = self.net.out(self.h)
        if self.fitted is not None:
            y = y + self.fitted.step(u) / self.y_scale
        self.y = y
        return y * self.y_scale


class Ensemble:
    """Several models side by side: the first robots of the batch are the
    first model, the next ones the second, and so on. (What each robot is
    asked to drive is drawn at random anyway, so which model it gets needs
    no drawing.)"""

    def __init__(self, members: list, name: str, rng: torch.Generator | None = None):
        self.members = members
        self.name = name
        self.rng = rng

    def start(self, batch: int, u0: torch.Tensor) -> None:
        edges = [batch * i // len(self.members) for i in range(len(self.members) + 1)]
        self.parts = list(zip(edges[:-1], edges[1:]))
        for m, (a, b) in zip(self.members, self.parts):
            m.start(b - a, u0[a:b])

    def step(self, u: torch.Tensor) -> torch.Tensor:
        return torch.cat([m.step(u[a:b]) for m, (a, b) in zip(self.members, self.parts)], dim=0)


class Wobble:
    """What the models leave unexplained, as measured on the random drives."""

    def __init__(self, rng: torch.Generator, scale: float = 1.0,
                 v_rms: float = 0.0015, w_rms: float = float(np.deg2rad(0.78)), w_keeps: float = 0.75,
                 v_keeps: float = 0.3):
        self.rng = rng
        self.rms = scale * torch.tensor([v_rms, w_rms])
        self.keeps = torch.tensor([v_keeps, w_keeps])

    def start(self, batch: int) -> None:
        self.n = torch.randn(batch, 2, generator=self.rng) * self.rms

    def step(self) -> torch.Tensor:
        fresh = torch.randn(self.n.shape, generator=self.rng) * self.rms
        self.n = self.keeps * self.n + torch.sqrt(1.0 - self.keeps ** 2) * fresh
        return self.n


def load_fitted(folder: str) -> fitted_model.FittedModel:
    with open(os.path.join(folder, "fitted_model.json")) as f:
        d = json.load(f)
    return fitted_model.FittedModel(fitted_model.Channel(**d["v"]), fitted_model.Channel(**d["w"]))


def load_gru(folder: str, kind: str, seed: int, fitted: fitted_model.FittedModel) -> GruPlant:
    """kind: "gru" (the plain network) or "fitted_plus_gru" (the correction)."""
    state = torch.load(os.path.join(folder, f"{kind}_seed{seed}.pt"), map_location="cpu")
    net = gru_model.GruTwin(state["cell.weight_hh"].shape[1], fitted if kind == "fitted_plus_gru" else None)
    net.load_state_dict(state)
    label = "GRU" if kind == "gru" else "fitted + GRU"
    return GruPlant(net, f"{label} (seed {seed})")


def load_all(folder: str) -> dict:
    """Every model of a twin fit folder (python/twin/identify.py --out), by name."""
    fitted = load_fitted(folder)
    plants = {"kinematics only": Kinematic(), "fitted lag": FittedPlant(fitted)}
    for kind in ("fitted_plus_gru", "gru"):
        for seed in range(10):
            if os.path.exists(os.path.join(folder, f"{kind}_seed{seed}.pt")):
                p = load_gru(folder, kind, seed, fitted)
                plants[p.name] = p
    return plants
