"""A small recurrent network as a model of the robot (PyTorch).

One step of the network is one 20 ms step of the robot:

    h[k+1] = GRU([u[k], y[k]], h[k])        y[k+1] = start[k+1] + out(h[k+1])

u is the command and y what the robot did (forward speed, turn rate). While
warming up, y[k] is the measured value; after that it is the network's own
last answer, so the network runs on commands alone, like a simulator. It is
trained that way too: shown WARMUP steps of a logged run, then asked for the
next `horizon` steps from the commands, and the error is taken over all of
those steps. Training on one-step predictions instead gives a model that
looks good one step ahead and drifts when it has to run by itself.

"start" is zero for the plain network. With a fitted delay-plus-lag model
(fitted_model.py) it is that model's answer, and the network only learns the
correction on top.

Everything is differentiable, which is what training a controller through
the model (differentiable predictive control) needs later.
"""

from __future__ import annotations

import numpy as np
import torch
from torch import nn

import fitted_model
from drive_logs import DT, Run

# Sizes the signals are divided by before they reach the network.
U_SCALE = np.array([0.05, 0.10])   # m/s, rad/s
Y_SCALE = np.array([0.05, 0.10])


class GruTwin(nn.Module):
    def __init__(self, hidden: int = 32, fitted: fitted_model.FittedModel | None = None):
        super().__init__()
        self.hidden = hidden
        self.fitted = fitted
        self.cell = nn.GRUCell(4, hidden)
        self.out = nn.Linear(hidden, 2)
        if fitted is not None:
            # Start as the fitted model exactly: no correction yet.
            nn.init.zeros_(self.out.weight)
            nn.init.zeros_(self.out.bias)

    def forward(self, u_hist: torch.Tensor, y_hist: torch.Tensor, u_future: torch.Tensor,
                start: torch.Tensor | None = None) -> torch.Tensor:
        """All in network units. u_hist (B, W, 2), y_hist (B, W+1, 2),
        u_future (B, N, 2), start (B, N, 2) or None. Returns (B, N, 2)."""
        h = u_hist.new_zeros(u_hist.shape[0], self.hidden)
        for k in range(u_hist.shape[1]):
            h = self.cell(torch.cat([u_hist[:, k], y_hist[:, k]], dim=1), h)
        y = y_hist[:, -1]
        answers = []
        for k in range(u_future.shape[1]):
            h = self.cell(torch.cat([u_future[:, k], y], dim=1), h)
            y = self.out(h)
            if start is not None:
                y = y + start[:, k]
            answers.append(y)
        return torch.stack(answers, dim=1)

    # ---- in the robot's units, for evaluate.py ----
    def fitted_start(self, u_hist: np.ndarray, y_hist: np.ndarray, u_future: np.ndarray) -> np.ndarray | None:
        if self.fitted is None:
            return None
        return fitted_model.FittedSimulator(self.fitted).rollout(u_hist, y_hist, u_future)

    @torch.no_grad()
    def rollout(self, u_hist: np.ndarray, y_hist: np.ndarray, u_future: np.ndarray) -> np.ndarray:
        start = self.fitted_start(u_hist, y_hist, u_future)
        t = lambda a, s: torch.as_tensor(a / s, dtype=torch.float32)
        y = self.forward(t(u_hist, U_SCALE), t(y_hist, Y_SCALE), t(u_future, U_SCALE),
                         None if start is None else t(start, Y_SCALE))
        return y.numpy().astype(np.float64) * Y_SCALE


def training_windows(runs: list[Run], warmup: int, horizon: int, stride: int):
    """Windows cut from the runs, with rest before each run's first step."""
    u_hist, y_hist, u_fut, y_fut = [], [], [], []
    for run in runs:
        u = np.concatenate([np.zeros((warmup, 2)), run.u])
        y = np.concatenate([np.zeros((warmup, 2)), run.y])
        for k in range(warmup, len(u) - horizon, stride):
            u_hist.append(u[k - warmup:k])
            y_hist.append(y[k - warmup:k + 1])
            u_fut.append(u[k:k + horizon])
            y_fut.append(y[k + 1:k + horizon + 1])
    return tuple(np.stack(a) for a in (u_hist, y_hist, u_fut, y_fut))


def train(model: GruTwin, train_runs: list[Run], val_runs: list[Run], *, warmup: int = 25,
          horizon: int = 150, stride: int = 5, epochs: int = 60, batch: int = 128,
          lr: float = 3e-3, pose_weight: float = 1.0, seed: int = 0, log=print) -> dict:
    """Fits the network; keeps the weights that did best on val_runs.

    The loss is the squared error of both speeds over the whole horizon, plus
    the squared error of the distance and heading they add up to (so that a
    small steady error in a speed, which the noisy samples hide, still counts).
    """
    torch.manual_seed(seed)
    rng = np.random.default_rng(seed)

    def tensors(runs):
        u_hist, y_hist, u_fut, y_fut = training_windows(runs, warmup, horizon, stride)
        start = model.fitted_start(u_hist, y_hist, u_fut)
        t = lambda a, s: torch.as_tensor(a / s, dtype=torch.float32)
        return (t(u_hist, U_SCALE), t(y_hist, Y_SCALE), t(u_fut, U_SCALE), t(y_fut, Y_SCALE),
                None if start is None else t(start, Y_SCALE))

    def loss_of(data, idx):
        u_hist, y_hist, u_fut, y_fut, start = data
        pred = model(u_hist[idx], y_hist[idx], u_fut[idx], None if start is None else start[idx])
        err = pred - y_fut[idx]
        speed = (err ** 2).mean()
        # What the speed errors add up to over the horizon: distance in
        # millimetres and heading in degrees.
        distance = torch.cumsum(err[..., 0], dim=1) * (Y_SCALE[0] * DT * 1000.0)
        heading = torch.cumsum(err[..., 1], dim=1) * (Y_SCALE[1] * DT * 180.0 / np.pi)
        return speed + pose_weight * ((distance ** 2).mean() + (heading ** 2).mean())

    tr = tensors(train_runs)
    va = tensors(val_runs)
    n = len(tr[0])
    opt = torch.optim.Adam(model.parameters(), lr=lr)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, epochs)
    best = (float("inf"), None, -1)
    for epoch in range(epochs):
        model.train()
        order = rng.permutation(n)
        total = 0.0
        for i in range(0, n, batch):
            idx = torch.as_tensor(order[i:i + batch])
            opt.zero_grad()
            loss = loss_of(tr, idx)
            loss.backward()
            nn.utils.clip_grad_norm_(model.parameters(), 1.0)
            opt.step()
            total += loss.item() * len(idx)
        sched.step()
        model.eval()
        with torch.no_grad():
            val = float(loss_of(va, torch.arange(len(va[0]))))
        if val < best[0]:
            best = (val, {k: v.clone() for k, v in model.state_dict().items()}, epoch)
        if epoch % 5 == 0 or epoch == epochs - 1:
            log(f"  epoch {epoch:3d}  train {total / n:.4f}  val {val:.4f}")
    model.load_state_dict(best[1])
    model.eval()
    return {"best_val": best[0], "best_epoch": best[2], "windows": n}
