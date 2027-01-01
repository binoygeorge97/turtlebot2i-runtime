#!/usr/bin/env python3
"""Trains the small network that steers along a path in place of LQR or MPC.

usage: train_path_policy.py --data FILE [FILE ...] --out POLICY.txt
                            [--hidden 32 32] [--epochs 60] [--start POLICY.txt] [--seed 1]

The data comes from build/path_policy_data: rows of the network's 11 inputs
and the turn rate the teacher gave there (as a share of the turn rate limit,
-1 to 1). FILE.meta of the first file says what the data was made for and
becomes the head of the policy file. The result is the text file that
src/control/path_policy.hpp reads; nothing else of this script reaches the
robot.

The network: 11 inputs, hidden layers with relu, one output. See
path_policy.hpp for why relu.

The loss. The teacher's answer is clipped at the turn rate limit, and the
follower clips the network's answer the same way. So where the teacher says
"flat out" (+1 or -1) any answer at or beyond the limit is right, and only
an answer short of the limit is an error:

    teacher inside the limits:   (z - y)^2
    teacher at +1:               max(0, 1 - z)^2
    teacher at -1:               max(0, 1 + z)^2

Clipping z before the squared error instead would have the same lowest
point, but no slope where z is beyond the wrong limit, and a network that
starts there never learns its way out.

Needs numpy and PyTorch (pip install torch). Runs in a minute or two on a
laptop without a graphics card.
"""
import argparse
import sys
import time

import numpy as np
import torch

INPUTS = 11
ROW = INPUTS + 1


def read_policy(path):
    """The layers of a policy file, as [(weight, bias, kind)], and its head."""
    words = open(path).read().split()
    at = words.index("layers")
    head = words[:at]
    count = int(words[at + 1])
    at += 2
    layers = []
    for _ in range(count):
        assert words[at] == "layer", "not a policy file: " + path
        n_in, n_out, kind = int(words[at + 1]), int(words[at + 2]), words[at + 3]
        at += 4
        w = np.array(words[at:at + n_in * n_out], dtype=np.float32).reshape(n_out, n_in)
        at += n_in * n_out
        b = np.array(words[at:at + n_out], dtype=np.float32)
        at += n_out
        layers.append((w, b, kind))
    assert words[at] == "end", "not a policy file: " + path
    return head, layers


def write_policy(path, meta, model):
    linears = [m for m in model if isinstance(m, torch.nn.Linear)]
    with open(path, "w") as f:
        f.write(meta.rstrip("\n") + "\n")
        f.write("layers %d\n" % len(linears))
        for i, layer in enumerate(linears):
            w = layer.weight.detach().numpy()
            b = layer.bias.detach().numpy()
            f.write("layer %d %d %s\n" % (w.shape[1], w.shape[0],
                                          "linear" if i == len(linears) - 1 else "relu"))
            for row in w:
                f.write(" ".join("%.9g" % x for x in row) + "\n")
            f.write(" ".join("%.9g" % x for x in b) + "\n")
        f.write("end\n")


def loss_of(z, y):
    high = y >= 1.0 - 1e-6
    low = y <= -1.0 + 1e-6
    inside = (z - y) ** 2
    at_high = torch.clamp(1.0 - z, min=0.0) ** 2
    at_low = torch.clamp(1.0 + z, min=0.0) ** 2
    return torch.where(high, at_high, torch.where(low, at_low, inside)).mean()


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--data", nargs="+", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--hidden", nargs="+", type=int, default=[32, 32])
    parser.add_argument("--epochs", type=int, default=60)
    parser.add_argument("--batch", type=int, default=1024)
    parser.add_argument("--rate", type=float, default=3e-3, help="learning rate at the start")
    parser.add_argument("--start", help="a policy file to carry on training from")
    parser.add_argument("--seed", type=int, default=1)
    args = parser.parse_args()

    torch.manual_seed(args.seed)
    np.random.seed(args.seed)

    meta = open(args.data[0] + ".meta").read()
    for other in args.data[1:]:
        if open(other + ".meta").read() != meta:
            sys.exit("%s was made for other settings than %s" % (other, args.data[0]))
    data = np.concatenate([np.fromfile(f, dtype="<f4").reshape(-1, ROW) for f in args.data])
    if not np.isfinite(data).all():
        sys.exit("the data holds values that are not numbers")
    np.random.shuffle(data)
    held_back = max(1000, len(data) // 20)   # never trained on: the honest error
    test, train = data[:held_back], data[held_back:]
    x = torch.from_numpy(train[:, :INPUTS].copy())
    y = torch.from_numpy(train[:, INPUTS:].copy())
    x_test = torch.from_numpy(test[:, :INPUTS].copy())
    y_test = torch.from_numpy(test[:, INPUTS:].copy())

    sizes = [INPUTS] + args.hidden + [1]
    parts = []
    for i in range(len(sizes) - 1):
        parts.append(torch.nn.Linear(sizes[i], sizes[i + 1]))
        if i < len(sizes) - 2:
            parts.append(torch.nn.ReLU())
    model = torch.nn.Sequential(*parts)
    if args.start:
        _, layers = read_policy(args.start)
        linears = [m for m in model if isinstance(m, torch.nn.Linear)]
        if [tuple(l.weight.shape) for l in linears] != [w.shape for w, _, _ in layers]:
            sys.exit("--start is a network of another shape than --hidden")
        with torch.no_grad():
            for layer, (w, b, _) in zip(linears, layers):
                layer.weight.copy_(torch.from_numpy(w))
                layer.bias.copy_(torch.from_numpy(b))

    count = sum(p.numel() for p in model.parameters())
    print("%d rows to train on, %d held back; network %s, %d numbers to learn" % (
        len(train), len(test), " -> ".join(str(s) for s in sizes), count))

    steps_per_epoch = (len(train) + args.batch - 1) // args.batch
    optimizer = torch.optim.Adam(model.parameters(), lr=args.rate)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(
        optimizer, T_max=args.epochs * steps_per_epoch, eta_min=args.rate / 300.0)

    def errors():
        with torch.no_grad():
            e = (model(x_test).clamp(-1.0, 1.0) - y_test).abs().squeeze(1).numpy()
        return np.sqrt((e ** 2).mean()), np.quantile(e, 0.99), e.max()

    started = time.time()
    for epoch in range(args.epochs):
        order = torch.randperm(len(train))
        total = 0.0
        for i in range(0, len(train), args.batch):
            pick = order[i:i + args.batch]
            loss = loss_of(model(x[pick]), y[pick])
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()
            schedule.step()
            total += loss.item() * len(pick)
        if epoch % 5 == 4 or epoch == args.epochs - 1:
            rms, p99, worst = errors()
            print("epoch %3d  loss %.6f   held back: typical (rms) %.4f, 99 in 100 under %.4f, "
                  "worst %.4f   %.0f s" % (epoch + 1, total / len(train), rms, p99, worst,
                                           time.time() - started), flush=True)

    write_policy(args.out, meta, model)
    print("wrote", args.out)


if __name__ == "__main__":
    main()
