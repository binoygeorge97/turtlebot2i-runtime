#!/usr/bin/env python3
"""Draws a controller and the network that copies it on the same path, from
kobuki_drive's --log file.

usage: plot_copy.py [--title TEXT] [--seconds N] LOG.csv OUT.png
                    TITLE:TEACHER_MOVE:NETWORK_MOVE[:SWING_DEG] ...

One column per pair. Rows: sideways error, heading error, the turn rate asked
for, and how far the network's drive was from its teacher's. Needs matplotlib,
so it is for the laptop, not the robot.

  plot_copy.py nn.csv copy.png "LQR:1:2" "MPC, swing up to 15:5:6:15" "MPC, swing up to 8:7:8:8"

A move written FILE@MOVE is read from that log, not from LOG.csv. That is for
runs on the robot, where the controller and its copy drove on different days:

  plot_copy.py --title "On the robot" nn_run2.csv robot.png "LQR:lqr_runB2.csv@3:1"
"""
import csv
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

TEACHER = "#257de0"
NETWORK = "#f47230"
TEXT = "#191919"
SECOND = "#666666"
GRID = "#e6e6e6"
SECONDS = 24.0
HEADING = "A line 2 m long and 10 cm to the right: each controller and its network copy"

args = sys.argv[1:]
while args and args[0] in ("--title", "--seconds"):
    if len(args) < 2:
        sys.exit(__doc__)
    if args[0] == "--title":
        HEADING = args[1]
    else:
        SECONDS = float(args[1])
    args = args[2:]
if len(args) < 3:
    sys.exit(__doc__)
log, out, pairs = args[0], args[1], [p.split(":") for p in args[2:]]
logs = {}


def path_rows(name):
    """The rows of a log in which a path was being driven. Logs older than the
    state column have no paused rows to leave out."""
    if name not in logs:
        logs[name] = [r for r in csv.DictReader(open(name))
                      if r["kind"] == "p" and r.get("state", "r") == "r"]
    return logs[name]


def run(spec):
    name, move = spec.rsplit("@", 1) if "@" in spec else (log, spec)
    mine = [r for r in path_rows(name) if r["move"] == move]
    if not mine:
        sys.exit("no path with move number %s in %s" % (move, name))
    t0 = float(mine[0]["t_s"])
    return {
        "t": np.array([float(r["t_s"]) - t0 for r in mine]),
        "y": np.array([float(r["cross_track_mm"]) for r in mine]),
        "th": np.array([-float(r["heading_error_deg"]) for r in mine]),
        "w": np.array([float(r["w_target_deg_s"]) for r in mine]),
    }


plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 9, "text.color": TEXT,
                     "axes.labelcolor": SECOND, "xtick.color": SECOND, "ytick.color": SECOND})
names = ["Sideways error (mm)", "Heading error (degrees)", "Turn rate asked for (degrees/s)",
         "Network minus teacher,\nsideways (mm)"]
fig, axes = plt.subplots(4, len(pairs), figsize=(3.9 * len(pairs) + 0.6, 9.2), sharex=True,
                         sharey="row", squeeze=False,
                         gridspec_kw={"height_ratios": [1, 1, 1, 0.7]})
grid = np.arange(0.0, SECONDS, 0.02)
for col, pair in enumerate(pairs):
    title, teacher, network = pair[0], run(pair[1]), run(pair[2])
    swing = float(pair[3]) if len(pair) > 3 else None
    for row, key in enumerate(["y", "th", "w"]):
        ax = axes[row][col]
        ax.plot(teacher["t"], teacher[key], color=TEACHER, linewidth=4.0, solid_capstyle="round")
        ax.plot(network["t"], network[key], color=NETWORK, linewidth=1.5)
    if swing is not None:
        sign = 1.0 if teacher["th"][np.argmax(np.abs(teacher["th"]))] > 0 else -1.0
        axes[1][col].axhline(sign * swing, color=SECOND, linewidth=1.5, dashes=(6, 4))
        axes[1][col].annotate("swing limit %g" % swing, (SECONDS, sign * swing), xytext=(-4, 10 * sign),
                              textcoords="offset points", ha="right", va="center", color=SECOND)
    gap = np.interp(grid, network["t"], network["y"]) - np.interp(grid, teacher["t"], teacher["y"])
    axes[3][col].plot(grid, gap, color=NETWORK, linewidth=2.0)
    axes[3][col].annotate("largest %.1f mm" % np.abs(gap).max(), (0.97, 0.9), xycoords="axes fraction",
                          ha="right", va="top", color=TEXT)
    axes[0][col].set_title(title, fontsize=10.5, color=TEXT, loc="left", pad=8)
    axes[3][col].set_xlabel("Seconds since the path began")
for row in range(4):
    axes[row][0].set_ylabel(names[row])
    for ax in axes[row]:
        ax.set_xlim(0.0, SECONDS)
        ax.grid(True, color=GRID, linewidth=1.0)
        ax.set_axisbelow(True)
        for side in ("top", "right"):
            ax.spines[side].set_visible(False)
        for side in ("left", "bottom"):
            ax.spines[side].set_color(GRID)
        ax.tick_params(length=0)
reach = max(1.0, np.ceil(max(np.abs(line.get_ydata()).max() for ax in axes[3] for line in ax.lines)))
for ax in axes[3]:
    ax.set_ylim(-reach, reach)
fig.legend(handles=[plt.Line2D([], [], color=TEACHER, linewidth=4.0, label="The controller itself"),
                    plt.Line2D([], [], color=NETWORK, linewidth=1.5, label="The network that copies it")],
           loc="upper left", bbox_to_anchor=(0.06, 0.965), ncols=2, frameon=False, fontsize=9.5)
fig.suptitle(HEADING,
             x=0.065, y=0.99, ha="left", fontsize=12, color=TEXT)
fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.945))
fig.savefig(out, dpi=170, facecolor="white")
print("wrote", out)
