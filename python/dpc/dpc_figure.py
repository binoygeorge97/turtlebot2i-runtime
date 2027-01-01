"""The picture compare.py saves: one drive in time, and the swing limit on every model.

Needs matplotlib. Can also be run on a compare.json that is already there:

    python3 python/dpc/dpc_figure.py compare.json picture.png ["DPC label"]
"""

from __future__ import annotations

import json
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

INK = "#191919"
MUTED = "#666666"
GRID = "#e6e6e6"
# One colour per controller, the same in every panel.
COLOURS = ["#257de0", "#00b894", "#f47230"]   # MPC, MPC told of the lag, the trained controller


def _style(ax, title: str, ylabel: str, xlabel: str = "") -> None:
    ax.set_title(title, loc="left", fontsize=10.5, color=INK, pad=8)
    ax.set_ylabel(ylabel, fontsize=9, color=MUTED)
    if xlabel:
        ax.set_xlabel(xlabel, fontsize=9, color=MUTED)
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(GRID)
    ax.tick_params(colors=MUTED, labelsize=8.5, length=0)


def draw(results: dict, path: str, dpc: str | None = None, model: str = "GRU (seed 0)",
         case: str = "line15", limit: float = 15.0) -> str:
    dpc = dpc or next(name for name in results if name not in ("LQR", "MPC", "MPC, told of the lag"))
    shown = {"MPC": "MPC", "MPC, told of the lag": "MPC, told of the lag (0.26 s)", dpc: dpc}
    colour = dict(zip(shown, COLOURS))
    if model not in results[dpc]:
        model = next(m for m in results[dpc] if m != "kinematics only")

    fig = plt.figure(figsize=(12.5, 8.4), dpi=160, facecolor="white")
    grid = fig.add_gridspec(2, 6, height_ratios=[1.0, 0.9], hspace=0.45, wspace=1.1,
                            left=0.06, right=0.97, top=0.89, bottom=0.10)
    fig.suptitle(f"A controller trained through the robot's twin beside MPC: 2 m line, 10 cm to the right, "
                 f"swing held to {limit:.0f} degrees\nsimulated on the twin \"{model}\"; one step is 20 ms",
                 x=0.06, ha="left", fontsize=12, color=INK)

    def series(name, key):
        tr = results[name][model][case]["trace"]
        y = np.asarray(tr[key])
        return np.arange(len(y)) * tr["step_s"], y

    # ---- sideways error ----
    ax = fig.add_subplot(grid[0, 0:2])
    for name in shown:
        t, y = series(name, "e_y_mm")
        ax.plot(t[t <= 20], y[t <= 20], color=colour[name], linewidth=2, label=shown[name])
    ax.axhline(10, color=MUTED, linewidth=0.8, linestyle=(0, (4, 3)))
    ax.text(19.8, 11.5, "1 cm", color=MUTED, fontsize=8.5, ha="right")
    _style(ax, "Sideways error", "mm left of the line", "seconds")
    ax.legend(loc="upper right", fontsize=8.5, frameon=False, labelcolor=INK)

    # ---- heading error ----
    ax = fig.add_subplot(grid[0, 2:4])
    for name in shown:
        t, y = series(name, "e_th_deg")
        ax.plot(t[t <= 20], -y[t <= 20], color=colour[name], linewidth=2)
    ax.axhline(limit, color=MUTED, linewidth=0.8, linestyle=(0, (4, 3)))
    ax.text(19.8, limit + 0.4, f"swing limit, {limit:.0f} degrees", color=MUTED, fontsize=8.5, ha="right")
    _style(ax, "Nose off the path's direction", "degrees towards the line", "seconds")

    # ---- turn rate ----
    ax = fig.add_subplot(grid[0, 4:6])
    for name in shown:
        t, y = series(name, "share")
        ax.plot(t[t <= 20], 100 * y[t <= 20], color=colour[name], linewidth=1.6)
    _style(ax, "Turn rate asked for", "% of the 6.2 deg/s there is", "seconds")

    # ---- the limit, close up ----
    ax = fig.add_subplot(grid[1, 0:3])
    peak = 0.0
    for row, name in enumerate(shown):
        t, y = series(name, "e_th_deg")
        keep = (t >= 1.5) & (t <= 9.0)
        ax.plot(t[keep], -y[keep], color=colour[name], linewidth=2)
        top = float((-y).max())
        peak = max(peak, top)
        # The largest swing of each, as a small table: the peaks sit too close to label on the curves.
        ax.plot([0.22, 0.25], [0.30 - 0.075 * row] * 2, color=colour[name], linewidth=2,
                transform=ax.transAxes)
        ax.text(0.265, 0.30 - 0.075 * row, f"{shown[name]}: largest {top:.1f}", transform=ax.transAxes,
                fontsize=8.5, color=INK, va="center")
    ax.axhline(limit, color=MUTED, linewidth=0.8, linestyle=(0, (4, 3)))
    ax.set_ylim(limit - 2.0, max(peak, limit) + 0.6)
    _style(ax, "The same, close to the limit: who goes past it", "degrees", "seconds")

    # ---- the limit on every model: one panel per limit ----
    models = list(results[dpc])
    short = [m.replace("kinematics only", "as\ntold").replace("fitted lag", "lag")
              .replace("fitted + GRU (seed ", "lag\n+net\n").replace("GRU (seed ", "net\n").replace(")", "")
             for m in models]
    spans = []
    axes = []
    for column, (c, lim) in enumerate((("line15", 15.0), ("line8", 8.0))):
        ax = fig.add_subplot(grid[1, 3:6].subgridspec(1, 2, wspace=0.12)[0, column])
        for i, name in enumerate(shown):
            over = [results[name][m][c]["clean"]["swing_deg"] - lim for m in models]
            x = np.arange(len(models)) + (i - 1) * 0.24
            ax.scatter(x, over, s=40, color=colour[name], edgecolor="white", linewidth=1.0, zorder=3)
            spans += over
        ax.axhline(0, color=MUTED, linewidth=0.8, linestyle=(0, (4, 3)))
        ax.set_xticks(np.arange(len(models)))
        ax.set_xticklabels(short, fontsize=7)
        _style(ax, f"Largest swing, limit {lim:.0f} degrees" if column == 0 else f"limit {lim:.0f} degrees",
               "degrees past the limit" if column == 0 else "")
        axes.append(ax)
    for ax in axes:
        ax.set_ylim(min(min(spans), -0.3) - 0.2, max(max(spans), 0.6) + 0.2)
    axes[1].tick_params(labelleft=False)
    fig.text(0.97, 0.012, "by the model the drive was simulated on: as told (no lag), the fitted lag, "
             "the lag + a correcting network (3 seeds), a network alone (3 seeds)",
             ha="right", fontsize=8.5, color=MUTED)

    fig.savefig(path)
    plt.close(fig)
    return path


if __name__ == "__main__":
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    with open(sys.argv[1]) as f:
        print(draw(json.load(f)["results"], sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else None))
