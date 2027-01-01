"""The picture identify.py saves: one held-back run against the models, and
the scores. Needs matplotlib."""

from __future__ import annotations

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

import evaluate  # noqa: E402
from drive_logs import DT  # noqa: E402

INK = "#191919"
MUTED = "#666666"
GRID = "#e6e6e6"
MEASURED = "#9c9c9c"
COLOURS = {"kinematics only": "#00b894", "fitted delay + lag": "#257de0", "GRU": "#f47230"}


def _family(name: str) -> str:
    return name.split(" (seed")[0]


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


def draw(models: dict, scores: dict, test_runs: list, path: str) -> str:
    import identify

    # One model per family in the curves: the first seed of each network.
    shown = {}
    for name, model in models.items():
        if _family(name) in COLOURS and _family(name) not in shown:
            shown[_family(name)] = model
    run = max(test_runs, key=lambda r: float(np.ptp(r.u[:, 1])))   # the run that turns most
    t = np.arange(1, len(run)) * DT
    sims = {name: identify.whole_run(model, run) for name, model in shown.items()}

    fig = plt.figure(figsize=(12.5, 8.2), dpi=160, facecolor="white")
    grid = fig.add_gridspec(2, 4, height_ratios=[1.0, 0.85], hspace=0.42, wspace=0.55,
                            left=0.06, right=0.95, top=0.9, bottom=0.08)
    fig.suptitle(f"Models of the robot against held-back run {run.name}, simulated from its commands alone",
                 x=0.06, ha="left", fontsize=12.5, color=INK)

    # ---- turn rate over the first part of the run ----
    ax = fig.add_subplot(grid[0, :3])
    upto = int(min(len(t), 16.0 / DT))
    smooth = np.convolve(run.y[1:, 1], np.ones(5) / 5, mode="same")
    ax.plot(t[:upto], np.rad2deg(smooth[:upto]), color=MEASURED, linewidth=1.2, label="measured (gyro, 0.1 s average)")
    ax.plot(t[:upto], np.rad2deg(run.u[:-1, 1][:upto]), color=INK, linewidth=1.0, linestyle=(0, (4, 3)),
            label="command")
    for name, y in sims.items():
        if name != "kinematics only":
            ax.plot(t[:upto], np.rad2deg(y[:upto, 1]), color=COLOURS[name], linewidth=2.0, label=name)
    _style(ax, "Turn rate, first 16 s", "degrees per second", "seconds from the first command")
    ax.legend(frameon=False, fontsize=8.5, labelcolor=INK, loc="lower right", ncol=2)

    # ---- setting off ----
    ax = fig.add_subplot(grid[0, 3])
    upto = int(1.6 / DT)
    ax.plot(t[:upto], run.y[1:upto + 1, 0] * 1000, color=MEASURED, linewidth=1.2)
    ax.plot(t[:upto], run.u[:upto, 0] * 1000, color=INK, linewidth=1.0, linestyle=(0, (4, 3)))
    for name, y in sims.items():
        if name != "kinematics only":
            ax.plot(t[:upto], y[:upto, 0] * 1000, color=COLOURS[name], linewidth=2.0)
    _style(ax, "Forward speed, setting off", "mm per second", "seconds")

    # ---- scores ----
    families: dict[str, list] = {}
    for name in scores:
        if _family(name) in COLOURS:
            families.setdefault(_family(name), []).append(name)
    starts = len(test_runs)
    panels = (("Heading error, anywhere in a run", "head_rms_deg", "degrees (RMS)", "anywhere"),
              ("Position error, anywhere in a run", "pos_rms_mm", "millimetres (RMS)", "anywhere"),
              (f"Heading error, from rest ({starts} starts)", "head_rms_deg", "degrees (RMS)", "from_rest"),
              (f"Position error, from rest ({starts} starts)", "pos_rms_mm", "millimetres (RMS)", "from_rest"))
    for col, (title, key, unit, where) in enumerate(panels):
        ax = fig.add_subplot(grid[1, col])
        width = 0.26
        for i, (family, members) in enumerate(families.items()):
            for j, n in enumerate(evaluate.HORIZONS):
                values = [scores[m][where][f"{key}@{n}"] for m in members]
                x = j + (i - (len(families) - 1) / 2) * width
                ax.bar(x, np.mean(values), width=width - 0.03, color=COLOURS[family],
                       label=family if (j == 0 and col == 1) else None)
                if len(values) > 1:   # the spread over the seeds
                    ax.plot([x, x], [min(values), max(values)], color=INK, linewidth=1.0)
        ax.set_xticks(range(len(evaluate.HORIZONS)))
        ax.set_xticklabels([f"{n * DT:.0f} s ahead" for n in evaluate.HORIZONS])
        _style(ax, title, unit)
        ax.grid(axis="x", visible=False)
        if col == 1:
            ax.legend(frameon=False, fontsize=8.5, labelcolor=INK, loc="upper left")
    asked = np.concatenate([r.u for r in test_runs])
    fig.text(0.06, 0.012, "Bars: mean over the networks' seeds, the line on a bar shows the lowest and highest seed. "
             f"Held-back runs: {', '.join(r.name for r in test_runs)}; asked for up to "
             f"{asked[:, 0].max() * 1000:.1f} mm/s forward and {np.rad2deg(np.abs(asked[:, 1]).max()):.1f} deg/s of turn.",
             fontsize=8.5, color=MUTED)
    fig.savefig(path, facecolor="white")
    plt.close(fig)
    return path
