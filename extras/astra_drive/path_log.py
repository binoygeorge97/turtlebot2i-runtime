#!/usr/bin/env python3
"""What a path-following run looked like, from kobuki_drive's --log file.

usage: path_log.py LOG.csv [--move N] [--rows]

Prints, for the last path in the log (or move N): how the sideways error
went (start, largest, when it came within 1 cm, end), the same for the
heading error, how hard the turn rate was used, and what the wheels did.
--rows prints one line per half second as well. Plain Python, no plotting,
so it runs on the robot's computer.
"""
import csv, sys

args = [a for a in sys.argv[1:] if not a.startswith("--")]
if not args:
    sys.exit(__doc__)
rows = [r for r in csv.DictReader(open(args[0])) if r.get("kind") == "p"]
if not rows or "cross_track_mm" not in rows[0]:
    sys.exit("no path-following rows in this log")
move = sys.argv[sys.argv.index("--move") + 1] if "--move" in sys.argv else rows[-1]["move"]
rows = [r for r in rows if r["move"] == move]
t0 = float(rows[0]["t_s"])
t = [float(r["t_s"]) - t0 for r in rows]
ey = [float(r["cross_track_mm"]) for r in rows]
eth = [-float(r["heading_error_deg"]) for r in rows]   # heading minus the path's direction
w = [float(r["w_target_deg_s"]) for r in rows]
left = [float(r["left_mm_s"]) for r in rows]
right = [float(r["right_mm_s"]) for r in rows]
along = [float(r["along_mm"]) for r in rows]

within = next((i for i in range(len(ey)) if all(abs(e) < 10 for e in ey[i:])), None)
crossed = [e for e in ey if (e > 0) != (ey[0] > 0)] if abs(ey[0]) > 1 else []
w_top = max(abs(x) for x in w)
near_top = sum(1 for x in w if abs(x) > 0.98 * w_top and w_top > 0.5) * 0.02
moving = [(l, r) for l, r in zip(left, right) if l > 5 or r > 5]

print("  path, move %s: %.1f s, %d rows, %.0f mm along" % (move, t[-1], len(rows), along[-1]))
print("  sideways error: start %+.0f mm, largest %.0f mm, end %+.1f mm" % (ey[0], max(abs(e) for e in ey), ey[-1]))
if within is not None and abs(ey[0]) >= 10:
    print("    within 1 cm for good after %.1f s, %.0f mm along the path" % (t[within], along[within]))
if crossed:
    print("    went past the line by at most %.1f mm" % max(abs(e) for e in crossed))
peak = max(range(len(eth)), key=lambda i: abs(eth[i]))
print("  heading error: largest %.1f deg (after %.1f s), end %+.2f deg" % (abs(eth[peak]), t[peak], eth[-1]))
print("  turn rate asked for: up to %.1f deg/s, and within 2%% of that for %.1f s" % (w_top, near_top))
if moving:
    print("  wheels while moving: left %.0f to %.0f mm/s, right %.0f to %.0f mm/s (measured)" % (
        min(l for l, _ in moving), max(l for l, _ in moving),
        min(r for _, r in moving), max(r for _, r in moving)))
if "--rows" in sys.argv:
    print("    t_s  along_mm  sideways_mm  heading_deg  turn_deg_s")
    for i in range(0, len(rows), 25):
        print("  %5.1f  %8.0f  %+11.1f  %+11.2f  %+10.2f" % (t[i], along[i], ey[i], eth[i], w[i]))
