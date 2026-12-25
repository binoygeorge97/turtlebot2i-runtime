#!/usr/bin/env python3
"""Check a recording right after making it, with nothing but Python itself.

    python3 python/check_recording.py ~/recordings/20261224_215500
    python3 python/check_recording.py ~/recordings/20261224_215500 --save-frame 10 frame10.jpg

This is the check to run on the robot's computer, which has no numpy. It
does not decode the pictures; it checks that each one is a whole JPEG file
(starts and ends with the JPEG markers) and that the rows, ticks, times and
file sizes all agree. tb_recording.py does the fuller check, decoding every
picture, where numpy and Pillow are installed.

Ends with "OK: nothing missing" (exit status 0) or a list of problems (1).
"""

import csv
import json
import os
import sys


def read_rows(path):
    """The rows of a CSV file as dicts. A cut-off last row is dropped."""
    with open(path, newline="") as f:
        text = f.read()
    text = text[: text.rfind("\n") + 1]
    return list(csv.DictReader(text.splitlines()))


def median(values):
    ordered = sorted(values)
    return ordered[len(ordered) // 2] if ordered else 0.0


def check(folder):
    """Returns (lines to print, problems)."""
    lines, problems = [], []

    def show(name, value):
        lines.append(f"  {name:24s} {value}")

    with open(os.path.join(folder, "meta.json")) as f:
        meta = json.load(f)
    if meta.get("format") != "tb-recording":
        return lines, [f"{folder} is not a tb-recording"]
    base = read_rows(os.path.join(folder, "base.csv"))
    frames = read_rows(os.path.join(folder, "frames.csv"))
    show("frames", len(frames))
    show("base_samples", len(base))

    if not meta.get("complete"):
        problems.append("the recorder did not finish cleanly: " + str(meta.get("stop_reason")))
    if meta.get("frames_late", 0):
        problems.append(f"the recorder says {meta['frames_late']} camera frames came late "
                        f"(longest gap {meta.get('longest_frame_gap_ms', 0):.0f} ms)")
    if meta.get("base_samples_missed", 0):
        problems.append(f"the recorder says it missed {meta['base_samples_missed']} base samples")
    if meta.get("complete") and (meta.get("frames") != len(frames) or meta.get("base_samples") != len(base)):
        problems.append(f"meta.json counts {meta.get('frames')} frames and {meta.get('base_samples')} "
                        f"base samples, the files have {len(frames)} and {len(base)}")

    # ---- Control ticks: none missing, 20 ms apart ----
    if len(base) > 1:
        ticks = [int(r["tick"]) for r in base]
        stamps = [int(r["stamp_ns"]) for r in base]
        steps = [b - a for a, b in zip(ticks, ticks[1:])]
        gaps = sum(s - 1 for s in steps if s > 1)
        restarts = sum(1 for s in steps if s < 0)
        periods = [(b - a) * 1e-6 for a, b in zip(stamps, stamps[1:])]
        show("base_tick_gaps", gaps)
        show("drive_restarts", restarts)
        show("base_period_ms", f"median {median(periods):.1f}, worst {max(periods):.1f}")
        if gaps:
            problems.append(f"{gaps} control ticks are missing from base.csv")
    elif not base:
        problems.append("no base data: the drive program was not publishing")

    # ---- Camera frames: evenly spaced, each with a whole picture ----
    colour_path = os.path.join(folder, meta["colour"]["file"])
    colour_size = os.path.getsize(colour_path)
    if frames:
        stamps = [int(r["stamp_ns"]) for r in frames]
        duration = (stamps[-1] - stamps[0]) * 1e-9
        show("duration_s", f"{duration:.2f}")
        if len(frames) > 1:
            gaps_ms = [(b - a) * 1e-6 for a, b in zip(stamps, stamps[1:])]
            usual = median(gaps_ms)
            late = sum(1 for g in gaps_ms if g > 1.5 * usual)
            show("frame_gap_ms", f"median {usual:.1f}, worst {max(gaps_ms):.1f}")
            show("fps", f"{(len(frames) - 1) / duration:.2f}" if duration > 0 else "0")
            show("frames_late", late)
            if late:
                problems.append(f"{late} camera frames came more than 1.5x the usual gap after the one before")
            if min(gaps_ms) <= 0:
                problems.append("camera frame times do not always increase")

        bad_pictures, expected_offset, out_of_place = 0, 0, 0
        with open(colour_path, "rb") as colour:
            for r in frames:
                offset, size = int(r["jpeg_offset"]), int(r["jpeg_bytes"])
                if offset != expected_offset:
                    out_of_place += 1
                expected_offset = offset + size
                if offset + size > colour_size or size < 4:
                    bad_pictures += 1
                    continue
                colour.seek(offset)
                head = colour.read(2)
                colour.seek(offset + size - 2)
                if head != b"\xff\xd8" or colour.read(2) != b"\xff\xd9":
                    bad_pictures += 1
        show("pictures_checked", len(frames))
        if bad_pictures:
            problems.append(f"{bad_pictures} pictures are not whole JPEG files")
        if out_of_place:
            problems.append(f"{out_of_place} pictures do not start where the one before ended")
        if meta.get("complete") and expected_offset != colour_size:
            problems.append(f"colour.mjpeg is {colour_size} bytes, the rows account for {expected_offset}")

        with_base = [r for r in frames if int(r["base_stamp_ns"]) > 0]
        if with_base:
            ages = [(int(r["stamp_ns"]) - int(r["base_stamp_ns"])) * 1e-6 for r in with_base]
            show("base_age_at_frame_ms", f"median {median(ages):.1f}, worst {max(ages, key=abs):.1f}")
            if max(abs(a) for a in ages) > 100:
                problems.append("some frames are over 100 ms away from the base sample stored with them")
        elif base:
            problems.append("no frame has a base sample stored with it")

        with_depth = [r for r in frames if int(r["depth_index"]) >= 0]
        show("frames_with_depth", len(with_depth))
        depth = meta["depth"]
        if depth.get("file"):
            frame_bytes = depth["width"] * depth["height"] * 2
            depth_size = os.path.getsize(os.path.join(folder, depth["file"]))
            if with_depth:
                apart = [abs(int(r["stamp_ns"]) - int(r["depth_stamp_ns"])) * 1e-6 for r in with_depth]
                show("depth_apart_ms", f"median {median(apart):.1f}, worst {max(apart):.1f}")
            if meta.get("complete") and depth_size != len(with_depth) * frame_bytes:
                problems.append(f"depth.u16 is {depth_size} bytes, {len(with_depth)} images need "
                                f"{len(with_depth) * frame_bytes}")
            if meta.get("complete") and len(with_depth) < len(frames):
                problems.append(f"{len(frames) - len(with_depth)} frames have no depth image")

        v = [float(r["v_cmd_m_s"]) for r in frames]
        w = [float(r["w_cmd_rad_s"]) for r in frames]
        moving = sum(1 for a, b in zip(v, w) if abs(a) >= 0.01 or abs(b) >= 0.02)
        show("frames_moving", moving)
        show("v_cmd range m/s", f"{min(v):.3f} .. {max(v):.3f}")
        show("w_cmd range rad/s", f"{min(w):.3f} .. {max(w):.3f}")
    else:
        problems.append("no camera frames: the watcher was not publishing")

    megabytes = sum(os.path.getsize(os.path.join(folder, f)) for f in os.listdir(folder)) / 1e6
    show("megabytes", f"{megabytes:.2f}")
    return lines, problems


def save_frame(folder, index, out_path):
    with open(os.path.join(folder, "meta.json")) as f:
        meta = json.load(f)
    row = read_rows(os.path.join(folder, "frames.csv"))[index]
    with open(os.path.join(folder, meta["colour"]["file"]), "rb") as colour:
        colour.seek(int(row["jpeg_offset"]))
        data = colour.read(int(row["jpeg_bytes"]))
    with open(out_path, "wb") as out:
        out.write(data)
    print(f"saved frame {index} to {out_path}  (v_cmd {row['v_cmd_m_s']} m/s, w_cmd {row['w_cmd_rad_s']} rad/s)")


def main(argv):
    if len(argv) == 5 and argv[2] == "--save-frame":
        save_frame(argv[1], int(argv[3]), argv[4])
        return 0
    if len(argv) != 2:
        print("usage: python3 check_recording.py RECORDING_FOLDER [--save-frame N out.jpg]")
        return 2
    print(argv[1])
    lines, problems = check(argv[1])
    print("\n".join(lines))
    if problems:
        print("PROBLEMS:")
        for problem in problems:
            print("  -", problem)
        return 1
    print("OK: nothing missing")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
