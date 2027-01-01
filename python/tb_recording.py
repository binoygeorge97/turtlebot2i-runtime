"""Read a drive recorded by drive_recorder (see docs/recording.md).

Needs numpy, and Pillow or OpenCV to decode the pictures. pandas is used if
it is installed (it reads the CSV files faster). All of these are already on
Kaggle and Colab.

    from tb_recording import Recording

    rec = Recording("recordings/20261224_215500")
    print(rec)                         # frames, duration, anything missing
    image = rec.colour(0)              # uint8, 480 x 640 x 3, RGB
    depth = rec.depth(0)               # uint16 millimetres, 0 = no reading (or None)
    v, w = rec.commands()[0]           # the forward speed (m/s) and turn rate
                                       # (rad/s) sent when frame 0 was taken

    # The command some time after each frame, from the 50 Hz base data:
    ahead = rec.commands_at(rec.frames["stamp_ns"] + 200_000_000)

Check a recording from the command line:

    python3 tb_recording.py recordings/20261224_215500
"""

import io
import json
import os
import sys

import numpy as np

__all__ = ["Recording", "find_recordings"]


def _read_csv(path):
    """A CSV file as a numpy structured array, one field per column.

    A recorder that was killed can leave half a row at the end: it is dropped.
    """
    with open(path, "rb") as f:
        data = f.read()
    data = data[: data.rfind(b"\n") + 1]
    if data.count(b"\n") < 2:  # only the header, or nothing
        names = data.decode().strip().split(",") if data.strip() else []
        return np.zeros(0, dtype=[(n, "f8") for n in names])
    try:
        import pandas as pd

        return pd.read_csv(io.BytesIO(data)).to_records(index=False)
    except ImportError:
        return np.genfromtxt(io.BytesIO(data), delimiter=",", names=True, dtype=None, encoding=None)


def _decode_jpeg(data):
    try:
        from PIL import Image

        return np.asarray(Image.open(io.BytesIO(data)).convert("RGB"))
    except ImportError:
        import cv2

        bgr = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            raise ValueError("not a JPEG")
        return bgr[:, :, ::-1].copy()


class Recording:
    """One recorded drive.

    frames  one row per camera frame (numpy structured array). Useful columns:
            stamp_ns, v_cmd_m_s, w_cmd_rad_s, v_meas_m_s, w_meas_rad_s,
            x_m, y_m, heading_rad, move_kind (0 none, 1 forward, 2 turn, 3 steered by hand,
            4 following a path),
            nearest_mm, left_mm, right_mm, depth_index (-1 = no depth image)
    base    one row per control tick, 50 per second: the same and more
    meta    meta.json as a dict
    """

    def __init__(self, path):
        self.path = str(path)
        with open(os.path.join(self.path, "meta.json")) as f:
            self.meta = json.load(f)
        if self.meta.get("format") != "tb-recording":
            raise ValueError(f"{path} is not a tb-recording")
        if self.meta.get("format_version", 0) > 1:
            raise ValueError(f"{path} is format version {self.meta['format_version']}; this reader knows 1")

        self.base = _read_csv(os.path.join(self.path, "base.csv"))
        frames = _read_csv(os.path.join(self.path, "frames.csv"))

        self._colour_path = os.path.join(self.path, self.meta["colour"]["file"])
        colour_size = os.path.getsize(self._colour_path)
        depth = self.meta["depth"]
        self._depth_shape = (depth["height"], depth["width"])
        self._depth = None
        depth_count = 0
        if depth.get("file"):
            depth_path = os.path.join(self.path, depth["file"])
            frame_bytes = depth["height"] * depth["width"] * 2
            depth_count = os.path.getsize(depth_path) // frame_bytes if os.path.exists(depth_path) else 0
            if depth_count > 0:
                self._depth = np.memmap(depth_path, dtype="<u2", mode="r",
                                        shape=(depth_count, depth["height"], depth["width"]))

        # A killed recorder can have written a row whose picture did not
        # reach the disk. Keep only the frames that are all there.
        if len(frames):
            whole = frames["jpeg_offset"] + frames["jpeg_bytes"] <= colour_size
            whole &= frames["depth_index"] < depth_count   # -1 means "no depth image"
            frames = frames[whole]
        self.frames = frames
        self._colour_file = None

    def __len__(self):
        return len(self.frames)

    def __repr__(self):
        m = self.meta
        return (f"Recording({self.path!r}: {len(self)} frames over {self.duration_s:.1f} s, "
                f"{len(self.base)} base samples, depth {m['depth']['mode']}, "
                f"{'complete' if m.get('complete') else 'NOT complete'})")

    @property
    def duration_s(self):
        if len(self.frames) < 2:
            return 0.0
        return float(self.frames["stamp_ns"][-1] - self.frames["stamp_ns"][0]) * 1e-9

    @property
    def time_s(self):
        """Seconds since the first frame, for each frame."""
        return (self.frames["stamp_ns"] - self.frames["stamp_ns"][0]) * 1e-9

    def jpeg(self, i):
        """Frame i as the JPEG bytes that were recorded."""
        row = self.frames[i]
        if self._colour_file is None:  # opened here, so each DataLoader worker gets its own
            self._colour_file = open(self._colour_path, "rb")
        self._colour_file.seek(int(row["jpeg_offset"]))
        return self._colour_file.read(int(row["jpeg_bytes"]))

    def colour(self, i):
        """Frame i as a uint8 array, height x width x 3, RGB."""
        return _decode_jpeg(self.jpeg(i))

    def depth(self, i):
        """The depth image that goes with frame i, uint16 millimetres, or None.

        0 means the camera had no reading there. The image is smaller than
        the colour picture when depth mode is "half" (see meta["depth"]).
        """
        index = int(self.frames["depth_index"][i])
        if index < 0 or self._depth is None:
            return None
        return self._depth[index]

    def commands(self):
        """float32 array, frames x 2: forward speed (m/s) and turn rate (rad/s,
        left is positive) being sent to the base when each frame was taken."""
        return np.stack([self.frames["v_cmd_m_s"], self.frames["w_cmd_rad_s"]], axis=1).astype(np.float32)

    def commands_at(self, stamps_ns):
        """The command at any times, read off the 50 Hz base data (straight
        lines between samples). Times outside the recording get its first or
        last value."""
        if len(self.base) == 0:
            raise ValueError("this recording has no base data")
        t = self.base["stamp_ns"].astype(np.float64)
        at = np.asarray(stamps_ns, dtype=np.float64)
        v = np.interp(at, t, self.base["v_cmd_m_s"])
        w = np.interp(at, t, self.base["w_cmd_rad_s"])
        return np.stack([v, w], axis=-1).astype(np.float32)

    def moving(self, min_speed=0.01, min_turn=0.02):
        """True for the frames taken while the robot was being told to move.
        Frames of a parked robot teach a network to stand still."""
        return (np.abs(self.frames["v_cmd_m_s"]) >= min_speed) | (np.abs(self.frames["w_cmd_rad_s"]) >= min_turn)

    def check(self, decode_every=1):
        """Looks for anything wrong with the recording. Returns a dict; the
        "problems" entry is a list of sentences, empty when all is well."""
        problems = []
        m = self.meta
        report = {"frames": len(self), "base_samples": len(self.base), "duration_s": self.duration_s}

        if not m.get("complete"):
            problems.append("the recorder did not finish cleanly: " + str(m.get("stop_reason")))
        if m.get("frames_late", 0):
            problems.append(f"the recorder says {m['frames_late']} camera frames came late "
                            f"(longest gap {m.get('longest_frame_gap_ms', 0):.0f} ms)")
        if m.get("base_samples_missed", 0):
            problems.append(f"the recorder says it missed {m['base_samples_missed']} base samples")

        if len(self.base) > 1:
            ticks = np.diff(self.base["tick"].astype(np.int64))
            gaps = int(np.sum(ticks[ticks > 1] - 1))
            report["base_tick_gaps"] = gaps
            report["drive_restarts"] = int(np.sum(ticks < 0))
            period_ms = np.diff(self.base["stamp_ns"]) * 1e-6
            report["base_period_ms"] = (float(np.median(period_ms)), float(period_ms.max()))
            if gaps:
                problems.append(f"{gaps} control ticks are missing from base.csv")
        elif len(self.base) == 0:
            problems.append("no base data: the drive program was not publishing")

        if len(self) > 1:
            gap_ms = np.diff(self.frames["stamp_ns"]) * 1e-6
            report["frame_gap_ms"] = (float(np.median(gap_ms)), float(gap_ms.max()))
            report["fps"] = (len(self) - 1) / self.duration_s if self.duration_s > 0 else 0.0
            late = int(np.sum(gap_ms > 1.5 * np.median(gap_ms)))
            report["frames_late"] = late
            if late:
                problems.append(f"{late} camera frames came more than 1.5x the usual gap after the one before")
            if np.any(gap_ms <= 0):
                problems.append("camera frame times do not always increase")
            if len(self.base):
                age_ms = (self.frames["stamp_ns"] - self.frames["base_stamp_ns"]) * 1e-6
                age_ms = age_ms[self.frames["base_stamp_ns"] > 0]
                if len(age_ms):
                    report["base_age_at_frame_ms"] = (float(np.median(age_ms)), float(np.abs(age_ms).max()))
                    if np.abs(age_ms).max() > 100:
                        problems.append("some frames are over 100 ms away from the base sample stored with them")
            with_depth = self.frames["depth_index"] >= 0
            report["frames_with_depth"] = int(with_depth.sum())
            if with_depth.any():
                apart = np.abs(self.frames["stamp_ns"] - self.frames["depth_stamp_ns"])[with_depth] * 1e-6
                report["depth_apart_ms"] = (float(np.median(apart)), float(apart.max()))
            report["frames_moving"] = int(self.moving().sum())
        elif len(self) == 0:
            problems.append("no camera frames: the watcher was not publishing")

        bad = 0
        shape = (m["colour"]["height"], m["colour"]["width"], 3)
        for i in range(0, len(self), max(1, decode_every)):
            try:
                if self.colour(i).shape != shape:
                    bad += 1
            except Exception:
                bad += 1
        report["pictures_checked"] = len(range(0, len(self), max(1, decode_every)))
        if bad:
            problems.append(f"{bad} pictures do not decode to {shape[1]}x{shape[0]}")

        report["megabytes"] = sum(
            os.path.getsize(os.path.join(self.path, f)) for f in os.listdir(self.path)) / 1e6
        report["problems"] = problems
        return report

    def torch_dataset(self, size=(160, 120), only_moving=True, ahead_s=0.0):
        """A torch Dataset of (picture, command) pairs for behaviour cloning.

        picture: float32 tensor 3 x height x width, values 0..1, resized to
                 `size` (width, height).
        command: float32 tensor [v m/s, w rad/s], taken `ahead_s` seconds
                 after the picture (0 = at the picture).
        """
        import torch
        from PIL import Image

        recording = self
        keep = np.flatnonzero(self.moving()) if only_moving else np.arange(len(self))
        stamps = self.frames["stamp_ns"][keep] + int(ahead_s * 1e9)
        targets = self.commands_at(stamps) if len(self.base) else self.commands()[keep]

        class _Frames(torch.utils.data.Dataset):
            def __len__(self):
                return len(keep)

            def __getitem__(self, n):
                picture = Image.open(io.BytesIO(recording.jpeg(int(keep[n])))).convert("RGB").resize(size)
                x = torch.from_numpy(np.asarray(picture).copy()).permute(2, 0, 1).float() / 255.0
                return x, torch.from_numpy(targets[n])

        return _Frames()


def find_recordings(folder):
    """Every recording under `folder`, oldest first."""
    found = []
    for name in sorted(os.listdir(folder)):
        if os.path.exists(os.path.join(folder, name, "meta.json")):
            found.append(Recording(os.path.join(folder, name)))
    return found


def _main(argv):
    if len(argv) < 2:
        print("usage: python3 tb_recording.py RECORDING_FOLDER [--save-frame N out.png]")
        return 2
    rec = Recording(argv[1])
    print(rec)
    if len(argv) == 5 and argv[2] == "--save-frame":
        from PIL import Image

        Image.fromarray(rec.colour(int(argv[3]))).save(argv[4])
        print("saved", argv[4])
        return 0
    report = rec.check()
    for key, value in report.items():
        if key == "problems":
            continue
        if isinstance(value, tuple):
            value = f"median {value[0]:.1f}, worst {value[1]:.1f}"
        elif isinstance(value, float):
            value = f"{value:.2f}"
        print(f"  {key:24s} {value}")
    if len(rec):
        c = rec.commands()
        print(f"  {'v_cmd range m/s':24s} {c[:, 0].min():.3f} .. {c[:, 0].max():.3f}")
        print(f"  {'w_cmd range rad/s':24s} {c[:, 1].min():.3f} .. {c[:, 1].max():.3f}")
    if report["problems"]:
        print("PROBLEMS:")
        for problem in report["problems"]:
            print("  -", problem)
        return 1
    print("OK: nothing missing")
    return 0


if __name__ == "__main__":
    sys.exit(_main(sys.argv))
