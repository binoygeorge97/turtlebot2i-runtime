#!/usr/bin/env python3
"""Drives for identifying the robot: varied speed and turn commands, played
to kobuki_drive as "vel" requests, so that its --log holds data a model of
the robot can be fitted to.

usage: ident_drive.py list
       ident_drive.py plan NAME [--seed N] [--csv FILE]   say what a drive would do; moves nothing
       ident_drive.py run  NAME [--seed N] [--port 47801]  play it to a running kobuki_drive

The drives so far (LQR and MPC paths) were all at one speed, 0.0375 m/s, with
smooth turn commands. These cover the rest of what the robot is allowed to do:

  speeds    straight, forward speed stepped between 0.025 and 0.05 m/s
  turns     turn rate stepped left and right at three forward speeds
  sweep     turn rate swung left and right, slowly at first, then faster
  random    each wheel's speed drawn at random again and again (--seed N
            gives a different drive for every N; keep some seeds for testing)
  spins     on the spot, left and right, at three turn rates
  starts    setting off from rest and stopping, five times, each different

This program cannot move the robot by itself. It sends the same "vel V W"
requests the keyboard driving page sends, 50 times a second, and kobuki_drive
decides: every stop it has applies (bumper, cliff, wheel drop, the obstacle
watcher for anything forward, the stop file, the motion budget), it keeps
each wheel within its --speed and ramps it, and it stops by itself 0.3 s
after the requests end, which is what happens if this program dies. At the
first refusal or stop this program sends "vel 0 0" and ends.

Every wheel speed asked for lies between the slowest the wheels can hold and
kobuki_drive's --speed (0.025 and 0.05 m/s; --low and --high if the drive
program was started with others). Each drive is planned to stay in a strip:
at most 1.8 m ahead, 0.20 m to either side, the nose within 20 degrees of
where it started ("spins" turns on the spot instead, up to 35 degrees either
way). "plan" prints how much of that a drive uses, by plain geometry.

Needs nothing but Python 3, so it runs on the robot's computer as it is.
"""
import argparse
import math
import random
import socket
import sys
import time

DT = 0.02            # one step of the plan: one packet of the base
WHEEL_BASE = 0.230   # metres, kobuki::kWheelBaseM
HALF = WHEEL_BASE / 2.0

# The strip a drive has to stay in, by plain geometry.
MAX_AHEAD_M = 1.8
MAX_SIDE_M = 0.20
MAX_SWING_DEG = 20.0
MAX_SPIN_SWING_DEG = 35.0

NAMES = ("speeds", "turns", "sweep", "random", "spins", "starts")


def hold(plan, seconds, v, w_deg_s):
    """Adds `seconds` of one command to the plan."""
    plan.extend([(v, w_deg_s)] * int(round(seconds / DT)))


def wheels(v, w_deg_s):
    w = math.radians(w_deg_s)
    return v - w * HALF, v + w * HALF


def from_wheels(left, right):
    return 0.5 * (left + right), math.degrees((right - left) / WHEEL_BASE)


def plan_speeds(low, high, seed):
    plan = []
    mid = 0.5 * (low + high)
    for v in (mid, high, low, low + 0.8 * (high - low), low + 0.2 * (high - low), high, mid, low, high):
        hold(plan, 3.0, v, 0.0)
    return plan


def plan_turns(low, high, seed):
    plan = []
    mid = 0.5 * (low + high)
    most = math.degrees((high - low) / WHEEL_BASE)   # 6.2 deg/s at the middle speed
    for rate, seconds in ((most / 3, 2.0), (-2 * most / 3, 2.0), (most, 2.0), (-most, 1.5)):
        hold(plan, seconds, mid, rate)
        hold(plan, seconds, mid, -rate)
        hold(plan, 1.5, mid, 0.0)
    # Away from the middle speed there is less turn rate to be had.
    for share, sign in ((0.2, 1.0), (0.8, -1.0)):
        v = low + share * (high - low)
        rate = sign * math.degrees(2.0 * min(v - low, high - v) / WHEEL_BASE)
        hold(plan, 2.0, v, rate)
        hold(plan, 2.0, v, -rate)
        hold(plan, 1.5, v, 0.0)
    return plan


def plan_sweep(low, high, seed):
    """Turn rate as a wave that speeds up from 0.1 to 1.5 swings a second."""
    plan = []
    mid = 0.5 * (low + high)
    amplitude = 0.8 * math.degrees((high - low) / WHEEL_BASE)
    seconds, f0, f1 = 36.0, 0.1, 1.5
    phase = 0.0
    hold(plan, 1.5, mid, 0.0)
    for k in range(int(round(seconds / DT))):
        f = f0 * (f1 / f0) ** (k * DT / seconds)
        phase += 2.0 * math.pi * f * DT
        # A cosine in turn rate is a sine in heading: it swings about straight ahead.
        plan.append((mid, amplitude * math.cos(phase)))
    hold(plan, 1.0, mid, 0.0)
    return plan


def plan_random(low, high, seed):
    """Each wheel's speed drawn from six levels, held for 0.3 to 2 s, with the
    draws that would leave the strip thrown away."""
    rng = random.Random(1000 + seed)
    levels = [low + i * (high - low) / 5.0 for i in range(6)]
    dwells = (0.3, 0.5, 0.8, 1.2, 2.0)
    plan = []
    x = y = heading = 0.0
    swing = math.radians(MAX_SWING_DEG - 5.0)
    side = MAX_SIDE_M - 0.05

    def after(left, right, seconds, x, y, heading):
        v, w_deg = from_wheels(left, right)
        w = math.radians(w_deg)
        for _ in range(int(round(seconds / DT))):
            x += v * math.cos(heading) * DT
            y += v * math.sin(heading) * DT
            heading += w * DT
        return x, y, heading

    def fine(y1, h1):
        # Inside the strip, and not heading out of it: where 3 s straight on would end.
        return abs(h1) <= swing and abs(y1) <= side and abs(y1 + 0.5 * (low + high) * math.sin(h1) * 3.0) <= side

    while len(plan) * DT < 40.0 and x < MAX_AHEAD_M - 0.25:
        for _ in range(40):
            left, right, seconds = rng.choice(levels), rng.choice(levels), rng.choice(dwells)
            x1, y1, h1 = after(left, right, seconds, x, y, heading)
            if fine(y1, h1):
                break
        else:
            # Nothing drawn fits: turn back towards the middle of the strip for a second.
            back = -1.0 if (heading + y) > 0 else 1.0
            left, right, seconds = (high, low, 1.0) if back < 0 else (low, high, 1.0)
            x1, y1, h1 = after(left, right, seconds, x, y, heading)
        v, w_deg = from_wheels(left, right)
        hold(plan, seconds, v, w_deg)
        x, y, heading = x1, y1, h1
    return plan


def plan_spins(low, high, seed):
    plan = []
    slowest = math.degrees(low / HALF)    # 12.5 deg/s: both wheels at the slowest they hold
    fastest = math.degrees(high / HALF)   # 24.9 deg/s
    for rate, seconds in ((slowest, 2.0), (0.5 * (slowest + fastest), 1.6), (fastest, 1.3)):
        hold(plan, seconds, 0.0, rate)
        hold(plan, 2 * seconds, 0.0, -rate)
        hold(plan, seconds, 0.0, rate)
    return plan


def plan_starts(low, high, seed):
    """Sets off from rest five times, each time with other speeds; a pause of
    2 s in between, in which kobuki_drive ends the session by itself."""
    plan = []
    mid = 0.5 * (low + high)
    most = math.degrees((high - low) / WHEEL_BASE)
    for v, rate in ((mid, 0.0), (high, 0.0), (low, 0.0), (mid, most), (mid, -most)):
        hold(plan, 3.0, v, rate)
        hold(plan, 2.0, 0.0, 0.0)
    return plan


PLANS = {"speeds": plan_speeds, "turns": plan_turns, "sweep": plan_sweep,
         "random": plan_random, "spins": plan_spins, "starts": plan_starts}


def geometry(plan):
    """Where the plan leads if the robot did exactly as told."""
    x = y = heading = 0.0
    most_side = most_swing = 0.0
    for v, w_deg in plan:
        x += v * math.cos(heading) * DT
        y += v * math.sin(heading) * DT
        heading += math.radians(w_deg) * DT
        most_side = max(most_side, abs(y))
        most_swing = max(most_swing, abs(math.degrees(heading)))
    return {"seconds": len(plan) * DT, "ahead_m": x, "side_m": y, "heading_deg": math.degrees(heading),
            "most_side_m": most_side, "most_swing_deg": most_swing,
            "moving_s": sum(DT for v, w in plan if v != 0.0 or w != 0.0)}


def check(name, plan, low, high):
    """Why this plan must not be driven, or None."""
    for v, w_deg in plan:
        left, right = wheels(v, w_deg)
        if v < 0.0:
            return "it asks for reverse"
        for wheel in (left, right):
            if wheel != 0.0 and not (low - 1e-9 <= abs(wheel) <= high + 1e-9):
                return "it asks a wheel for %.4f m/s, outside %.3f..%.3f" % (wheel, low, high)
        if v > 0.0 and (left <= 0.0 or right <= 0.0):
            return "it asks a wheel to stand or run backwards while driving forward"
    g = geometry(plan)
    swing_limit = MAX_SPIN_SWING_DEG if name == "spins" else MAX_SWING_DEG
    if g["ahead_m"] > MAX_AHEAD_M or g["most_side_m"] > MAX_SIDE_M or g["most_swing_deg"] > swing_limit:
        return "it leaves the strip (%.2f m ahead, %.2f m to the side, %.1f degrees)" % (
            g["ahead_m"], g["most_side_m"], g["most_swing_deg"])
    return None


def describe(name, seed, plan):
    g = geometry(plan)
    label = "%s (seed %d)" % (name, seed) if name == "random" else name
    return ("%s: %.1f s, of which %.1f s moving; by plain geometry it ends %.2f m ahead, %+.2f m to the left, "
            "heading %+.1f degrees; on the way at most %.2f m to the side and the nose %.1f degrees off"
            % (label, g["seconds"], g["moving_s"], g["ahead_m"], g["side_m"], g["heading_deg"],
               g["most_side_m"], g["most_swing_deg"]))


def run(plan, port):
    """Plays the plan. Returns 0 if it ran to its end, 1 if kobuki_drive refused or stopped."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.connect(("127.0.0.1", port))
    s.setblocking(False)
    seen = []
    t0 = time.monotonic()

    def answers():
        bad = None
        while True:
            try:
                text = s.recv(600).decode(errors="replace")
            except (BlockingIOError, ConnectionRefusedError):
                return bad
            if text not in seen and not text.startswith("ok vel"):
                seen.append(text)
                print("  %6.2f s  %s" % (time.monotonic() - t0, text), flush=True)
            if text.startswith("refused") or text.startswith("stopped"):
                bad = text

    def send(v, w_deg):
        try:
            s.send(("vel %.4f %.3f" % (v, w_deg)).encode())
            return True
        except ConnectionRefusedError:
            return False

    result = 0
    for k, (v, w_deg) in enumerate(plan):
        if not send(v, w_deg):
            print("  nobody is listening on port %d: is kobuki_drive running?" % port)
            return 1
        # Keep to the plan's clock, not to how long the sends take.
        pause = t0 + (k + 1) * DT - time.monotonic()
        if pause > 0:
            time.sleep(pause)
        if answers() is not None:
            result = 1
            break
    for _ in range(5):          # let go of the keys
        send(0.0, 0.0)
        time.sleep(0.05)
    time.sleep(0.9)
    answers()
    print("  %s after %.1f s of %.1f s" % ("ran to its end" if result == 0 else "ENDED EARLY",
                                           min(time.monotonic() - t0, len(plan) * DT), len(plan) * DT))
    return result


def main():
    a = argparse.ArgumentParser(description="Identification drives; see the top of this file.")
    a.add_argument("what", choices=("list", "plan", "run"))
    a.add_argument("name", nargs="?", choices=NAMES)
    a.add_argument("--seed", type=int, default=1, help="which random drive (only for 'random')")
    a.add_argument("--port", type=int, default=47801, help="kobuki_drive's --cmd-port")
    a.add_argument("--low", type=float, default=0.025, help="slowest wheel speed the robot holds, m/s")
    a.add_argument("--high", type=float, default=0.05, help="kobuki_drive's --speed, m/s")
    a.add_argument("--csv", help="plan: also write the commands, one row per 20 ms")
    o = a.parse_args()
    if not (0.0 < o.low < o.high <= 0.10):
        sys.exit("--low and --high must satisfy 0 < low < high <= 0.10")

    if o.what == "list":
        for name in NAMES:
            plan = PLANS[name](o.low, o.high, o.seed)
            print(describe(name, o.seed, plan))
        return 0
    if o.name is None:
        a.error("which drive? one of: " + ", ".join(NAMES))
    plan = PLANS[o.name](o.low, o.high, o.seed)
    print(describe(o.name, o.seed, plan))
    why_not = check(o.name, plan, o.low, o.high)
    if why_not:
        print("not driven: " + why_not)
        return 2
    if o.csv:
        with open(o.csv, "w") as f:
            f.write("t_s,v_m_s,w_deg_s\n")
            for k, (v, w_deg) in enumerate(plan):
                f.write("%.2f,%.5f,%.4f\n" % (k * DT, v, w_deg))
    if o.what == "plan":
        return 0
    return run(plan, o.port)


if __name__ == "__main__":
    sys.exit(main())
