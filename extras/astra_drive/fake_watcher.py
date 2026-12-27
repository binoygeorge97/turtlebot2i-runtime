#!/usr/bin/env python3
"""Stand-in for astra_guard in simulations: sends the same UDP message 30 times a second.

usage: fake_watcher.py PORT [--block-at S] [--clear-at S] [--silent-at S]
                            [--left MM] [--right MM] [--side-at S] [--old]

--block-at S    say "not clear" (something 650 mm ahead) from S seconds on
--clear-at S    say "clear" again from S seconds on (after --block-at)
--silent-at S   stop sending from S seconds on
--left/--right  room reported on that side (0 = nothing seen); with --side-at
                the value applies only from S seconds on
--old           send the 12-byte message from before the side readings
"""
import argparse, socket, struct, time

a = argparse.ArgumentParser()
a.add_argument("port", type=int)
a.add_argument("--block-at", type=float, default=-1)
a.add_argument("--clear-at", type=float, default=-1)
a.add_argument("--silent-at", type=float, default=-1)
a.add_argument("--left", type=int, default=0)
a.add_argument("--right", type=int, default=0)
a.add_argument("--side-at", type=float, default=0)
a.add_argument("--old", action="store_true")
o = a.parse_args()

s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
t0 = time.monotonic()
seq = 0
while True:
    t = time.monotonic() - t0
    if o.silent_at >= 0 and t >= o.silent_at:
        time.sleep(0.1)
        continue
    blocked = o.block_at >= 0 and t >= o.block_at and not (o.clear_at >= 0 and t >= o.clear_at)
    sides = t >= o.side_at
    head = struct.pack("=IIBBH", 0x47444254, seq, 0 if blocked else 1, 1 if blocked else 0,
                       650 if blocked else 2400)
    tail = b"" if o.old else struct.pack("=HH", o.left if sides else 0, o.right if sides else 0)
    s.sendto(head + tail, ("127.0.0.1", o.port))
    seq += 1
    time.sleep(1 / 30)
