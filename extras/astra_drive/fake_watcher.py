#!/usr/bin/env python3
"""Stand-in for astra_guard in simulations. usage: fake_watcher.py PORT [block_at_s] [silent_at_s]"""
import socket, struct, sys, time
port = int(sys.argv[1])
block_at = float(sys.argv[2]) if len(sys.argv) > 2 else -1
silent_at = float(sys.argv[3]) if len(sys.argv) > 3 else -1
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
t0 = time.monotonic(); seq = 0
while True:
    t = time.monotonic() - t0
    if silent_at >= 0 and t >= silent_at:
        time.sleep(0.1); continue
    blocked = block_at >= 0 and t >= block_at
    s.sendto(struct.pack("=IIBBH", 0x47444254, seq, 0 if blocked else 1, 1 if blocked else 0, 650 if blocked else 2400), ("127.0.0.1", port))
    seq += 1
    time.sleep(1 / 30)
