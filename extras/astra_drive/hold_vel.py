#!/usr/bin/env python3
"""Stand-in for a person holding a key: repeats one "vel" request to kobuki_drive.

usage: hold_vel.py PORT V_M_S W_DEG_S SECONDS [--no-goodbye] [--rate HZ]

Sends "vel V W" 20 times a second for SECONDS, then "vel 0 0" (the key was
let go) unless --no-goodbye (the page closed, the network went away). Prints
each different answer once, with the time it first came.
"""
import argparse, socket, time

a = argparse.ArgumentParser()
a.add_argument("port", type=int)
a.add_argument("v", type=float)
a.add_argument("w", type=float)
a.add_argument("seconds", type=float)
a.add_argument("--no-goodbye", action="store_true")
a.add_argument("--rate", type=float, default=20.0)
o = a.parse_args()

s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.connect(("127.0.0.1", o.port))
s.setblocking(False)
seen = []
t0 = time.monotonic()


def answers():
    while True:
        try:
            text = s.recv(600).decode(errors="replace")
        except (BlockingIOError, ConnectionRefusedError):
            return
        if text not in seen:
            seen.append(text)
            print("  %5.2f s  %s" % (time.monotonic() - t0, text), flush=True)


while time.monotonic() - t0 < o.seconds:
    try:
        s.send(b"vel %.4f %.3f" % (o.v, o.w))
    except ConnectionRefusedError:
        pass
    time.sleep(1.0 / o.rate)
    answers()
if not o.no_goodbye:
    s.send(b"vel 0 0")
time.sleep(0.9)
answers()
