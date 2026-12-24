#!/usr/bin/env python3
"""Colour PPM + 16-bit depth PGM -> one side-by-side PNG. Standard library only."""
import struct
import sys
import zlib


def read_pnm(path):
    with open(path, "rb") as f:
        data = f.read()
    parts, pos = [], 0
    while len(parts) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        parts.append(data[pos:end])
        pos = end
    return int(parts[1]), int(parts[2]), int(parts[3]), data[pos + 1:]


def depth_colour(mm, near=500.0, far=6000.0):
    if mm == 0:
        return (0, 0, 0)  # no reading
    t = min(max((mm - near) / (far - near), 0.0), 1.0)
    # near = warm, far = cool
    r = int(255 * min(max(1.5 - abs(4 * t - 1.0), 0.0), 1.0))
    g = int(255 * min(max(1.5 - abs(4 * t - 2.0), 0.0), 1.0))
    b = int(255 * min(max(1.5 - abs(4 * t - 3.0), 0.0), 1.0))
    return (r, g, b)


def write_png(path, w, h, rows):
    def chunk(tag, body):
        return struct.pack(">I", len(body)) + tag + body + struct.pack(">I", zlib.crc32(tag + body))
    raw = b"".join(b"\x00" + bytes(r) for r in rows)
    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b""))


cw, ch, _, cpx = read_pnm(sys.argv[1])
dw, dh, _, dpx = read_pnm(sys.argv[2])
assert ch == dh
lut = {}
rows = []
for y in range(ch):
    row = bytearray(cpx[y * cw * 3:(y + 1) * cw * 3])
    for x in range(dw):
        mm = (dpx[2 * (y * dw + x)] << 8) | dpx[2 * (y * dw + x) + 1]
        c = lut.get(mm)
        if c is None:
            c = lut[mm] = depth_colour(mm)
        row += bytes(c)
    rows.append(row)
write_png(sys.argv[3], cw + dw, ch, rows)
print("wrote", sys.argv[3], cw + dw, "x", ch)
