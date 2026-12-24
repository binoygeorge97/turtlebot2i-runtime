#!/usr/bin/env python3
"""Prototype of the obstacle check on one saved Astra depth frame (PGM, 16-bit big-endian mm)."""
import sys, math
def read_pgm(path):
    data = open(path, "rb").read()
    parts, pos = [], 0
    while len(parts) < 4:
        while data[pos:pos+1].isspace(): pos += 1
        end = pos
        while not data[end:end+1].isspace(): end += 1
        parts.append(data[pos:end]); pos = end
    return int(parts[1]), int(parts[2]), data[pos+1:]
W, H, px = read_pgm(sys.argv[1])
FX = FY = 570.3; CX, CY = W/2 - 0.5, H/2 - 0.5
def d(u, v): return (px[2*(v*W+u)] << 8) | px[2*(v*W+u)+1]
pts = []
for v in range(0, H, 2):
    for u in range(0, W, 2):
        z = d(u, v)
        if z: pts.append((u, v, (u-CX)*z/FX/1000.0, (CY-v)*z/FY/1000.0, z/1000.0))
print("valid points (subsampled):", len(pts))
# floor candidates: bottom 110 rows, within 2.5 m
cand = [(x, y, z) for (u, v, x, y, z) in pts if v >= H-110 and z < 2.5]
def fit(c):
    # y = a z + b x + c  (normal equations 3x3)
    S = [[0.0]*4 for _ in range(3)]
    for x, y, z in c:
        r = (z, x, 1.0)
        for i in range(3):
            for j in range(3): S[i][j] += r[i]*r[j]
            S[i][3] += r[i]*y
    for i in range(3):
        p = max(range(i, 3), key=lambda k: abs(S[k][i])); S[i], S[p] = S[p], S[i]
        for k in range(3):
            if k != i:
                f = S[k][i]/S[i][i]
                for j in range(4): S[k][j] -= f*S[i][j]
    return [S[i][3]/S[i][i] for i in range(3)]
a, b, c = fit(cand)
for _ in range(3):
    cand = [(x, y, z) for (x, y, z) in cand if abs(y-(a*z+b*x+c)) < 0.03]
    a, b, c = fit(cand)
n = math.sqrt(1 + a*a + b*b)
print("floor fit from %d points: pitch up %.1f deg, roll %.1f deg, camera height %.3f m" % (
    len(cand), math.degrees(math.atan(-a)), math.degrees(math.atan(b)), -c/n))
res = sorted(abs(y-(a*z+b*x+c))/n for x, y, z in cand)
print("floor residual: median %.1f mm, 95%% %.1f mm" % (1000*res[len(res)//2], 1000*res[int(len(res)*0.95)]))
# classify all points
HALF = 0.25
import collections
obst = collections.Counter(); floor = collections.Counter(); near = None
for (u, v, x, y, z) in pts:
    hgt = (y-(a*z+b*x+c))/n
    if abs(x) > HALF: continue
    bin_ = int(z/0.25)
    if hgt > 0.04 and hgt < 0.60:
        obst[bin_] += 1
        if near is None or z < near[0]: near = (z, x, hgt, u, v)
    elif abs(hgt) <= 0.04: floor[bin_] += 1
print("corridor +-%.2f m: per 0.25 m of distance, floor points / obstacle points" % HALF)
for k in range(0, 16):
    print("  %.2f-%.2f m: floor %5d  obstacle %5d" % (k*0.25, k*0.25+0.25, floor[k], obst[k]))
print("nearest obstacle point in corridor:", near)
# expected floor pixel count in the corridor between 0.8 and 1.3 m
exp = seen = 0
for v in range(0, H, 2):
    for u in range(0, W, 2):
        # ray: x = t*(u-CX)/FX, y = t*(CY-v)/FY, z = t ; hits floor where y = a z + b x + c
        rx, ry = (u-CX)/FX, (CY-v)/FY
        den = ry - a - b*rx
        if den >= -1e-6: continue
        t = c/den
        if 0.8 <= t <= 1.3 and abs(t*rx) <= HALF:
            exp += 1
            z = d(u, v)
            if z and abs(z/1000.0 - t) < 0.12: seen += 1
print("floor patch 0.8-1.3 m in corridor: %d of %d expected pixels seen (%.0f%%)" % (seen, exp, 100.0*seen/max(exp,1)))
lowest = [v for (u, v, x, y, z) in pts]
print("lowest valid row:", max(lowest), "of", H-1)
