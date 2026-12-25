# Reads the watcher's depth snapshot and prints, per 0.25 m of distance ahead,
# how far left and right of the centreline the nearest thing taller than 4 cm is.
import math, sys
p = sys.argv[1]; pitch = math.radians(float(sys.argv[2])); h = float(sys.argv[3])
d = open(p, "rb").read(); px = d[len(d) - 640*480*2:]
fx = 570.3; cx, cy = 319.5, 239.5
bins = {}
for v in range(0, 480, 3):
    for u in range(0, 640, 3):
        z = (px[2*(v*640+u)] << 8) | px[2*(v*640+u)+1]
        if z == 0: continue
        z /= 1000.0
        x = (u - cx) * z / fx          # right of camera
        y = (v - cy) * z / fx          # below camera
        fwd = z*math.cos(pitch) - y*math.sin(pitch)
        down = z*math.sin(pitch) + y*math.cos(pitch)
        height = h - down
        if 0.04 < height < 0.60 and 0.3 < fwd < 2.75:
            b = int(fwd / 0.25)
            l, r = bins.get(b, (-9.0, 9.0))
            if x < 0: l = max(l, x)
            else: r = min(r, x)
            bins[b] = (l, r)
for b in sorted(bins):
    l, r = bins[b]
    print("%.2f-%.2f m ahead: nearest on the left %s, on the right %s" % (b*0.25, b*0.25+0.25,
          "none" if l < -8 else "%.2f m" % -l, "none" if r > 8 else "%.2f m" % r))
