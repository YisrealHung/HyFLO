#!/usr/bin/env python3
"""Convert a CARMEN log (Freiburg / Radish 2D datasets) into the HyFLO text log.

Supported records:
  FLASER n r_1..r_n x y theta odom_x odom_y odom_theta ipc_timestamp hostname logger_timestamp
  ODOM x y theta tv rv accel ipc_timestamp hostname logger_timestamp

FLASER carries no field-of-view; it is assumed to be centred on the robot's
heading (--fov-deg, default 180). With an odd number of beams the first and last
beam sit on the FOV edges, with an even number the last beam is one step short.
Without ODOM records the wheel twist is derived from consecutive FLASER odometry.

usage: carmen_to_hyflo.py intel.clf intel_hyflo.txt [--fov-deg 180] [--max-range 50]
"""
import argparse
import math


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log")
    ap.add_argument("out")
    ap.add_argument("--fov-deg", type=float, default=180.0)
    ap.add_argument("--max-range", type=float, default=50.0, help="returns >= this are no-return")
    ap.add_argument("--min-range", type=float, default=0.05)
    args = ap.parse_args()

    scans, odom_recs = [], []
    with open(args.log, "r", errors="replace") as f:
        for line in f:
            tok = line.split()
            if not tok:
                continue
            if tok[0] == "FLASER":
                n = int(tok[1])
                ranges = [float(v) for v in tok[2:2 + n]]
                rest = tok[2 + n:]
                ox, oy, oth = (float(v) for v in rest[3:6])
                scans.append((float(rest[6]), ranges, ox, oy, oth))
            elif tok[0] == "ODOM":
                odom_recs.append((float(tok[7]), float(tok[4]), float(tok[5])))

    events = []
    fov = math.radians(args.fov_deg)
    for t, ranges, _, _, _ in scans:
        n = len(ranges)
        inc = fov / (n - 1) if n % 2 == 1 else fov / n
        vals = " ".join("nan" if (r >= args.max_range or r < args.min_range) else "%.3f" % r for r in ranges)
        events.append((t, 1, "SCAN %.6f %.6f %.9f %.9f %d %s" % (t, t, -0.5 * fov, inc, n, vals)))

    if odom_recs:
        for t, tv, rv in odom_recs:
            events.append((t, 0, "WHEEL %.6f %.6f 0 %.6f" % (t, tv, rv)))
    else:
        for (t0, _, x0, y0, th0), (t1, _, x1, y1, th1) in zip(scans, scans[1:]):
            dt = t1 - t0
            if dt <= 0:
                continue
            c, s = math.cos(th0), math.sin(th0)
            dx, dy = x1 - x0, y1 - y0
            vx = (c * dx + s * dy) / dt
            vy = (-s * dx + c * dy) / dt
            events.append((t1 - 1e-6, 0, "WHEEL %.6f %.6f %.6f %.6f" % (t1 - 1e-6, vx, vy, wrap(th1 - th0) / dt)))

    events.sort(key=lambda e: (e[0], e[1]))
    with open(args.out, "w") as f:
        f.write("# converted from %s\n" % args.log)
        f.write("PARAM r_min %.3f\nPARAM r_max %.3f\n" % (args.min_range, args.max_range))
        for _, _, text in events:
            f.write(text + "\n")
    print("%d scans, %d wheel records -> %s" % (len(scans), sum(1 for e in events if e[1] == 0), args.out))


if __name__ == "__main__":
    main()
