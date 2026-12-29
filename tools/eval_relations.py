#!/usr/bin/env python3
"""Relation-based error of Kuemmerle et al. 2009 (Freiburg 2D SLAM benchmark).

relations file: "t1 t2 x y z roll pitch yaw" per line - the reference motion
from the pose at t1 to the pose at t2, expressed in the frame of the first pose
(as described in the paper; check against the downloaded files).
estimate file: hyflo_run output "t x y theta status".

Reports mean and standard deviation of the translational error [m], its square
[m^2], the rotational error [deg] and its square [deg^2], as in the paper's tables.

usage: eval_relations.py intel.relations intel_hyflo_traj.txt [--max-dt 0.05]
"""
import argparse
import bisect
import math


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-(c * a[0] + s * a[1]), -(-s * a[0] + c * a[1]), -a[2])


def stats(v):
    m = sum(v) / len(v)
    return m, math.sqrt(sum((x - m) ** 2 for x in v) / len(v))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("relations")
    ap.add_argument("estimate")
    ap.add_argument("--max-dt", type=float, default=0.05)
    args = ap.parse_args()

    est = []
    with open(args.estimate) as f:
        for line in f:
            tok = line.split()
            if len(tok) >= 4 and not tok[0].startswith("#"):
                est.append((float(tok[0]), (float(tok[1]), float(tok[2]), float(tok[3]))))
    est.sort()
    times = [e[0] for e in est]

    def pose_at(t):
        i = bisect.bisect_left(times, t)
        best = min((j for j in (i - 1, i) if 0 <= j < len(est)), key=lambda j: abs(times[j] - t), default=None)
        if best is None or abs(times[best] - t) > args.max_dt:
            return None
        return est[best][1]

    te, re, skipped = [], [], 0
    with open(args.relations) as f:
        for line in f:
            tok = line.split()
            if len(tok) < 8 or tok[0].startswith("#"):
                continue
            t1, t2, x, y = (float(v) for v in tok[:4])
            yaw = float(tok[7])
            a, b = pose_at(t1), pose_at(t2)
            if a is None or b is None:
                skipped += 1
                continue
            err = compose(inverse((x, y, yaw)), compose(inverse(a), b))
            te.append(math.hypot(err[0], err[1]))
            re.append(math.degrees(abs(err[2])))
    if not te:
        raise SystemExit("no relation could be associated (check timestamps / --max-dt)")
    print("relations used %d, skipped %d" % (len(te), skipped))
    for name, v in (("trans [m]", te), ("trans^2 [m^2]", [x * x for x in te]),
                    ("rot [deg]", re), ("rot^2 [deg^2]", [x * x for x in re])):
        m, s = stats(v)
        print("%-14s %.4f +- %.4f" % (name, m, s))


if __name__ == "__main__":
    main()
