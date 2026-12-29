#!/usr/bin/env python3
"""Convert a TUM trajectory (t x y z qx qy qz qw) into "t x y yaw" for eval_traj.py.

usage: tum_to_xyyaw.py in.tum out.txt
"""
import math
import sys

with open(sys.argv[1]) as f, open(sys.argv[2], "w") as out:
    out.write("# t x y yaw\n")
    for line in f:
        tok = line.split()
        if len(tok) < 8 or tok[0].startswith("#"):
            continue
        t, x, y, _, qx, qy, qz, qw = (float(v) for v in tok[:8])
        yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        out.write("%.6f %.6f %.6f %.6f\n" % (t, x, y, yaw))
