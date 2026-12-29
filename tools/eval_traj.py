#!/usr/bin/env python3
"""ATE / RPE of an estimated planar trajectory against a reference (spec 13.4).

Inputs are whitespace- or comma-separated "t x y theta [...]" files ('#' and
header lines are skipped). The reference is interpolated at the estimate's
timestamps; estimates further than --max-dt from any reference sample are dropped.
With --sim-csv the single file is a hyflo_sim_eval CSV holding both trajectories.

usage: eval_traj.py reference.txt estimate.txt [--segment 10] [--max-dt 0.02]
       eval_traj.py --sim-csv run.csv
"""
import argparse
import bisect
import math


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def load(path, cols=(0, 1, 2, 3)):
    rows = []
    with open(path) as f:
        for line in f:
            tok = line.replace(",", " ").split()
            if not tok or tok[0].startswith("#"):
                continue
            try:
                rows.append(tuple(float(tok[c]) for c in cols))
            except (ValueError, IndexError):
                continue
    rows.sort()
    return rows


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-(c * a[0] + s * a[1]), -(-s * a[0] + c * a[1]), -a[2])


def interpolate(ref, t, max_dt):
    times = [r[0] for r in ref]
    i = bisect.bisect_left(times, t)
    if i < len(ref) and abs(ref[i][0] - t) < 1e-9:
        return ref[i][1:]
    if i == 0 or i == len(ref):
        return None
    a, b = ref[i - 1], ref[i]
    if min(t - a[0], b[0] - t) > max_dt:
        return None
    u = (t - a[0]) / (b[0] - a[0])
    return (a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2]), wrap(a[3] + u * wrap(b[3] - a[3])))


def metrics(gt, est, segment):
    g0, e0 = inverse(gt[0]), inverse(est[0])
    G = [compose(g0, g) for g in gt]
    E = [compose(e0, e) for e in est]
    n = len(G)
    cgx, cgy = sum(g[0] for g in G) / n, sum(g[1] for g in G) / n
    cex, cey = sum(e[0] for e in E) / n, sum(e[1] for e in E) / n
    sdot = scross = 0.0
    for g, e in zip(G, E):
        px, py, qx, qy = e[0] - cex, e[1] - cey, g[0] - cgx, g[1] - cgy
        sdot += px * qx + py * qy
        scross += px * qy - py * qx
    th = math.atan2(scross, sdot)
    c, s = math.cos(th), math.sin(th)
    tx, ty = cgx - (c * cex - s * cey), cgy - (s * cex + c * cey)
    ate = math.sqrt(sum((c * e[0] - s * e[1] + tx - g[0]) ** 2 + (s * e[0] + c * e[1] + ty - g[1]) ** 2
                        for g, e in zip(G, E)) / n)
    dist = [0.0]
    for a, b in zip(G, G[1:]):
        dist.append(dist[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    seg = segment if dist[-1] >= 2 * segment else max(0.5 * dist[-1], 1e-6)
    st = sr = 0.0
    cnt, j = 0, 0
    for i in range(n):
        j = max(j, i)
        while j < n and dist[j] - dist[i] < seg:
            j += 1
        if j >= n:
            break
        err = compose(inverse(compose(inverse(G[i]), G[j])), compose(inverse(E[i]), E[j]))
        st += math.hypot(err[0], err[1]) / (dist[j] - dist[i])
        sr += abs(err[2]) / (dist[j] - dist[i])
        cnt += 1
    return {
        "poses": n,
        "length_m": dist[-1],
        "ate_m": ate,
        "rpe_pct": 100.0 * st / cnt if cnt else float("nan"),
        "heading_deg_per_100m": 100.0 * math.degrees(sr / cnt) if cnt else float("nan"),
        "end_error_m": math.hypot(E[-1][0] - G[-1][0], E[-1][1] - G[-1][1]),
        "segment_m": seg,
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="*")
    ap.add_argument("--sim-csv")
    ap.add_argument("--segment", type=float, default=10.0)
    ap.add_argument("--max-dt", type=float, default=0.02)
    args = ap.parse_args()

    if args.sim_csv:
        gt = [r[1:] for r in load(args.sim_csv, (0, 1, 2, 3))]
        est = [r[1:] for r in load(args.sim_csv, (0, 4, 5, 6))]
    else:
        if len(args.files) != 2:
            ap.error("give reference and estimate files, or --sim-csv")
        ref = load(args.files[0])
        gt, est = [], []
        for t, x, y, th in load(args.files[1]):
            g = interpolate(ref, t, args.max_dt)
            if g is not None:
                gt.append(g)
                est.append((x, y, th))
    if len(gt) < 2:
        raise SystemExit("fewer than two associated poses")
    for k, v in metrics(gt, est, args.segment).items():
        print("%-22s %s" % (k, ("%.4f" % v) if isinstance(v, float) else v))


if __name__ == "__main__":
    main()
