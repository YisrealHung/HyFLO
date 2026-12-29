#!/usr/bin/env python3
"""Self-contained HTML trajectory report: plan-view route comparison, position
error over time and a metrics table (Python standard library only).

Synthetic runs (output of `hyflo_sim_eval --csv DIR`):
  plot_report.py --sim DIR -o report.html

Datasets or robot logs ("t x y theta [status]" files, '#' comments allowed):
  plot_report.py --traj "HyFLO=hyflo_traj.txt" --traj "wheel=wheel.txt" \
                 [--ref reference.txt] [--map walls.csv] [--title "Intel lab"] -o report.html

Estimates are anchored at the reference's start pose (no best-fit alignment),
so the plan view shows the drift as it accumulates. Without --ref every
trajectory is drawn in its own odometry frame. --map takes "x0,y0,x1,y1" lines
(optionally prefixed by a kind column: wall / person).
"""
import argparse
import bisect
import csv
import datetime
import html
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import eval_traj  # noqa: E402  (same directory)

# Headline series, in fixed categorical order (validated palette, slots 1-3).
SLOTS = ["s1", "s2", "s3"]
SIM_HEADLINE = ["hyflo_full", "flow_only", "wheel"]
SIM_LABELS = {
    "wheel": "輪速計航位推算",
    "flow_only": "純 range flow（逐幀）",
    "hyflo_lidar": "HyFLO 僅光達",
    "hyflo_wheel": "HyFLO + 輪速計",
    "hyflo_full": "HyFLO + 輪速計 + IMU",
    "hyflo_p4": "HyFLO + 輪速計 + IMU + P4",
}
SIM_SHORT = {"hyflo_full": "HyFLO", "flow_only": "flow only", "wheel": "輪速計"}
SCENARIO_LABELS = {
    "office": "辦公室環線",
    "corridor": "無特徵長走廊",
    "corridor_doors": "有門洞的走廊",
    "open_hall": "空曠大廳",
    "office_people": "辦公室＋行人走動",
    "fast_rotation": "快速原地旋轉",
    "low_rate_5hz": "5 Hz 低頻掃描",
    "office_hokuyo": "辦公室（Hokuyo 40 Hz）",
}
MAX_SAMPLES = 600
ERR_FLOOR = 1e-3


# ---------------------------------------------------------------- data ----

def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-(c * a[0] + s * a[1]), -(-s * a[0] + c * a[1]), -a[2])


def anchor(est, start):
    """Re-express est so that its first pose coincides with `start`."""
    T = compose(start, inverse(est[0]))
    return [compose(T, e) for e in est]


def read_sim_run(path):
    t, gt, est, status = [], [], [], []
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            t.append(float(row["t"]))
            gt.append((float(row["gt_x"]), float(row["gt_y"]), float(row["gt_theta"])))
            est.append((float(row["x"]), float(row["y"]), float(row["theta"])))
            status.append(row["status"])
    return t, gt, est, status


def read_traj(path):
    rows = []
    with open(path) as f:
        for line in f:
            tok = line.replace(",", " ").split()
            if not tok or tok[0].startswith("#"):
                continue
            try:
                rows.append((float(tok[0]), (float(tok[1]), float(tok[2]), float(tok[3])),
                             tok[4] if len(tok) > 4 else "-"))
            except ValueError:
                continue
    rows.sort(key=lambda r: r[0])
    return rows


def read_map(path):
    segs = []
    with open(path) as f:
        for line in f:
            tok = [v.strip() for v in line.split(",")]
            if not tok or tok[0].startswith("#"):
                continue
            kind = "wall"
            if tok[0] and not tok[0].lstrip("-").replace(".", "", 1).isdigit():
                kind, tok = tok[0], tok[1:]
            try:
                segs.append((kind,) + tuple(float(v) for v in tok[:4]))
            except (ValueError, TypeError):
                continue
    return segs


def decimate(n):
    step = max(1, math.ceil(n / MAX_SAMPLES))
    idx = list(range(0, n, step))
    if idx[-1] != n - 1:
        idx.append(n - 1)
    return idx


# ------------------------------------------------------------ geometry ----

def nice_step(span, target=8):
    for s in (0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50, 100, 200, 500):
        if span / s <= target:
            return s
    return 1000


def fmt_m(v):
    if not math.isfinite(v):
        return "–"
    if v < 0.1:
        return "%.3f" % v
    if v < 10:
        return "%.2f" % v
    return "%.1f" % v


def fmt_err_tick(v):
    return {1e-3: "1 mm", 1e-2: "1 cm", 1e-1: "10 cm", 1.0: "1 m", 10.0: "10 m", 100.0: "100 m"}.get(v, "%g m" % v)


# ----------------------------------------------------------- rendering ----

def clip_segment(x0, y0, x1, y1, box):
    """Liang-Barsky clip of a segment to box (xmin, xmax, ymin, ymax); None when outside."""
    dx, dy = x1 - x0, y1 - y0
    t0, t1 = 0.0, 1.0
    for p, q in ((-dx, x0 - box[0]), (dx, box[1] - x0), (-dy, y0 - box[2]), (dy, box[3] - y0)):
        if p == 0:
            if q < 0:
                return None
            continue
        r = q / p
        if p < 0:
            t0 = max(t0, r)
        else:
            t1 = min(t1, r)
        if t0 > t1:
            return None
    return (x0 + t0 * dx, y0 + t0 * dy, x0 + t1 * dx, y0 + t1 * dy)


def plan_svg(sid, segs, gt_xy, series, has_ref, map_margin=10.0):
    pts = [p for p in gt_xy] + [p for s in series for p in s["xy"]]
    # Keep only the part of the map within map_margin of the trajectories' extent,
    # so a 200 m corridor wall does not dictate the scale.
    box = (min(p[0] for p in pts) - map_margin, max(p[0] for p in pts) + map_margin,
           min(p[1] for p in pts) - map_margin, max(p[1] for p in pts) + map_margin)
    clipped = []
    for kind, x0, y0, x1, y1 in segs:
        c = clip_segment(x0, y0, x1, y1, box)
        if c:
            clipped.append((kind,) + c)
            pts += [c[:2], c[2:]]
    segs = clipped
    xmin, xmax = min(p[0] for p in pts), max(p[0] for p in pts)
    ymin, ymax = min(p[1] for p in pts), max(p[1] for p in pts)
    pad = 0.04 * max(xmax - xmin, ymax - ymin, 1.0)
    xmin, xmax, ymin, ymax = xmin - pad, xmax + pad, ymin - pad, ymax + pad
    ml, mr, mt, mb = 48, 16, 12, 34
    W = 640
    scale = min((W - ml - mr) / (xmax - xmin), 470.0 / (ymax - ymin))
    min_ph = 200.0  # equal aspect: a long thin route gets empty margin above and below
    if (ymax - ymin) * scale < min_ph:
        extra = (min_ph / scale - (ymax - ymin)) / 2
        ymin, ymax = ymin - extra, ymax + extra
    pw, ph = (xmax - xmin) * scale, (ymax - ymin) * scale
    W = int(ml + pw + mr)
    H = int(mt + ph + mb)

    def X(x):
        return ml + (x - xmin) * scale

    def Y(y):
        return mt + (ymax - y) * scale

    out = ['<svg class="plan" viewBox="0 0 %d %d" role="img" aria-label="平面路線圖：%s">' % (W, H, html.escape(sid))]
    step = nice_step(max(xmax - xmin, ymax - ymin))
    g = []
    x = math.ceil(xmin / step) * step
    while x <= xmax:
        g.append('<line class="grid" x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f"/>' % (X(x), mt, X(x), mt + ph))
        g.append('<text class="tick" x="%.1f" y="%.1f" text-anchor="middle">%g</text>' % (X(x), mt + ph + 16, round(x, 6)))
        x += step
    y = math.ceil(ymin / step) * step
    while y <= ymax:
        g.append('<line class="grid" x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f"/>' % (ml, Y(y), ml + pw, Y(y)))
        g.append('<text class="tick" x="%.1f" y="%.1f" text-anchor="end">%g</text>' % (ml - 6, Y(y) + 4, round(y, 6)))
        y += step
    out += g
    out.append('<text class="axis-title" x="%.1f" y="%d" text-anchor="middle">x (m)</text>' % (ml + pw / 2, H - 2))
    out.append('<text class="axis-title" x="12" y="%.1f" text-anchor="middle" transform="rotate(-90 12 %.1f)">y (m)</text>'
               % (mt + ph / 2, mt + ph / 2))
    for kind, x0, y0, x1, y1 in segs:
        cls = "person" if kind == "person" else "wall"
        out.append('<line class="%s" x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f"/>' % (cls, X(x0), Y(y0), X(x1), Y(y1)))

    def path(xy):
        return "M" + " L".join("%.1f %.1f" % (X(p[0]), Y(p[1])) for p in xy)

    for s in reversed(series):  # slot 1 drawn last among the estimates
        out.append('<path class="line %s" d="%s"/>' % (s["slot"], path(s["xy"])))
    if has_ref:
        out.append('<path class="ref" d="%s"/>' % path(gt_xy))
        sx, sy = X(gt_xy[0][0]), Y(gt_xy[0][1])
        out.append('<circle class="start" cx="%.1f" cy="%.1f" r="5"/>' % (sx, sy))
    # End markers with selective direct labels (skip a label that would collide).
    placed = []
    for s in series:
        ex, ey = X(s["xy"][-1][0]), Y(s["xy"][-1][1])
        out.append('<circle class="dot %s" cx="%.1f" cy="%.1f" r="4.5"/>' % (s["slot"], ex, ey))
        lx, ly = ex + 8, ey - 8
        if lx > W - 90:
            lx = ex - 8
        anchor_ = "start" if lx > ex else "end"
        if all(abs(ly - py) > 16 or abs(lx - px) > 110 for px, py in placed):
            out.append('<text class="endlabel" x="%.1f" y="%.1f" text-anchor="%s">%s</text>'
                       % (lx, ly, anchor_, html.escape(s["short"])))
            placed.append((lx, ly))
    # Hover layer.
    out.append('<g class="hover" visibility="hidden">')
    if has_ref:
        out.append('<circle class="hdot ref-dot" r="5"/>')
    for s in series:
        out.append('<circle class="hdot %s" r="5"/>' % s["slot"])
    out.append("</g>")
    out.append('<rect class="hit" x="%d" y="%d" width="%.1f" height="%.1f"/>' % (ml, mt, pw, ph))
    out.append("</svg>")
    geo = {"ml": ml, "mt": mt, "xmin": xmin, "ymax": ymax, "scale": scale}
    return "\n".join(out), geo


def error_svg(sid, t, series):
    ml, mr, mt, mb = 56, 16, 12, 34
    W, H = 460, 300
    pw, ph = W - ml - mr, H - mt - mb
    emax = max(max(s["err"]) for s in series)
    top = 10 ** math.ceil(math.log10(max(emax, 0.1)))
    lo, hi = math.log10(ERR_FLOOR), math.log10(top)
    t0, t1 = t[0], t[-1] if t[-1] > t[0] else t[0] + 1

    def X(v):
        return ml + (v - t0) / (t1 - t0) * pw

    def Y(e):
        return mt + (hi - math.log10(max(e, ERR_FLOOR))) / (hi - lo) * ph

    out = ['<svg class="errc" viewBox="0 0 %d %d" role="img" aria-label="位置誤差隨時間：%s">' % (W, H, html.escape(sid))]
    d = 10 ** math.floor(lo)
    while d <= top * 1.0001:
        out.append('<line class="grid" x1="%d" y1="%.1f" x2="%d" y2="%.1f"/>' % (ml, Y(d), ml + pw, Y(d)))
        out.append('<text class="tick" x="%d" y="%.1f" text-anchor="end">%s</text>' % (ml - 6, Y(d) + 4, fmt_err_tick(round(d, 6))))
        d *= 10
    step = nice_step(t1 - t0, 6)
    k = 0
    while k * step <= (t1 - t0) + 1e-9:  # ticks in time since the first sample
        out.append('<text class="tick" x="%.1f" y="%d" text-anchor="middle">%g</text>'
                   % (X(t0 + k * step), mt + ph + 16, round(k * step, 6)))
        k += 1
    out.append('<line class="axis" x1="%d" y1="%d" x2="%d" y2="%d"/>' % (ml, mt + ph, ml + pw, mt + ph))
    out.append('<text class="axis-title" x="%.1f" y="%d" text-anchor="middle">時間 (s)</text>' % (ml + pw / 2, H - 2))
    for s in reversed(series):
        d_ = "M" + " L".join("%.1f %.1f" % (X(tt), Y(e)) for tt, e in zip(t, s["err"]))
        out.append('<path class="line %s" d="%s"/>' % (s["slot"], d_))
    for s in series:
        ex, ey = X(t[-1]), Y(s["err"][-1])
        out.append('<circle class="dot %s" cx="%.1f" cy="%.1f" r="4.5"/>' % (s["slot"], ex, ey))
    out.append('<g class="hover" visibility="hidden"><line class="xhair" x1="0" x2="0" y1="%d" y2="%d"/>' % (mt, mt + ph))
    for s in series:
        out.append('<circle class="hdot %s" r="5"/>' % s["slot"])
    out.append("</g>")
    out.append('<rect class="hit" x="%d" y="%d" width="%d" height="%d"/>' % (ml, mt, pw, ph))
    out.append("</svg>")
    geo = {"ml": ml, "pw": pw, "t0": t0, "t1": t1, "mt": mt, "ph": ph, "lo": lo, "hi": hi, "floor": ERR_FLOOR}
    return "\n".join(out), geo


CSS = """
.viz-root{color-scheme:light;--surface:#fcfcfb;--page:#f9f9f7;--ink:#0b0b0b;--ink2:#52514e;--muted:#898781;
--grid:#e1e0d9;--axis:#c3c2b7;--border:rgba(11,11,11,.10);--s1:#2a78d6;--s2:#eb6834;--s3:#1baf7a;--good:#006300;--bad:#d03b3b}
@media (prefers-color-scheme:dark){:root:where(:not([data-theme="light"])) .viz-root{color-scheme:dark;--surface:#1a1a19;
--page:#0d0d0d;--ink:#f0efec;--ink2:#c3c2b7;--muted:#898781;--grid:#2c2c2a;--axis:#383835;--border:rgba(255,255,255,.10);
--s1:#3987e5;--s2:#d95926;--s3:#199e70;--good:#0ca30c;--bad:#e66767}}
:root[data-theme="dark"] .viz-root{color-scheme:dark;--surface:#1a1a19;--page:#0d0d0d;--ink:#f0efec;--ink2:#c3c2b7;
--muted:#898781;--grid:#2c2c2a;--axis:#383835;--border:rgba(255,255,255,.10);--s1:#3987e5;--s2:#d95926;--s3:#199e70;
--good:#0ca30c;--bad:#e66767}
body{margin:0;background:var(--page);}
.viz-root{font-family:system-ui,-apple-system,"Segoe UI","Microsoft JhengHei",sans-serif;color:var(--ink);background:var(--page);
padding:24px 16px 48px;line-height:1.5}
.wrap{max-width:1140px;margin:0 auto}
h1{font-size:24px;margin:0 0 4px} h2{font-size:18px;margin:0 0 2px} .sub{color:var(--ink2);font-size:14px;margin:0}
.note{color:var(--ink2);font-size:13px;margin:8px 0 0}
section.card{background:var(--surface);border:1px solid var(--border);border-radius:12px;padding:20px;margin-top:20px}
.lead{margin:6px 0 12px;font-size:15px}
.legend{display:flex;flex-wrap:wrap;gap:16px;font-size:13px;color:var(--ink2);margin-bottom:8px}
.legend span{display:inline-flex;align-items:center;gap:6px}
.key{width:18px;height:0;border-top:3px solid;border-radius:2px;display:inline-block}
.key.ref{border-top:2px solid var(--ink)} .key.wall{border-top:2px solid var(--muted)}
.key.person{border-top:2px dotted var(--muted)}
.charts{position:relative;display:grid;grid-template-columns:minmax(0,1.45fr) minmax(0,1fr);gap:16px;align-items:start}
@media (max-width:820px){.charts{grid-template-columns:1fr}}
.chart{position:relative} .chart h3{font-size:13px;font-weight:600;color:var(--ink2);margin:0 0 4px}
svg{width:100%;height:auto;display:block;overflow:visible}
.grid{stroke:var(--grid);stroke-width:1} .axis{stroke:var(--axis);stroke-width:1}
.tick{fill:var(--muted);font-size:11px;font-variant-numeric:tabular-nums} .axis-title{fill:var(--ink2);font-size:12px}
.wall{stroke:var(--muted);stroke-width:2;stroke-linecap:round} .person{stroke:var(--muted);stroke-width:1.5;stroke-dasharray:2 4;stroke-linecap:round}
.line{fill:none;stroke-width:2.5;stroke-linejoin:round;stroke-linecap:round}
.ref{fill:none;stroke:var(--ink);stroke-width:1.25;stroke-linejoin:round}
.s1{stroke:var(--s1)} .s2{stroke:var(--s2)} .s3{stroke:var(--s3)}
.dot,.hdot{stroke:var(--surface);stroke-width:2} .dot.s1,.hdot.s1{fill:var(--s1)} .dot.s2,.hdot.s2{fill:var(--s2)}
.dot.s3,.hdot.s3{fill:var(--s3)} .ref-dot{fill:var(--ink)}
.start{fill:var(--surface);stroke:var(--ink);stroke-width:2}
.endlabel{fill:var(--ink);font-size:12px;font-weight:600;paint-order:stroke;stroke:var(--surface);stroke-width:4px}
.xhair{stroke:var(--axis);stroke-width:1}
.hit{fill:transparent;cursor:crosshair}
.tip{position:absolute;pointer-events:none;background:var(--surface);border:1px solid var(--border);border-radius:8px;
padding:8px 10px;font-size:12px;box-shadow:0 2px 8px rgba(0,0,0,.12);display:none;min-width:150px;z-index:2}
.tip b{font-weight:600} .tip .row{display:flex;justify-content:space-between;gap:12px;font-variant-numeric:tabular-nums}
.tip .row i{display:inline-block;width:8px;height:8px;border-radius:50%;margin-right:6px}
table{border-collapse:collapse;width:100%;font-size:13px;margin-top:14px}
th,td{padding:6px 8px;border-bottom:1px solid var(--grid);text-align:right;font-variant-numeric:tabular-nums;white-space:nowrap}
th:first-child,td:first-child{text-align:left} th{color:var(--ink2);font-weight:600}
tr.hl td{font-weight:600} .sw{display:inline-block;width:10px;height:10px;border-radius:50%;margin-right:6px;vertical-align:-1px}
.tablewrap{overflow-x:auto}
"""

JS = """
(function(){
const R = window.HYFLO_REPORT;
function svgPoint(svg, ev){const p=svg.createSVGPoint();p.x=ev.clientX;p.y=ev.clientY;return p.matrixTransform(svg.getScreenCTM().inverse());}
function fmt(e){return e<0.1?(e*1000).toFixed(1)+' mm':e<10?e.toFixed(3)+' m':e.toFixed(1)+' m';}
document.querySelectorAll('section.card[data-id]').forEach(sec=>{
  const d=R[sec.dataset.id]; if(!d) return;
  const plan=sec.querySelector('svg.plan'), errc=sec.querySelector('svg.errc'), tip=sec.querySelector('.tip');
  const ph=plan.querySelector('g.hover'), pdots=ph.querySelectorAll('circle');
  const eh=errc?errc.querySelector('g.hover'):null;
  function px(p){return [d.plan.ml+(p[0]-d.plan.xmin)*d.plan.scale, d.plan.mt+(d.plan.ymax-p[1])*d.plan.scale];}
  function ex(t){const g=d.err;return g.ml+(t-g.t0)/(g.t1-g.t0)*g.pw;}
  function ey(e){const g=d.err;return g.mt+(g.hi-Math.log10(Math.max(e,g.floor)))/(g.hi-g.lo)*g.ph;}
  function show(i, ev){
    let k=0;
    if(d.hasRef){const q=px(d.ref[i]);pdots[k].setAttribute('cx',q[0]);pdots[k].setAttribute('cy',q[1]);k++;}
    d.series.forEach(s=>{const q=px(s.xy[i]);pdots[k].setAttribute('cx',q[0]);pdots[k].setAttribute('cy',q[1]);k++;});
    ph.setAttribute('visibility','visible');
    let rows='<div><b>t = '+(d.t[i]-d.t[0]).toFixed(1)+' s</b></div>';
    if(eh){
      const x=ex(d.t[i]);const l=eh.querySelector('line');l.setAttribute('x1',x);l.setAttribute('x2',x);
      eh.querySelectorAll('circle').forEach((c,j)=>{c.setAttribute('cx',x);c.setAttribute('cy',ey(d.series[j].err[i]));});
      eh.setAttribute('visibility','visible');
      d.series.forEach(s=>{rows+='<div class="row"><span><i style="background:var(--'+s.slot+')"></i>'+s.short+'</span><span>'+fmt(s.err[i])+'</span></div>';});
    }
    tip.innerHTML=rows; tip.style.display='block';
    const box=sec.querySelector('.charts').getBoundingClientRect();
    let left=ev.clientX-box.left+14, top=ev.clientY-box.top+14;
    if(left+170>box.width) left-=190;
    tip.style.left=left+'px'; tip.style.top=top+'px';
  }
  function hide(){ph.setAttribute('visibility','hidden');if(eh)eh.setAttribute('visibility','hidden');tip.style.display='none';}
  plan.querySelector('rect.hit').addEventListener('mousemove',ev=>{
    const m=svgPoint(plan,ev);const base=d.hasRef?d.ref:d.series[0].xy;let best=0,bd=1e18;
    for(let i=0;i<base.length;i++){const q=px(base[i]);const dd=(q[0]-m.x)**2+(q[1]-m.y)**2;if(dd<bd){bd=dd;best=i;}}
    show(best,ev);});
  plan.querySelector('rect.hit').addEventListener('mouseleave',hide);
  if(errc){
    errc.querySelector('rect.hit').addEventListener('mousemove',ev=>{
      const m=svgPoint(errc,ev);const g=d.err;const t=g.t0+(m.x-g.ml)/g.pw*(g.t1-g.t0);
      let lo=0,hi=d.t.length-1;while(hi-lo>1){const mid=(lo+hi)>>1;if(d.t[mid]<t)lo=mid;else hi=mid;}
      show(Math.abs(d.t[lo]-t)<Math.abs(d.t[hi]-t)?lo:hi,ev);});
    errc.querySelector('rect.hit').addEventListener('mouseleave',hide);
  }
});
})();
"""


def build_section(sid, title, subtitle, segs, t, ref, series, table_rows, has_ref, note=None):
    """series: dicts with label, short, slot, est (full res), err (full res)."""
    idx = decimate(len(t))
    td = [t[i] for i in idx]
    ref_d = [ref[i][:2] for i in idx] if has_ref else []
    sd = [{"label": s["label"], "short": s["short"], "slot": s["slot"],
           "xy": [s["est"][i][:2] for i in idx], "err": [s["err"][i] for i in idx] if has_ref else []}
          for s in series]
    plan, pgeo = plan_svg(sid, segs, ref_d, sd, has_ref)
    errc, egeo = (error_svg(sid, td, sd) if has_ref else ("", None))
    data = {"t": td, "hasRef": has_ref, "ref": [[round(v, 4) for v in p] for p in ref_d],
            "series": [{"short": s["short"], "slot": s["slot"], "xy": [[round(v, 4) for v in p] for p in s["xy"]],
                        "err": [round(e, 5) for e in s["err"]]} for s in sd],
            "plan": pgeo, "err": egeo}

    lead = ""
    if has_ref and series:
        parts = ["%s %s m" % (html.escape(s["label"]), fmt_m(s["end"])) for s in series]
        lead = '<p class="lead">終點誤差：' + "；".join(parts) + "。</p>"
    legend = ['<div class="legend">']
    if has_ref:
        legend.append('<span><i class="key ref"></i>參考軌跡</span>')
    for s in series:
        legend.append('<span><i class="key" style="border-color:var(--%s)"></i>%s</span>' % (s["slot"], html.escape(s["label"])))
    if any(k == "wall" for k, *_ in segs):
        legend.append('<span><i class="key wall"></i>牆面</span>')
    if any(k == "person" for k, *_ in segs):
        legend.append('<span><i class="key person"></i>行人往返路徑</span>')
    legend.append("</div>")

    head = ["設定", "ATE (m)", "RPE (%)", "航向漂移 (°/100 m)", "終點誤差 (m)", "失效 (%)", "退化 (%)", "平均 (ms)", "p99 (ms)"]
    if not has_ref:
        head = ["設定", "路徑長度 (m)", "終點位置 (m)", "失效 (%)", "退化 (%)", "平均 (ms)", "p99 (ms)"]
    tr = ["<tr>" + "".join("<th>%s</th>" % h for h in head) + "</tr>"]
    for row in table_rows:
        sw = '<span class="sw" style="background:var(--%s)"></span>' % row["slot"] if row.get("slot") else \
             '<span class="sw" style="background:transparent"></span>'
        cells = [sw + html.escape(row["label"])] + row["cells"]
        tr.append('<tr%s>' % (' class="hl"' if row.get("slot") == "s1" else "") +
                  "".join("<td>%s</td>" % c for c in cells) + "</tr>")

    charts = ['<div class="charts"><div class="chart"><h3>平面路線圖（起點對齊參考軌跡，未做最佳化對齊）</h3>' + plan + "</div>"
              if has_ref else '<div class="charts"><div class="chart"><h3>平面路線圖（各自的里程計座標系）</h3>' + plan + "</div>"]
    if has_ref:
        charts.append('<div class="chart"><h3>位置誤差隨時間（對數刻度）</h3>' + errc + "</div>")
    charts.append('<div class="tip"></div></div>')
    html_ = ['<section class="card" data-id="%s">' % html.escape(sid),
             "<h2>%s</h2>" % html.escape(title), '<p class="sub">%s</p>' % html.escape(subtitle), lead,
             "".join(legend), "".join(charts),
             '<div class="tablewrap"><table>%s</table></div>' % "".join(tr)]
    if note:
        html_.append('<p class="note">%s</p>' % note)
    html_.append("</section>")
    return "\n".join(html_), data


def errors(ref, est):
    return [math.hypot(e[0] - g[0], e[1] - g[1]) for g, e in zip(ref, est)]


def sim_report(d):
    runs = []
    with open(os.path.join(d, "runs.csv"), newline="") as f:
        runs = list(csv.DictReader(f))
    order = []
    for r in runs:
        if r["scenario"] not in order:
            order.append(r["scenario"])
    sections, data = [], {}
    for sc in order:
        rs = [r for r in runs if r["scenario"] == sc]
        segs = read_map(os.path.join(d, rs[0]["world_file"]))
        loaded = {}
        for r in rs:
            t, gt, est, status = read_sim_run(os.path.join(d, r["file"]))
            est = anchor(est, gt[0])
            loaded[r["config_id"]] = (t, gt, est, status, r)
        t, gt = loaded[rs[0]["config_id"]][0], loaded[rs[0]["config_id"]][1]
        series, rows = [], []
        for cid, (tt, g, est, status, r) in loaded.items():
            m = eval_traj.metrics(g, est, 10.0)
            slot = SLOTS[SIM_HEADLINE.index(cid)] if cid in SIM_HEADLINE else None
            label = SIM_LABELS.get(cid, r["label"])
            if slot:
                if tt != t:  # association by nearest time
                    est = [est[min(range(len(tt)), key=lambda i: abs(tt[i] - x))] for x in t]
                series.append({"label": label, "short": SIM_SHORT.get(cid, label), "slot": slot, "est": est,
                               "err": errors(gt, est), "end": m["end_error_m"]})
            timing = cid != "wheel"
            rows.append({"label": label, "slot": slot, "cells": [
                fmt_m(m["ate_m"]), "%.2f" % m["rpe_pct"], "%.1f" % m["heading_deg_per_100m"], fmt_m(m["end_error_m"]),
                "%.1f" % float(r["fail_pct"]) if timing else "–", "%.1f" % float(r["deg_pct"]) if timing else "–",
                "%.2f" % float(r["mean_ms"]) if timing else "–", "%.2f" % float(r["p99_ms"]) if timing else "–"]})
        series.sort(key=lambda s: s["slot"])
        note = None
        if sc == "corridor":
            note = "無特徵走廊在只用光達時，縱向在物理上不可觀測；HyFLO 會把這些幀標為退化並放大共變異數，誤差大屬預期。"
        html_, dd = build_section(sc, SCENARIO_LABELS.get(sc, sc), "%s · %s" % (rs[0]["focus"], rs[0]["sensor"]),
                                  segs, t, gt, series, rows, True, note)
        sections.append(html_)
        data[sc] = dd
    intro = ("合成資料：場景、雜訊與參考軌跡都由 HyFLO 模擬器產生，用於驗證實作與相對比較，不代表實機精度。"
             "「純 range flow」是 HyFLO 關閉局部地圖配準的消融模式，概念上接近 RF2O，但不是 RF2O 本身。")
    return "HyFLO 模擬評估報告", "來源：%s" % os.path.abspath(d), intro, sections, data


def dataset_report(args):
    trajs = []
    for spec in args.traj:
        if "=" not in spec:
            raise SystemExit("--traj expects label=file, got %r" % spec)
        label, path = spec.split("=", 1)
        trajs.append((label, read_traj(path)))
    if len(trajs) > 3:
        print("note: only the first 3 trajectories are drawn; all appear in the table", file=sys.stderr)
    segs = read_map(args.map) if args.map else []
    has_ref = bool(args.ref)
    base_t = [r[0] for r in trajs[0][1]]
    if has_ref:
        ref_rows = [(r[0],) + r[1] for r in read_traj(args.ref)]
        ref_rows.sort()
        t, ref = [], []
        for tt in base_t:
            g = eval_traj.interpolate(ref_rows, tt, args.max_dt)
            if g is not None:
                t.append(tt)
                ref.append(g)
        if len(t) < 2:
            raise SystemExit("reference and first trajectory share fewer than two timestamps")
    else:
        t, ref = base_t, None
    series, rows = [], []
    for k, (label, rws) in enumerate(trajs):
        times = [r[0] for r in rws]
        est, status = [], []
        for tt in t:
            i = bisect.bisect_left(times, tt)
            j = min((c for c in (i - 1, i) if 0 <= c < len(rws)), key=lambda c: abs(times[c] - tt))
            est.append(rws[j][1])
            status.append(rws[j][2])
        if has_ref:
            est = anchor(est, ref[0])
        fails = 100.0 * sum(s in ("FLOW_ONLY", "PRIOR_ONLY", "RESET") for s in status) / len(status)
        degs = 100.0 * sum(s.startswith("DEGENERATE") for s in status) / len(status)
        slot = SLOTS[k] if k < 3 else None
        if has_ref:
            m = eval_traj.metrics(ref, est, args.segment)
            cells = [fmt_m(m["ate_m"]), "%.2f" % m["rpe_pct"], "%.1f" % m["heading_deg_per_100m"],
                     fmt_m(m["end_error_m"]), "%.1f" % fails, "%.1f" % degs, "–", "–"]
            end = m["end_error_m"]
        else:
            length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(est, est[1:]))
            cells = [fmt_m(length), "(%.2f, %.2f)" % est[-1][:2], "%.1f" % fails, "%.1f" % degs, "–", "–"]
            end = float("nan")
        if slot:
            series.append({"label": label, "short": label, "slot": slot, "est": est,
                           "err": errors(ref, est) if has_ref else [], "end": end})
        rows.append({"label": label, "slot": slot, "cells": cells})
    title = args.title or "軌跡比較"
    html_, dd = build_section("run", title, "參考軌跡：%s" % (args.ref or "無"), segs, t, ref or [], series, rows,
                              has_ref)
    intro = "估計軌跡依時間戳與第一條軌跡對齊；" + ("起點對齊參考軌跡，未做最佳化對齊。" if has_ref else "沒有參考軌跡，只畫出各自的里程計座標系。")
    return "HyFLO 軌跡報告", title, intro, [html_], {"run": dd}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", help="directory written by hyflo_sim_eval --csv")
    ap.add_argument("--traj", action="append", default=[], help="label=file (repeatable)")
    ap.add_argument("--ref", help="reference trajectory file")
    ap.add_argument("--map", help="map segments CSV")
    ap.add_argument("--title")
    ap.add_argument("--segment", type=float, default=10.0)
    ap.add_argument("--max-dt", type=float, default=0.05)
    ap.add_argument("-o", "--out", required=True)
    args = ap.parse_args()
    if args.sim:
        title, sub, intro, sections, data = sim_report(args.sim)
    elif args.traj:
        title, sub, intro, sections, data = dataset_report(args)
    else:
        ap.error("give --sim DIR or at least one --traj")

    stamp = datetime.datetime.now().strftime("%Y-%m-%d %H:%M")
    page = ["<!doctype html><html lang=\"zh-Hant\"><head><meta charset=\"utf-8\">",
            '<meta name="viewport" content="width=device-width, initial-scale=1">',
            "<title>%s</title><style>%s</style></head><body>" % (html.escape(title), CSS),
            '<div class="viz-root"><div class="wrap">',
            "<h1>%s</h1><p class=\"sub\">%s · 產生時間 %s</p><p class=\"note\">%s</p>" % (
                html.escape(title), html.escape(sub), stamp, html.escape(intro)),
            "\n".join(sections), "</div></div>",
            "<script>window.HYFLO_REPORT=%s;</script><script>%s</script></body></html>" % (
                json.dumps(data, separators=(",", ":")), JS)]
    with open(args.out, "w", encoding="utf-8") as f:
        f.write("\n".join(page))
    print("wrote %s (%d section%s)" % (args.out, len(sections), "" if len(sections) == 1 else "s"))


if __name__ == "__main__":
    main()
