// Trajectory error metrics of spec 13.4: ATE after SE(2) alignment and RPE per segment length.
#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include "hyflo/se2.hpp"

namespace hyflo {
namespace sim {

struct TrajectoryMetrics {
  double ate = 0.0;               // [m] RMS after rigid alignment (no scale)
  double rpe_trans_pct = 0.0;     // [%] mean translational error per segment
  double rpe_rot_deg_100m = 0.0;  // [deg / 100 m] mean heading error per segment, scaled
  double final_error = 0.0;       // [m] end-point error without alignment
  double length = 0.0;            // [m] ground-truth path length
  double segment = 0.0;           // [m] segment length used for RPE
};

// gt and est are sampled at the same instants and start at the same pose.
inline TrajectoryMetrics evaluateTrajectory(const std::vector<SE2>& gt, const std::vector<SE2>& est,
                                            double segment = 10.0) {
  TrajectoryMetrics m;
  const size_t n = std::min(gt.size(), est.size());
  if (n < 2) return m;

  // Express both relative to their first pose.
  const SE2 g0 = gt[0].inverse(), e0 = est[0].inverse();
  std::vector<SE2> G(n), E(n);
  for (size_t i = 0; i < n; ++i) { G[i] = g0 * gt[i]; E[i] = e0 * est[i]; }

  // ATE: closed-form 2D rigid alignment of E onto G.
  Vec2 cg, ce;
  for (size_t i = 0; i < n; ++i) { cg += G[i].translation(); ce += E[i].translation(); }
  cg = cg * (1.0 / n);
  ce = ce * (1.0 / n);
  double sdot = 0.0, scross = 0.0;
  for (size_t i = 0; i < n; ++i) {
    const Vec2 p = E[i].translation() - ce, q = G[i].translation() - cg;
    sdot += p.dot(q);
    scross += p.cross(q);
  }
  const SE2 R(0.0, 0.0, std::atan2(scross, sdot));
  const Vec2 t = cg - R.rotate(ce);
  double se = 0.0;
  for (size_t i = 0; i < n; ++i) {
    const Vec2 a = R.rotate(E[i].translation()) + t;
    se += (a - G[i].translation()).squaredNorm();
  }
  m.ate = std::sqrt(se / n);
  m.final_error = (E[n - 1].translation() - G[n - 1].translation()).norm();

  // RPE over segments of ground-truth path length.
  std::vector<double> dist(n, 0.0);
  for (size_t i = 1; i < n; ++i) dist[i] = dist[i - 1] + (G[i].translation() - G[i - 1].translation()).norm();
  m.length = dist[n - 1];
  double seg = segment;
  if (m.length < 2.0 * seg) seg = std::max(0.5 * m.length, 1e-6);
  m.segment = seg;
  double st = 0.0, sr = 0.0;
  int cnt = 0;
  size_t j = 0;
  for (size_t i = 0; i < n; ++i) {
    if (j < i) j = i;
    while (j < n && dist[j] - dist[i] < seg) ++j;
    if (j >= n) break;
    const SE2 dg = G[i].inverse() * G[j];
    const SE2 de = E[i].inverse() * E[j];
    const SE2 err = dg.inverse() * de;
    st += err.translation().norm() / (dist[j] - dist[i]);
    sr += std::fabs(err.theta) / (dist[j] - dist[i]);
    ++cnt;
  }
  if (cnt > 0) {
    m.rpe_trans_pct = 100.0 * st / cnt;
    m.rpe_rot_deg_100m = 100.0 * (sr / cnt) * 180.0 / kPi;
  }
  return m;
}

}  // namespace sim
}  // namespace hyflo
