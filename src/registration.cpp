#include "hyflo/registration.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>

#include "hyflo/degeneracy.hpp"

namespace hyflo {

namespace {

struct NormalEntry {
  bool ok = false;
  Vec2 n;
};

struct Accumulated {
  Mat3 H_data;
  Vec3 g;
  int n_corr = 0;
  int n_res = 0;      // residual degrees of freedom
  double sum_e2 = 0;  // unweighted
  double chi2 = 0;    // weighted (information units)
};

// Geman-McClure IRLS weight, 1 at zero residual.
double gmWeight(double e, double kappa) {
  const double k2 = kappa * kappa;
  const double d = k2 + e * e;
  return k2 * k2 / (d * d);
}

Accumulated accumulateData(const LocalMap& map, const std::vector<Vec2>& subset, const SE2& T,
                           double tau, const Params& p,
                           std::unordered_map<uint64_t, NormalEntry>* normals) {
  Accumulated acc;
  const double kappa = std::max(tau / 3.0, 1e-4);
  const double inv_s2 = 1.0 / (p.sigma_icp * p.sigma_icp);
  const double c = std::cos(T.theta), s = std::sin(T.theta);
  const Vec2 col0(c, s), col1(-s, c);
  for (const Vec2& sp : subset) {
    const Vec2 pw = T * sp;
    Vec2 q;
    uint64_t id;
    if (!map.nearest(pw, tau, &q, &id)) continue;
    auto it = normals->find(id);
    if (it == normals->end()) {
      NormalEntry ne;
      ne.ok = map.lineNormal(q, p.r_n, p.n_normal, p.eps_line, &ne.n);
      it = normals->emplace(id, ne).first;
    }
    const Vec2 col2 = T.rotate(Vec2(-sp.y, sp.x));
    const Vec2 d = pw - q;
    if (it->second.ok) {
      const Vec2& n = it->second.n;
      const double e = n.dot(d);
      const Vec3 J(n.dot(col0), n.dot(col1), n.dot(col2));
      const double wt = gmWeight(std::fabs(e), kappa) * inv_s2;
      addOuter(&acc.H_data, J, wt);
      acc.g += J * (wt * e);
      acc.sum_e2 += e * e;
      acc.chi2 += wt * e * e;
      acc.n_res += 1;
    } else {
      const double wt = gmWeight(d.norm(), kappa) * inv_s2;
      const Vec3 Jx(col0.x, col1.x, col2.x), Jy(col0.y, col1.y, col2.y);
      addOuter(&acc.H_data, Jx, wt);
      addOuter(&acc.H_data, Jy, wt);
      acc.g += Jx * (wt * d.x) + Jy * (wt * d.y);
      acc.sum_e2 += d.squaredNorm();
      acc.chi2 += wt * d.squaredNorm();
      acc.n_res += 2;
    }
    ++acc.n_corr;
  }
  return acc;
}

// Robust (Dynamic Covariance Scaling, Agarwal et al. 2013) weights of the prior,
// one per axis: s_i = min(1, 2*phi / (phi + z_i^2)), information scaled by s_i^2.
// z_i is the innovation between the prior and the lidar-only estimate, in units
// of the sum of both standard deviations. The lidar-only target comes from the
// data terms alone, regularised toward the prior (a tiny share of its
// information), and its variance is inflated along a degenerate direction as in
// M5: a weakly observed axis (corridor) neither disagrees with the prior nor is
// believed over it, so the prior keeps full weight there. The test uses the
// innovation, not the residual at the MAP optimum, which understates a gross
// prior error by 1 + h/lambda when prior and data information are comparable.
Vec3 priorScale(const Vec3& ep, const Mat3& prior_info, const Vec3& prior_var, const Vec3& axes, const Accumulated& data,
                double L, const Params& p, Vec3* z_out) {
  Vec3 s(1.0, 1.0, 1.0);
  if (p.prior_dcs_phi <= 0.0 && !z_out) return s;
  const double eps = 1e-3;
  const Mat3 A = data.H_data + prior_info * eps;
  Vec3 step;
  Mat3 Ainv;
  if (!solveSPD(A, -(data.g + (prior_info * ep) * eps), &step) || !inverse(A, &Ainv)) return s;
  const Vec3 innovation = step + ep;  // lidar-only target minus prior target
  const double gain = p.gamma_cov * (data.n_res > 3 ? std::max(1.0, data.chi2 / (data.n_res - 3)) : 1.0);
  Mat3 lidar_cov = Ainv * gain;
  const DegeneracyResult deg = analyzeDegeneracy(data.H_data, data.n_corr, L, p.sigma_icp, p.lambda_deg);
  // Just above the degeneracy threshold the Hessian still looks informative while the
  // estimate is dominated by unmodelled (systematic) errors: ramp the inflation in
  // between kMargin * lambda_deg (none) and lambda_deg (gamma_deg).
  const double kMargin = 4.0;
  const double ramp = std::min(1.0, std::max(0.0, (kMargin * p.lambda_deg - deg.min_eigen) / ((kMargin - 1.0) * p.lambda_deg)));
  if (ramp > 0.0) lidar_cov = inflateAlong(lidar_cov, deg.direction, L, 1.0 + (p.gamma_deg - 1.0) * ramp);
  for (int i = 0; i < 3; ++i) {
    if (axes[i] <= 0.0) continue;  // constant-velocity axis: not a measurement
    const double var = prior_var[i] + lidar_cov(i, i);
    if (!(var > 0.0)) continue;
    const double z2 = innovation[i] * innovation[i] / var;
    if (z_out) (*z_out)[i] = innovation[i] / std::sqrt(var);
    if (p.prior_dcs_phi > 0.0) s[i] = std::min(1.0, 2.0 * p.prior_dcs_phi / (p.prior_dcs_phi + z2));
  }
  return s;
}

// Adds the prior and kinematic terms to (H, g) at pose T. Returns the scale of the prior.
Vec3 addPriorTerms(const RegistrationInput& in, const Vec3& prior_var, const Accumulated& data, const SE2& T,
                   const Params& p, Mat3* H, Vec3* g, Vec3* z_out = nullptr) {
  const SE2 dT = in.prev_pose.inverse() * T;
  const Vec3 ep = (in.prior_delta.inverse() * dT).log();
  const Vec3 s = priorScale(ep, in.prior_info, prior_var, in.robust_axes, data, in.L, p, z_out);
  Mat3 info = in.prior_info;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) info(i, j) *= s[i] * s[j];
  *H += info;
  *g += info * ep;
  if (in.kinematic) {
    const double th = dT.theta;
    const double t = std::tan(0.5 * th);
    const double ch = std::cos(0.5 * th);
    const double e = dT.y - dT.x * t;
    const Vec3 J(std::sin(th) - t * std::cos(th), std::cos(th) + t * std::sin(th),
                 -dT.x * 0.5 / (ch * ch));
    const double wk = 1.0 / (p.sigma_kin * p.sigma_kin);
    addOuter(H, J, wk);
    *g += J * (wk * e);
  }
  return s;
}

}  // namespace

RegistrationResult registerToMap(const LocalMap& map, const RegistrationInput& in, const Params& p) {
  RegistrationResult res;
  res.pose = in.init;
  if (!in.subset || in.subset->empty() || map.numPoints() == 0) return res;
  res.n_query = static_cast<int>(in.subset->size());

  // Marginal variances of the prior before adaptive inflation, the reference for
  // the consistency tests (no prior information = no tests).
  Vec3 prior_var = in.prior_var_ref;
  Mat3 prior_cov;
  if (prior_var[0] + prior_var[1] + prior_var[2] <= 0.0 && inverse(in.prior_info, &prior_cov))
    for (int i = 0; i < 3; ++i) prior_var[i] = prior_cov(i, i);

  std::unordered_map<uint64_t, NormalEntry> normals;
  normals.reserve(in.subset->size() * 2);
  SE2 T = in.init;
  for (int it = 0; it < p.n_icp; ++it) {
    Accumulated acc = accumulateData(map, *in.subset, T, in.tau, p, &normals);
    if (acc.n_corr < 3) return res;
    Mat3 H = acc.H_data;
    Vec3 g = acc.g;
    addPriorTerms(in, prior_var, acc, T, p, &H, &g);
    Vec3 d;
    if (!solveSPD(H, -g, &d)) return res;
    T = T * SE2::exp(d);
    ++res.iterations;
    if (d.norm() < p.eps_icp) break;
  }

  // Statistics and information at the final estimate.
  const Accumulated acc = accumulateData(map, *in.subset, T, in.tau, p, &normals);
  if (acc.n_corr < 3) return res;
  res.pose = T;
  res.H_data = acc.H_data;
  res.H = acc.H_data;
  Vec3 g = acc.g;
  const Vec3 s = addPriorTerms(in, prior_var, acc, T, p, &res.H, &g, &res.innovation_z);
  res.prior_weight = Vec3(s[0] * s[0], s[1] * s[1], s[2] * s[2]);
  res.n_corr = acc.n_corr;
  res.inlier_ratio = static_cast<double>(acc.n_corr) / res.n_query;
  res.rms = std::sqrt(acc.sum_e2 / acc.n_corr);
  res.chi2_red = acc.n_res > 3 ? acc.chi2 / (acc.n_res - 3) : 1.0;
  res.ran = true;
  return res;
}

bool correlativeSearch(const LocalMap& map, const std::vector<Vec2>& subset, const SE2& center,
                       const Params& p, SE2* best, double* score) {
  std::vector<Vec2> pts;
  map.collect(center.translation(), p.r_map, &pts);
  if (pts.empty() || subset.empty()) return false;

  // Lookup grid: 1 at a map point's cell, 0.5 on its 8 neighbours.
  const double res = 0.5 * map.voxelSize();
  double xmin = pts[0].x, xmax = pts[0].x, ymin = pts[0].y, ymax = pts[0].y;
  for (const Vec2& q : pts) {
    xmin = std::min(xmin, q.x); xmax = std::max(xmax, q.x);
    ymin = std::min(ymin, q.y); ymax = std::max(ymax, q.y);
  }
  xmin -= 2 * res; ymin -= 2 * res;
  const int W = static_cast<int>((xmax - xmin) / res) + 3;
  const int Hh = static_cast<int>((ymax - ymin) / res) + 3;
  if (static_cast<double>(W) * Hh > 2.5e7) return false;
  std::vector<float> grid(static_cast<size_t>(W) * Hh, 0.0f);
  for (const Vec2& q : pts) {
    const int ix = static_cast<int>((q.x - xmin) / res), iy = static_cast<int>((q.y - ymin) / res);
    for (int dx = -1; dx <= 1; ++dx)
      for (int dy = -1; dy <= 1; ++dy) {
        const int x = ix + dx, y = iy + dy;
        if (x < 0 || y < 0 || x >= W || y >= Hh) continue;
        float& v = grid[static_cast<size_t>(y) * W + x];
        v = std::max(v, (dx == 0 && dy == 0) ? 1.0f : 0.5f);
      }
  }

  // Subsample the scan to at most 300 points.
  std::vector<Vec2> sc;
  const size_t step = std::max<size_t>(1, subset.size() / 300);
  for (size_t i = 0; i < subset.size(); i += step) sc.push_back(subset[i]);

  const double dth_step = 1.0 * kPi / 180.0;
  const int nth = static_cast<int>(p.csm_dtheta / dth_step);
  const int nxy = static_cast<int>(p.csm_dxy / res);
  double best_score = -1.0;
  std::vector<Vec2> rotated(sc.size());
  for (int a = -nth; a <= nth; ++a) {
    const SE2 R(0.0, 0.0, center.theta + a * dth_step);
    for (size_t i = 0; i < sc.size(); ++i) rotated[i] = R.rotate(sc[i]);
    for (int ix = -nxy; ix <= nxy; ++ix)
      for (int iy = -nxy; iy <= nxy; ++iy) {
        const double tx = center.x + ix * res, ty = center.y + iy * res;
        double sum = 0.0;
        for (const Vec2& q : rotated) {
          const int gx = static_cast<int>((q.x + tx - xmin) / res);
          const int gy = static_cast<int>((q.y + ty - ymin) / res);
          if (gx < 0 || gy < 0 || gx >= W || gy >= Hh) continue;
          sum += grid[static_cast<size_t>(gy) * W + gx];
        }
        const double sc_val = sum / sc.size();
        if (sc_val > best_score) {
          best_score = sc_val;
          *best = SE2(tx, ty, R.theta);
        }
      }
  }
  *score = best_score;
  return best_score >= 0.0;
}

}  // namespace hyflo
