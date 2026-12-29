#include "hyflo/range_flow.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace hyflo {

RangeImage downsampleImage(const RangeImage& img) {
  const int n = img.size() / 2;
  RangeImage out;
  out.resize(n, img.angle_min + 0.5 * img.angle_inc, 2.0 * img.angle_inc);
  for (int j = 0; j < n; ++j) {
    const int a = 2 * j, b = 2 * j + 1;
    double sum = 0.0;
    int cnt = 0;
    bool edge = false;
    for (int k : {a, b}) {
      if (!img.valid[k]) continue;
      if (img.edge[k]) { edge = true; continue; }
      sum += img.r[k];
      ++cnt;
    }
    if (cnt > 0) {
      out.r[j] = sum / cnt;
      out.valid[j] = 1;
    } else if (edge) {
      // Only edge children: keep a value so the bin stays an (edge) return.
      out.r[j] = img.valid[a] ? img.r[a] : img.r[b];
      out.valid[j] = 1;
    }
    out.edge[j] = edge ? 1 : 0;
  }
  return out;
}

namespace {

struct Constraint {
  Vec3 a;
  double e;  // R_cur - R_warp [m]
  double w;  // 7.3 prior weight [1/m^2]
};

// Reference returns of one pyramid level, as an ordered polyline in their own frame.
struct RefLevel {
  std::vector<Vec2> pts;
  std::vector<uint8_t> connect;  // pts[k] and pts[k+1] lie on the same surface
  std::vector<uint8_t> edge;
};

RefLevel prepareRef(const RangeImage& ref, const Params& p) {
  RefLevel L;
  const int n = ref.size();
  for (int i = 0; i < n; ++i) {
    if (!ref.valid[i]) continue;
    const double a = ref.angle(i);
    L.pts.push_back(Vec2(ref.r[i] * std::cos(a), ref.r[i] * std::sin(a)));
    L.connect.push_back(i + 1 < n && ref.valid[i + 1] &&
                        sameSurface(ref.r[i], ref.r[i + 1], p.d_edge, p.k_edge));
    L.edge.push_back(ref.edge[i]);
  }
  return L;
}

// Ref points expressed in the current frame, resampled onto the current grid.
RangeImage warp(const RefLevel& ref, const SE2& delta, const RangeImage& grid,
                const std::vector<Vec2>& dirs, const Params& p, std::vector<Vec2>* tp,
                std::vector<double>* ang) {
  const SE2 inv = delta.inverse();
  const size_t n = ref.pts.size();
  tp->resize(n);
  ang->resize(n);
  for (size_t k = 0; k < n; ++k) {
    const Vec2 q = inv * ref.pts[k];
    (*tp)[k] = q;
    (*ang)[k] = std::atan2(q.y, q.x);
  }
  RangeImage out = renderPolylinePrepared(*tp, *ang, ref.connect, grid, dirs, 8.0);
  markEdges(&out, p.d_edge, p.k_edge);
  // Edges of the reference survive the warp: mark the bins they land in.
  for (size_t k = 0; k < n; ++k) {
    if (!ref.edge[k]) continue;
    const int b = out.binOf((*ang)[k]);
    if (b >= 0) out.edge[b] = 1;
  }
  return out;
}

void buildConstraints(const RangeImage& cur, const RangeImage& wrp, const std::vector<Vec2>& dirs,
                      const Params& p, std::vector<Constraint>* out) {
  out->clear();
  const int n = cur.size();
  const double inc = cur.angle_inc;
  const double s2 = p.sigma_r * p.sigma_r;
  for (int i = 0; i < n; ++i) {
    const int im = cur.neighbor(i, -1), ip = cur.neighbor(i, 1);
    if (im < 0 || ip < 0) continue;
    if (!cur.usable(i) || !cur.usable(im) || !cur.usable(ip)) continue;
    if (!wrp.usable(i) || !wrp.usable(im) || !wrp.usable(ip)) continue;
    const double e = cur.r[i] - wrp.r[i];
    if (std::fabs(e) > p.flow_max_diff) continue;
    const double dc = (cur.r[ip] - cur.r[im]) / (2.0 * inc);
    const double dw = (wrp.r[ip] - wrp.r[im]) / (2.0 * inc);
    const double Ra = 0.5 * (dc + dw);
    const double r = cur.r[i];
    const double ca = dirs[i].x, sa = dirs[i].y;
    Constraint c;
    c.a = Vec3(ca + Ra * sa / r, sa - Ra * ca / r, -Ra);
    c.e = e;
    c.w = 1.0 / (s2 + p.lambda_d * (dc - dw) * (dc - dw));
    out->push_back(c);
  }
}

double robustScale(const std::vector<Constraint>& cs, double s_min) {
  std::vector<double> v(cs.size());
  for (size_t i = 0; i < cs.size(); ++i) v[i] = cs[i].e;
  const size_t mid = v.size() / 2;
  std::nth_element(v.begin(), v.begin() + mid, v.end());
  const double med = v[mid];
  for (double& x : v) x = std::fabs(x - med);
  std::nth_element(v.begin(), v.begin() + mid, v.end());
  return std::max(1.4826 * v[mid], s_min);
}

// IRLS normal equations at the current linearization point.
void accumulate(const std::vector<Constraint>& cs, double s, double c, Mat3* H, Vec3* g) {
  *H = Mat3::zero();
  *g = Vec3();
  for (const Constraint& k : cs) {
    const double u = k.e / (c * s);
    const double wt = k.w / (1.0 + u * u);
    addOuter(H, k.a, wt);
    *g += k.a * (wt * k.e);
  }
}

bool wellConditioned(const Mat3& H_data, double L, double max_cond) {
  const Mat3 S = Mat3::diag(1.0, 1.0, 1.0 / std::max(L, 1e-3));
  Vec3 ev;
  Mat3 V;
  eigenSymmetric(S * H_data * S, &ev, &V);
  return ev[0] > 0.0 && ev[2] / ev[0] < max_cond;
}

}  // namespace

FlowResult estimateRangeFlow(const RangeImage& ref, const RangeImage& cur, const SE2& init,
                             const SE2& prior, const Mat3& prior_info, double length_scale,
                             const Params& p) {
  FlowResult res;
  res.delta = init;
  if (ref.size() < 8 || cur.size() < 8) return res;

  int levels = std::max(1, p.n_pyr);
  while (levels > 1 && (cur.size() >> (levels - 1)) < 32) --levels;
  std::vector<RangeImage> refPyr{ref}, curPyr{cur};
  for (int l = 1; l < levels; ++l) {
    refPyr.push_back(downsampleImage(refPyr.back()));
    curPyr.push_back(downsampleImage(curPyr.back()));
  }
  std::vector<RefLevel> refLv;
  std::vector<std::vector<Vec2>> dirs;
  for (int l = 0; l < levels; ++l) {
    refLv.push_back(prepareRef(refPyr[l], p));
    dirs.push_back(binDirections(curPyr[l]));
  }

  SE2 est = init;
  std::vector<Constraint> cs;
  std::vector<Vec2> tp;
  std::vector<double> ang;
  for (int l = levels - 1; l >= 0; --l) {
    const int n_min = l == 0 ? p.n_min_flow : std::max(10, p.n_min_flow >> l);
    for (int it = 0; it < p.flow_max_iter; ++it) {
      const RangeImage w = warp(refLv[l], est, curPyr[l], dirs[l], p, &tp, &ang);
      buildConstraints(curPyr[l], w, dirs[l], p, &cs);
      if (static_cast<int>(cs.size()) < n_min) break;
      const double s = robustScale(cs, p.s_min);
      Mat3 H;
      Vec3 g;
      accumulate(cs, s, p.cauchy_c, &H, &g);
      const Vec3 ep = (prior.inverse() * est).log();
      H += prior_info;
      g += prior_info * ep;
      Vec3 d;
      if (!solveSPD(H, -g, &d)) break;
      est = est * SE2::exp(d);
      ++res.iterations;
      if (d.norm() < p.flow_eps) break;
    }
  }

  // Final evaluation at the estimate (finest level) for statistics and information.
  const RangeImage w = warp(refLv[0], est, curPyr[0], dirs[0], p, &tp, &ang);
  buildConstraints(curPyr[0], w, dirs[0], p, &cs);
  res.delta = est;
  res.used = static_cast<int>(cs.size());
  if (res.used < p.n_min_flow) return res;
  res.scale = robustScale(cs, p.s_min);
  Vec3 g;
  accumulate(cs, res.scale, p.cauchy_c, &res.H_data, &g);
  res.H = res.H_data + prior_info;
  int inliers = 0, valid = 0;
  for (const Constraint& k : cs)
    if (std::fabs(k.e) < p.cauchy_c * res.scale) ++inliers;
  for (int i = 0; i < cur.size(); ++i) valid += cur.valid[i];
  res.inlier_ratio = valid > 0 ? static_cast<double>(inliers) / valid : 0.0;
  res.ran = wellConditioned(res.H_data, length_scale, p.flow_max_cond);
  return res;
}

}  // namespace hyflo
