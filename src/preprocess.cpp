#include "hyflo/preprocess.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>

namespace hyflo {

void RangeImage::resize(int n, double amin, double inc) {
  angle_min = amin;
  angle_inc = inc;
  full_circle = n > 1 && inc * n >= 2.0 * kPi - 0.5 * std::fabs(inc);
  r.assign(n, 0.0);
  valid.assign(n, 0);
  edge.assign(n, 0);
}

int RangeImage::binOf(double a) const {
  const int n = size();
  if (n == 0 || angle_inc <= 0.0) return -1;
  if (full_circle) {
    double d = std::fmod(a - angle_min, 2.0 * kPi);
    if (d < 0.0) d += 2.0 * kPi;
    int idx = static_cast<int>(std::floor(d / angle_inc + 0.5));
    return idx % n;
  }
  const double half = 0.5 * (n - 1) * angle_inc;
  const double d = wrapAngle(a - (angle_min + half)) + half;
  const int idx = static_cast<int>(std::floor(d / angle_inc + 0.5));
  return (idx < 0 || idx >= n) ? -1 : idx;
}

double RangeImage::binCoord(double a) const {
  const int n = size();
  if (n == 0 || angle_inc <= 0.0) return -1e9;
  if (full_circle) {
    double d = std::fmod(a - angle_min, 2.0 * kPi);
    if (d < 0.0) d += 2.0 * kPi;
    return d / angle_inc;
  }
  const double half = 0.5 * (n - 1) * angle_inc;
  return (wrapAngle(a - (angle_min + half)) + half) / angle_inc;
}

int RangeImage::neighbor(int i, int d) const {
  const int n = size();
  int j = i + d;
  if (full_circle) return ((j % n) + n) % n;
  return (j < 0 || j >= n) ? -1 : j;
}

void markEdges(RangeImage* img, double d_edge, double k_edge) {
  const int n = img->size();
  std::fill(img->edge.begin(), img->edge.end(), 0);
  for (int i = 0; i < n; ++i) {
    const int j = img->neighbor(i, 1);
    if (j < 0 || !img->valid[i] || !img->valid[j]) continue;
    const double ri = img->r[i], rj = img->r[j];
    if (std::fabs(rj - ri) > d_edge + k_edge * std::min(ri, rj)) {
      img->edge[i] = 1;
      img->edge[j] = 1;
    }
  }
}

RangeImage splatPoints(const std::vector<Vec2>& pts_lidar, const RangeImage& grid) {
  RangeImage out;
  out.resize(grid.size(), grid.angle_min, grid.angle_inc);
  for (const Vec2& q : pts_lidar) {
    const int b = out.binOf(std::atan2(q.y, q.x));
    if (b < 0) continue;
    const double rr = q.norm();
    if (!out.valid[b] || rr < out.r[b]) {
      out.r[b] = rr;
      out.valid[b] = 1;
    }
  }
  return out;
}

std::vector<Vec2> binDirections(const RangeImage& grid) {
  std::vector<Vec2> d(grid.size());
  for (int i = 0; i < grid.size(); ++i) d[i] = Vec2(std::cos(grid.angle(i)), std::sin(grid.angle(i)));
  return d;
}

RangeImage renderPolylinePrepared(const std::vector<Vec2>& pts, const std::vector<double>& angles,
                                  const std::vector<uint8_t>& connect_next, const RangeImage& grid,
                                  const std::vector<Vec2>& bin_dirs, double max_bins) {
  RangeImage out;
  out.resize(grid.size(), grid.angle_min, grid.angle_inc);
  const int n = out.size();
  auto put = [&out](int b, double r) {
    if (!out.valid[b] || r < out.r[b]) {
      out.r[b] = r;
      out.valid[b] = 1;
    }
  };
  // Pass 1: exact ray / segment intersections at bin centres.
  for (size_t i = 0; i + 1 < pts.size(); ++i) {
    if (!connect_next[i]) continue;
    const Vec2& p0 = pts[i];
    const double a0 = angles[i];
    const double da = wrapAngle(angles[i + 1] - a0);
    const double u0 = out.binCoord(a0);
    if (u0 < -1e8 || std::fabs(da) > max_bins * out.angle_inc) continue;
    const double u1 = u0 + da / out.angle_inc;
    const Vec2 e = pts[i + 1] - p0;
    const double num = p0.cross(e);
    for (int j = static_cast<int>(std::ceil(std::min(u0, u1))); j <= static_cast<int>(std::floor(std::max(u0, u1))); ++j) {
      const int b = out.full_circle ? ((j % n) + n) % n : j;
      if (b < 0 || b >= n) continue;
      const double denom = bin_dirs[b].cross(e);
      if (std::fabs(denom) < 1e-12) continue;
      const double dist = num / denom;
      if (dist > 0.0) put(b, dist);
    }
  }
  // Pass 2: points not covered by a segment fill their nearest empty bin.
  std::vector<uint8_t> from_segment(out.valid);
  for (size_t i = 0; i < pts.size(); ++i) {
    const int b = out.binOf(angles[i]);
    if (b < 0 || from_segment[b]) continue;
    put(b, pts[i].norm());
  }
  return out;
}

RangeImage renderPolyline(const std::vector<Vec2>& pts, const std::vector<uint8_t>& connect_next,
                          const RangeImage& grid, double max_bins) {
  std::vector<double> angles(pts.size());
  for (size_t i = 0; i < pts.size(); ++i) angles[i] = std::atan2(pts[i].y, pts[i].x);
  return renderPolylinePrepared(pts, angles, connect_next, grid, binDirections(grid), max_bins);
}

std::vector<Vec2> voxelDownsample(const std::vector<Vec2>& pts, double voxel) {
  std::vector<Vec2> out;
  out.reserve(pts.size());
  std::unordered_map<uint64_t, char> seen;
  seen.reserve(pts.size() * 2);
  const double inv = 1.0 / voxel;
  for (const Vec2& p : pts) {
    const int ix = static_cast<int>(std::floor(p.x * inv));
    const int iy = static_cast<int>(std::floor(p.y * inv));
    if (seen.emplace(voxelKey(ix, iy), 1).second) out.push_back(p);
  }
  return out;
}

namespace {

bool inMaskedInterval(double a, const std::vector<std::pair<double, double>>& masks) {
  for (const auto& m : masks) {
    const double width = m.second - m.first;
    double d = std::fmod(a - m.first, 2.0 * kPi);
    if (d < 0.0) d += 2.0 * kPi;
    if (d <= width) return true;
  }
  return false;
}

}  // namespace

PreprocessedScan preprocess(const LaserScan& scan, const Vec3& twist_pred, bool deskew,
                            const Params& p) {
  PreprocessedScan out;
  out.stamp = scan.t_end;
  const int n = static_cast<int>(scan.ranges.size());
  out.image.resize(n, scan.angle_min, scan.angle_increment);
  if (n == 0) return out;

  // 5.1 validity
  std::vector<uint8_t> ok(n, 0);
  for (int i = 0; i < n; ++i) {
    const double r = scan.ranges[i];
    const double a = scan.angle_min + i * scan.angle_increment;
    ok[i] = std::isfinite(r) && r >= p.r_min && r <= p.r_max && !inMaskedInterval(a, p.masked_angles);
  }
  std::vector<uint8_t> keep(ok);
  const double inf = std::numeric_limits<double>::infinity();
  for (int i = 0; i < n; ++i) {
    if (!ok[i]) continue;
    const int a = out.image.neighbor(i, -1), b = out.image.neighbor(i, 1);
    const double da = (a >= 0 && ok[a]) ? std::fabs(scan.ranges[i] - scan.ranges[a]) : inf;
    const double db = (b >= 0 && ok[b]) ? std::fabs(scan.ranges[i] - scan.ranges[b]) : inf;
    if (da > p.d_iso && db > p.d_iso) keep[i] = 0;
  }

  // 5.2 per-beam time, 5.3 deskew into the body frame at t_end
  const bool have_times = static_cast<int>(scan.beam_times.size()) == n;
  const double span = scan.t_end - scan.t_start;
  const SE2 L_inv = p.T_BL.inverse();
  std::vector<Vec2> lidar_pts;
  std::vector<uint8_t> connect;
  lidar_pts.reserve(n);
  connect.reserve(n);
  out.points.reserve(n);
  std::vector<double> ranges;
  ranges.reserve(n);
  for (int i = 0; i < n; ++i) {
    if (!keep[i]) continue;
    const int nx = i + 1;
    connect.push_back(nx < n && keep[nx] &&
                      sameSurface(scan.ranges[i], scan.ranges[nx], p.d_edge, p.k_edge));
    const double r = scan.ranges[i];
    const double a = scan.angle_min + i * scan.angle_increment;
    Vec2 pb = p.T_BL * Vec2(r * std::cos(a), r * std::sin(a));
    if (deskew) {
      const double ti = have_times ? scan.beam_times[i]
                                   : (n > 1 ? scan.t_start + span * i / (n - 1) : scan.t_end);
      const double tau = ti - scan.t_end;
      pb = SE2::exp(twist_pred * tau) * pb;
    }
    out.points.push_back(pb);
    lidar_pts.push_back(L_inv * pb);
    ranges.push_back(r);
  }

  // 5.4 range image from deskewed points, 5.5 discontinuities
  out.image = renderPolyline(lidar_pts, connect, out.image, 1.5);
  markEdges(&out.image, p.d_edge, p.k_edge);

  // 5.6 registration subset
  out.subset = voxelDownsample(out.points, p.v_reg);

  out.valid_ratio = static_cast<double>(out.points.size()) / n;
  if (!ranges.empty()) {
    std::nth_element(ranges.begin(), ranges.begin() + ranges.size() / 2, ranges.end());
    out.median_range = ranges[ranges.size() / 2];
  }
  return out;
}

}  // namespace hyflo
