#include "hyflo/local_map.hpp"

#include <algorithm>
#include <cmath>

#include "hyflo/preprocess.hpp"

namespace hyflo {

namespace {

int keyX(uint64_t k) { return static_cast<int32_t>(static_cast<uint32_t>(k >> 32)); }
int keyY(uint64_t k) { return static_cast<int32_t>(static_cast<uint32_t>(k & 0xffffffffu)); }

}  // namespace

LocalMap::LocalMap(double voxel, int max_points_per_voxel)
    : voxel_(voxel), inv_(1.0 / voxel), max_points_(std::min(std::max(1, max_points_per_voxel), 64)) {}

void LocalMap::insert(const std::vector<Vec2>& pts) {
  for (const Vec2& p : pts) {
    std::vector<Vec2>& cell = voxels_[voxelKey(cellOf(p.x), cellOf(p.y))];
    if (static_cast<int>(cell.size()) >= max_points_) continue;
    cell.push_back(p);
    ++n_points_;
    dirty_ = true;
  }
}

void LocalMap::removeFar(const Vec2& center, double radius) {
  const double r2 = radius * radius;
  for (auto it = voxels_.begin(); it != voxels_.end();) {
    const Vec2& p = it->second.front();
    if ((p - center).squaredNorm() > r2) {
      n_points_ -= it->second.size();
      it = voxels_.erase(it);
      dirty_ = true;
    } else {
      ++it;
    }
  }
}

void LocalMap::clear() {
  voxels_.clear();
  n_points_ = 0;
  dirty_ = true;
}

void LocalMap::ensureIndex() const {
  if (!dirty_) return;
  dirty_ = false;
  flat_.clear();
  if (voxels_.empty()) {
    gw_ = gh_ = 0;
    start_.assign(1, 0);
    return;
  }
  int x0 = 1 << 30, y0 = 1 << 30, x1 = -(1 << 30), y1 = -(1 << 30);
  for (const auto& kv : voxels_) {
    const int x = keyX(kv.first), y = keyY(kv.first);
    x0 = std::min(x0, x); x1 = std::max(x1, x);
    y0 = std::min(y0, y); y1 = std::max(y1, y);
  }
  gx0_ = x0;
  gy0_ = y0;
  gw_ = x1 - x0 + 1;
  gh_ = y1 - y0 + 1;
  const size_t cells = static_cast<size_t>(gw_) * gh_;
  start_.assign(cells + 1, 0);
  for (const auto& kv : voxels_) {
    const size_t c = static_cast<size_t>(keyY(kv.first) - y0) * gw_ + (keyX(kv.first) - x0);
    start_[c + 1] = static_cast<int>(kv.second.size());
  }
  for (size_t c = 0; c < cells; ++c) start_[c + 1] += start_[c];
  flat_.resize(n_points_);
  for (const auto& kv : voxels_) {
    const size_t c = static_cast<size_t>(keyY(kv.first) - y0) * gw_ + (keyX(kv.first) - x0);
    std::copy(kv.second.begin(), kv.second.end(), flat_.begin() + start_[c]);
  }
}

bool LocalMap::nearest(const Vec2& q, double max_dist, Vec2* out, uint64_t* id) const {
  ensureIndex();
  const int range = std::min(3, std::max(1, static_cast<int>(std::ceil(max_dist * inv_))));
  const int cx = cellOf(q.x), cy = cellOf(q.y);
  double best = max_dist * max_dist;
  int best_i = -1;
  for (int dy = -range; dy <= range; ++dy) {
    for (int dx = -range; dx <= range; ++dx) {
      int b, e;
      if (!cellRange(cx + dx, cy + dy, &b, &e)) continue;
      for (int i = b; i < e; ++i) {
        const double d2 = (flat_[i] - q).squaredNorm();
        if (d2 < best) {
          best = d2;
          best_i = i;
        }
      }
    }
  }
  if (best_i < 0) return false;
  *out = flat_[best_i];
  *id = static_cast<uint64_t>(best_i);
  return true;
}

bool LocalMap::lineNormal(const Vec2& q, double radius, int min_points, double eps_line, Vec2* n) const {
  std::vector<Vec2> nb;
  collect(q, radius, &nb);
  if (static_cast<int>(nb.size()) < min_points) {
    // Sparse surface (far or grazing): fall back to a wider neighbourhood
    // with at least two points so that it still yields a point-to-line residual.
    nb.clear();
    collect(q, 3.0 * radius, &nb);
    if (nb.size() < 2) return false;
  }
  Vec2 mean;
  for (const Vec2& p : nb) mean += p;
  mean = mean * (1.0 / nb.size());
  double sxx = 0, sxy = 0, syy = 0;
  for (const Vec2& p : nb) {
    const Vec2 d = p - mean;
    sxx += d.x * d.x; sxy += d.x * d.y; syy += d.y * d.y;
  }
  double l0, l1;
  eigenSymmetric2(sxx, sxy, syy, &l0, &l1, n);
  return l1 > 0.0 && l0 / l1 < eps_line;
}

void LocalMap::collect(const Vec2& c, double radius, std::vector<Vec2>* out) const {
  ensureIndex();
  const int range = static_cast<int>(std::ceil(radius * inv_));
  const int cx = cellOf(c.x), cy = cellOf(c.y);
  const double r2 = radius * radius;
  const int x_lo = std::max(cx - range, gx0_), x_hi = std::min(cx + range, gx0_ + gw_ - 1);
  const int y_lo = std::max(cy - range, gy0_), y_hi = std::min(cy + range, gy0_ + gh_ - 1);
  for (int y = y_lo; y <= y_hi; ++y)
    for (int x = x_lo; x <= x_hi; ++x) {
      int b, e;
      if (!cellRange(x, y, &b, &e)) continue;
      for (int i = b; i < e; ++i)
        if ((flat_[i] - c).squaredNorm() <= r2) out->push_back(flat_[i]);
    }
}

std::vector<Vec2> LocalMap::points() const {
  std::vector<Vec2> out;
  out.reserve(n_points_);
  for (const auto& kv : voxels_) out.insert(out.end(), kv.second.begin(), kv.second.end());
  return out;
}

}  // namespace hyflo
