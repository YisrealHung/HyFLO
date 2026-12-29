// 2D voxel-hash local map in the odometry frame (spec 8.1).
//
// Storage is a voxel hash; queries go through a dense cell index (CSR layout)
// that is rebuilt lazily after the map changes, i.e. about once per scan.
#pragma once

#include <cstdint>
#include <unordered_map>
#include <vector>

#include "hyflo/math.hpp"

namespace hyflo {

class LocalMap {
 public:
  LocalMap(double voxel, int max_points_per_voxel);

  // Adds points; voxels that already hold max_points_per_voxel ignore new ones.
  void insert(const std::vector<Vec2>& pts);
  void removeFar(const Vec2& center, double radius);
  void clear();

  size_t numPoints() const { return n_points_; }
  double voxelSize() const { return voxel_; }

  // Closest map point within max_dist. *id identifies it until the next change.
  bool nearest(const Vec2& q, double max_dist, Vec2* out, uint64_t* id) const;

  // Line normal from the map points within `radius` of q (spec 8.4 step 3).
  bool lineNormal(const Vec2& q, double radius, int min_points, double eps_line, Vec2* n) const;

  // Appends all map points within `radius` of c.
  void collect(const Vec2& c, double radius, std::vector<Vec2>* out) const;

  std::vector<Vec2> points() const;

 private:
  int cellOf(double v) const { return static_cast<int>(std::floor(v * inv_)); }
  void ensureIndex() const;
  // Range [begin, end) of flat_ for cell (cx, cy); empty when outside the index.
  bool cellRange(int cx, int cy, int* begin, int* end) const {
    const int x = cx - gx0_, y = cy - gy0_;
    if (x < 0 || y < 0 || x >= gw_ || y >= gh_) return false;
    const int c = y * gw_ + x;
    *begin = start_[c];
    *end = start_[c + 1];
    return *end > *begin;
  }

  double voxel_;
  double inv_;
  int max_points_;
  size_t n_points_ = 0;
  std::unordered_map<uint64_t, std::vector<Vec2>> voxels_;

  mutable bool dirty_ = true;
  mutable int gx0_ = 0, gy0_ = 0, gw_ = 0, gh_ = 0;
  mutable std::vector<int> start_;
  mutable std::vector<Vec2> flat_;
};

}  // namespace hyflo
