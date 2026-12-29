// M1: validity filtering, per-beam timing, deskew, range image (spec section 5).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include "hyflo/params.hpp"
#include "hyflo/types.hpp"

namespace hyflo {

// Ordered range image indexed by beam angle, in the lidar frame.
struct RangeImage {
  double angle_min = 0.0;
  double angle_inc = 0.0;
  bool full_circle = false;
  std::vector<double> r;
  std::vector<uint8_t> valid;
  std::vector<uint8_t> edge;

  void resize(int n, double amin, double inc);
  int size() const { return static_cast<int>(r.size()); }
  double angle(int i) const { return angle_min + i * angle_inc; }
  // Index of the bin holding angle a, or -1 when a is outside the field of view.
  int binOf(double a) const;
  // Continuous bin coordinate of angle a (bin i is centred at i); -1e9 when outside.
  double binCoord(double a) const;
  // Index i + d, wrapping on full-circle scans; -1 when outside.
  int neighbor(int i, int d) const;
  bool usable(int i) const { return i >= 0 && valid[i] && !edge[i]; }
};

// Marks both bins of every discontinuity |R(i+1)-R(i)| > d_edge + k_edge * min(R).
void markEdges(RangeImage* img, double d_edge, double k_edge);

// Projects lidar-frame points into the bins of `grid` (closest return wins).
RangeImage splatPoints(const std::vector<Vec2>& pts_lidar, const RangeImage& grid);

// True when two neighbouring ranges belong to the same surface (no discontinuity).
inline bool sameSurface(double r0, double r1, double d_edge, double k_edge) {
  return std::fabs(r1 - r0) <= d_edge + k_edge * std::min(r0, r1);
}

// Resamples an ordered polyline (lidar frame) onto the bins of `grid`: every
// bin whose ray crosses a segment pts[i]->pts[i+1] with connect_next[i] set
// receives the intersection range (closest wins); every point also fills its
// own nearest bin. Segments spanning more than max_bins bins are not drawn.
RangeImage renderPolyline(const std::vector<Vec2>& pts, const std::vector<uint8_t>& connect_next,
                          const RangeImage& grid, double max_bins = 8.0);

// Unit ray direction of every bin of `grid`.
std::vector<Vec2> binDirections(const RangeImage& grid);

// renderPolyline with precomputed point angles (atan2) and bin directions.
RangeImage renderPolylinePrepared(const std::vector<Vec2>& pts, const std::vector<double>& angles,
                                  const std::vector<uint8_t>& connect_next, const RangeImage& grid,
                                  const std::vector<Vec2>& bin_dirs, double max_bins);

// Hash key of a 2D voxel index.
inline uint64_t voxelKey(int ix, int iy) {
  return (static_cast<uint64_t>(static_cast<uint32_t>(ix)) << 32) | static_cast<uint32_t>(iy);
}

// Keeps the first point that falls in each voxel.
std::vector<Vec2> voxelDownsample(const std::vector<Vec2>& pts, double voxel);

struct PreprocessedScan {
  double stamp = 0.0;
  std::vector<Vec2> points;  // deskewed, body frame at stamp
  std::vector<Vec2> subset;  // registration subset S_k
  RangeImage image;          // deskewed, lidar frame at stamp
  double valid_ratio = 0.0;
  double median_range = 0.0;
};

// twist_pred is the body-frame twist assumed constant during the sweep.
PreprocessedScan preprocess(const LaserScan& scan, const Vec3& twist_pred, bool deskew,
                            const Params& p);

}  // namespace hyflo
