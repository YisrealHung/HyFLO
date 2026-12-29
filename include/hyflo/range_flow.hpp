// M3: dense range-flow coarse registration (spec section 7).
#pragma once

#include "hyflo/params.hpp"
#include "hyflo/preprocess.hpp"

namespace hyflo {

struct FlowResult {
  bool ran = false;       // finest level converged with a well-conditioned Hessian
  SE2 delta;              // pose of the current lidar frame in the reference lidar frame
  Mat3 H;                 // data + prior information at the final estimate
  Mat3 H_data;            // data part only
  double inlier_ratio = 0.0;
  double scale = 0.0;     // robust residual scale s [m]
  int used = 0;           // constraints at the finest level
  int iterations = 0;
};

// Halves the angular resolution (spec 7.2 step 1).
RangeImage downsampleImage(const RangeImage& img);

// Registers `cur` against `ref` (both lidar-frame range images). `init` and
// `prior` are reference-to-current lidar motions; prior_info is the prior's
// information matrix (zero disables it). length_scale (L) only enters the
// conditioning test.
FlowResult estimateRangeFlow(const RangeImage& ref, const RangeImage& cur, const SE2& init,
                             const SE2& prior, const Mat3& prior_info, double length_scale,
                             const Params& p);

}  // namespace hyflo
