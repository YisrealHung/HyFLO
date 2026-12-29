// M4: scan-to-local-map registration (spec section 8) and the optional
// correlative re-initialization of spec 10.3.
#pragma once

#include <vector>

#include "hyflo/local_map.hpp"
#include "hyflo/params.hpp"

namespace hyflo {

struct RegistrationInput {
  const std::vector<Vec2>* subset = nullptr;  // S_k, body frame
  SE2 init;                                   // initial T_k
  SE2 prev_pose;                              // T_{k-1}
  SE2 prior_delta;                            // M2 prediction of T_{k-1}^-1 T_k
  Mat3 prior_info;                            // information of the prior (zero disables)
  Vec3 prior_var_ref;                         // marginal variance of the prior before adaptive inflation (zero: from prior_info)
  Vec3 robust_axes;                           // 1 on the axes measured by wheel / gyro (robust weighting applies), 0 on constant-velocity axes
  bool kinematic = false;                     // 8.6 arc constraint
  double tau = 0.5;                           // correspondence threshold [m]
  double L = 1.0;                             // median range [m], scale of the degeneracy test
};

struct RegistrationResult {
  bool ran = false;
  SE2 pose;
  Mat3 H;          // total information (data + prior + kinematic)
  Mat3 H_data;     // measurement part only (M5)
  int n_query = 0;
  int n_corr = 0;
  double inlier_ratio = 0.0;
  double rms = 0.0;       // unweighted residual RMS [m]
  double chi2_red = 0.0;  // weighted chi^2 per residual degree of freedom
  Vec3 prior_weight{1.0, 1.0, 1.0};  // final robust weights of the prior (x, y, theta)
  Vec3 innovation_z;                 // normalised (lidar-only - prior) innovation per axis, signed
  int iterations = 0;
};

RegistrationResult registerToMap(const LocalMap& map, const RegistrationInput& in, const Params& p);

// Exhaustive search around `center` (spec 10.3). Returns the best pose and its
// score in [0, 1] (mean lookup value of the subset).
bool correlativeSearch(const LocalMap& map, const std::vector<Vec2>& subset, const SE2& center,
                       const Params& p, SE2* best, double* score);

}  // namespace hyflo
