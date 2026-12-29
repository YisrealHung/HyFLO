// Sensor inputs and odometry outputs (spec section 11).
#pragma once

#include <cstdint>
#include <vector>

#include "hyflo/math.hpp"
#include "hyflo/se2.hpp"

namespace hyflo {

// One ordered planar scan. Beam i has angle angle_min + i * angle_increment.
struct LaserScan {
  double t_start = 0.0;  // time of beam 0 [s]
  double t_end = 0.0;    // time of the last beam [s]; the scan's reference time
  double angle_min = 0.0;
  double angle_increment = 0.0;
  std::vector<float> ranges;       // [m]; non-finite or out-of-range means no return
  std::vector<double> beam_times;  // optional per-beam stamps; empty = interpolate
};

// Wheel odometry twist in the body frame.
struct WheelSample {
  double t = 0.0;
  double vx = 0.0, vy = 0.0, wz = 0.0;
};

// Gyroscope z-axis rate in the body frame.
struct ImuSample {
  double t = 0.0;
  double wz = 0.0;
};

enum class Status : uint8_t {
  INITIALIZING,
  OK,
  DEGENERATE_AIDED,
  DEGENERATE,
  FLOW_ONLY,
  PRIOR_ONLY,
  RESET,
};

const char* toString(Status s);

struct Diagnostics {
  double valid_ratio = 0.0;     // M1: valid beams / all beams
  bool flow_ran = false;        // M3 executed and converged
  double flow_inlier_ratio = 0.0;
  int flow_points = 0;
  bool icp_ran = false;
  double icp_inlier_ratio = 0.0;
  int icp_correspondences = 0;
  double icp_rms = 0.0;
  int icp_iterations = 0;
  double tau = 0.0;             // adaptive correspondence threshold used [m]
  double min_eigen = 0.0;       // M5 normalized smallest eigenvalue
  bool flow_icp_inconsistent = false;
  bool prior_inconsistent = false;
  double prior_weight_min = 1.0; // M4: smallest robust weight of the motion prior (1 = fully trusted)
  double prior_inflation_max = 1.0; // M2: largest adaptive variance inflation of the motion prior
  bool csm_used = false;
  size_t map_points = 0;
  double t_m1_ms = 0, t_m3_ms = 0, t_m4_ms = 0, t_total_ms = 0;
};

struct OdometryOutput {
  double stamp = 0.0;          // scan end time
  SE2 pose;                    // T_k, body in the odometry frame
  Mat3 pose_cov;               // right-perturbation covariance of T_k
  SE2 delta;                   // T_{k-1}^-1 T_k
  Mat3 delta_cov;
  Vec3 twist;                  // body-frame velocity estimate
  Mat3 twist_cov;
  Status status = Status::INITIALIZING;
  bool degenerate = false;
  Vec3 degenerate_direction;   // unit direction in (x, y, L*theta) space
  Diagnostics diag;
};

}  // namespace hyflo
