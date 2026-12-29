// Tunable parameters. Defaults follow spec section 12; entries marked
// "implementation" are additions documented in docs/spec_deviations.md.
#pragma once

#include <utility>
#include <vector>

#include "hyflo/se2.hpp"

namespace hyflo {

enum class RobotModel { DIFFERENTIAL, OMNI };

struct Params {
  // --- Sensor setup ---
  SE2 T_BL;  // lidar pose in the body frame

  // --- M1 preprocessing ---
  double r_min = 0.05;              // [m] (set from the sensor)
  double r_max = 30.0;              // [m] (set from the sensor)
  double d_iso = 0.3;               // [m] isolated-point threshold
  double d_edge = 0.05;             // [m] discontinuity absolute term
  double k_edge = 0.1;              // discontinuity relative term
  double v_reg = 0.05;              // [m] registration subset voxel
  std::vector<std::pair<double, double>> masked_angles;  // [rad] self-occlusion intervals

  // --- M2 motion prior ---
  RobotModel robot_model = RobotModel::DIFFERENTIAL;
  Vec3 q_acc{1.0, 1.0, 2.0};        // random-walk spectral density (m^2/s^3, rad^2/s^3)
  double a_v = 0.05, b_v = 0.01;    // wheel linear noise model
  double a_w = 0.05, b_w = 0.01;    // wheel angular noise model
  double sigma_vy = 0.01;           // [m/s] non-holonomic constraint
  double t_still = 0.5;             // [s] stationary time before gyro-bias update
  double sigma_gyro = 0.02;         // [rad/s] implementation: gyro rate noise
  double sample_max_age = 0.2;      // [s] implementation: max age of a held sensor sample
  double t_buffer = 1.0;            // [s] sensor buffer length

  // --- M3 range flow ---
  bool enable_flow = true;
  bool flow_model_to_frame = false; // spec 7.6 (milestone P4)
  int n_pyr = 4;
  int flow_max_iter = 5;
  double sigma_r = 0.01;            // [m] range noise (set from the sensor)
  double lambda_d = 0.01;           // [rad^2] linearization-error weight
  double cauchy_c = 2.3849;
  double s_min = 0.005;             // [m] residual scale floor (residual in metres, see deviations)
  int n_min_flow = 50;
  double flow_max_cond = 1e6;       // condition-number limit of the data Hessian
  double flow_max_diff = 0.5;       // [m] implementation: hard gate on |R_cur - R_warp|
  double flow_eps = 1e-5;           // implementation: per-level convergence

  // --- M4 local-map registration ---
  bool enable_icp = true;
  double v_map = 0.1;               // [m]
  int n_max = 5;                    // points per voxel (<= 64)
  double r_map = 20.0;              // [m]
  double tau0 = 0.5;                // [m]
  double tau_min = 0.05;            // [m] implementation: threshold floor
  double delta_min = 0.01;          // [m]
  double r_n = 0.15;                // [m] normal estimation radius
  int n_normal = 4;
  double eps_line = 0.1;
  double sigma_kin = 0.01;          // [m]
  double sigma_icp = 0.02;          // [m] implementation: residual std for information units
  double prior_dcs_phi = 2.0;       // implementation: DCS constant of the prior terms (<= 0: off)
  double prior_adapt_tau = 1.0;     // [s] implementation: time constant of the prior-bias test (<= 0: off)
  double prior_adapt_c = 3.0;       // implementation: significance (std devs) of the mean innovation
  int n_icp = 10;
  double eps_icp = 1e-4;

  // --- M5 degeneracy & covariance ---
  double lambda_deg = 0.02;
  double gamma_cov = 4.0;
  double gamma_deg = 100.0;
  int young_map_frames = 10;        // implementation: map insertions until full confidence
  double young_map_gain = 5.0;      // implementation: covariance gain on a one-scan map

  // --- M6 health & fallback ---
  double r_inlier_min = 0.3;
  int n_corr_min = 30;
  double rms_max = 0.1;             // [m]
  double gamma_fb = 4.0;
  int n_reset = 10;
  int n_init = 100;
  double chi2_3dof = 16.27;         // chi^2_3(0.999)
  bool csm_enable = false;          // spec 10.3 (milestone P4)
  double csm_dxy = 0.3;             // [m]
  double csm_dtheta = 10.0 * kPi / 180.0;
  double csm_min_score = 0.6;       // implementation: acceptance score in [0,1]

  // --- M7 map update ---
  int n_deg_skip = 5;
};

}  // namespace hyflo
