#include "hyflo/odometry.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "hyflo/degeneracy.hpp"
#include "hyflo/range_flow.hpp"
#include "hyflo/registration.hpp"

namespace hyflo {

const char* toString(Status s) {
  switch (s) {
    case Status::INITIALIZING: return "INITIALIZING";
    case Status::OK: return "OK";
    case Status::DEGENERATE_AIDED: return "DEGENERATE_AIDED";
    case Status::DEGENERATE: return "DEGENERATE";
    case Status::FLOW_ONLY: return "FLOW_ONLY";
    case Status::PRIOR_ONLY: return "PRIOR_ONLY";
    case Status::RESET: return "RESET";
  }
  return "UNKNOWN";
}

namespace {

using Clock = std::chrono::steady_clock;

double msSince(Clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

std::vector<Vec2> transformPoints(const SE2& T, const std::vector<Vec2>& pts) {
  std::vector<Vec2> out;
  out.reserve(pts.size());
  for (const Vec2& p : pts) out.push_back(T * p);
  return out;
}

// Squared Mahalanobis distance of e under covariance S (infinite if singular).
double mahalanobis2(const Vec3& e, const Mat3& S) {
  Mat3 Si;
  if (!inverse(S, &Si)) return 1e300;
  return e.dot(Si * e);
}

bool healthy(const RegistrationResult& r, const Params& p) {
  return r.ran && r.inlier_ratio >= p.r_inlier_min && r.n_corr >= p.n_corr_min && r.rms <= p.rms_max;
}

}  // namespace

Odometry::Odometry(const Params& p) : p_(p), prior_(p), map_(p.v_map, p.n_max) { reset(); }

void Odometry::reset() {
  map_.clear();
  prior_.reset();
  initialized_ = false;
  t_prev_ = 0.0;
  pose_ = SE2();
  pose_cov_ = Mat3::zero();
  twist_ = Vec3();
  twist_cov_ = Mat3::diag(0.25, 0.25, 0.25);
  prev_image_ = RangeImage();
  fail_count_ = 0;
  deg_counter_ = 0;
  insertions_ = 0;
  delta_sum_sq_ = 0.0;
  delta_count_ = 0;
  innov_mean_ = Vec3();
  prior_infl_ = Vec3(1.0, 1.0, 1.0);
}

double Odometry::currentTau() const {
  if (delta_count_ == 0) return p_.tau0;
  return std::max(p_.tau_min, 3.0 * std::sqrt(delta_sum_sq_ / delta_count_));
}

Mat3 Odometry::flowCovariance(const Mat3& H_L, double scale) const {
  Mat3 cov_L;
  if (!inverse(H_L, &cov_L)) return Mat3::diag(1.0, 1.0, 1.0);
  const double s2 = scale * scale / (p_.sigma_r * p_.sigma_r);
  cov_L = cov_L * (p_.gamma_fb * std::max(1.0, s2));
  return transformCovariance(p_.T_BL.adjoint(), cov_L);
}

// A persistent prior error (wheel yaw bias, scale slip) is correlated in time, so
// the white per-scan noise model lets its information accumulate and drag the
// estimate even when every single innovation looks plausible. Track the signed
// innovation per axis with a time-based EMA; when its mean is significant
// (|mean| > c * its standard deviation under consistency), inflate that axis'
// prior variance by the squared excess for the following scans.
void Odometry::adaptPrior(const Vec3& z, double dt) {
  if (p_.prior_adapt_tau <= 0.0) return;
  const double a = 1.0 - std::exp(-dt / p_.prior_adapt_tau);
  const double sd = std::sqrt(a / (2.0 - a));
  for (int i = 0; i < 3; ++i) {
    innov_mean_[i] += a * (z[i] - innov_mean_[i]);
    const double r = std::fabs(innov_mean_[i]) / (p_.prior_adapt_c * sd);
    prior_infl_[i] = r > 1.0 ? std::min(1e4, r * r) : 1.0;
  }
}

bool Odometry::processScan(const LaserScan& scan, OdometryOutput* out) {
  const Clock::time_point t_begin = Clock::now();
  if (scan.ranges.empty()) { ++dropped_; return false; }
  const double t = scan.t_end;
  OdometryOutput o;
  o.stamp = t;

  if (!initialized_) {
    Clock::time_point t1 = Clock::now();
    last_ = preprocess(scan, Vec3(), false, p_);
    o.diag.t_m1_ms = msSince(t1);
    map_.insert(transformPoints(pose_, last_.subset));
    insertions_ = 1;
    prev_image_ = last_.image;
    t_prev_ = t;
    initialized_ = true;
    o.pose = pose_;
    o.pose_cov = pose_cov_;
    o.delta_cov = Mat3::zero();
    o.twist_cov = twist_cov_;
    o.status = Status::INITIALIZING;
    o.diag.valid_ratio = last_.valid_ratio;
    o.diag.map_points = map_.numPoints();
    o.diag.tau = currentTau();
    o.diag.t_total_ms = msSince(t_begin);
    *out = o;
    return true;
  }

  const double dt = t - t_prev_;
  if (dt <= 1e-6) { ++dropped_; return false; }

  // M2
  prior_.prune(t);
  PriorResult pr = prior_.predict(t_prev_, t, twist_, twist_cov_);
  // Variance of the un-inflated prior: reference of the consistency tests.
  const Vec3 prior_var_ref(pr.delta_cov(0, 0), pr.delta_cov(1, 1), pr.delta_cov(2, 2));
  if (pr.aided()) pr.inflate(prior_infl_);
  Mat3 prior_info;
  if (!inverse(pr.delta_cov, &prior_info)) prior_info = Mat3::zero();

  // M1
  Clock::time_point tm = Clock::now();
  PreprocessedScan pre = preprocess(scan, pr.twist, true, p_);
  o.diag.t_m1_ms = msSince(tm);
  o.diag.valid_ratio = pre.valid_ratio;
  const double L = std::max(pre.median_range, 0.5);
  const bool map_ready = static_cast<int>(map_.numPoints()) >= p_.n_init;

  // M3
  tm = Clock::now();
  const SE2 Tbl = p_.T_BL, Tbl_inv = p_.T_BL.inverse();
  FlowResult flow;
  SE2 delta_m3 = pr.delta;
  if (p_.enable_flow) {
    const Mat3 ad_inv = Tbl_inv.adjoint();
    Mat3 info_L;
    if (!inverse(transformCovariance(ad_inv, pr.delta_cov), &info_L)) info_L = Mat3::zero();
    if (p_.flow_model_to_frame && map_ready) {
      // 7.6: register against the local map rendered at the predicted lidar pose.
      const SE2 T_pred_L = pose_ * pr.delta * Tbl;
      std::vector<Vec2> pts;
      map_.collect(T_pred_L.translation(), p_.r_max, &pts);
      const SE2 to_lidar = T_pred_L.inverse();
      for (Vec2& q : pts) q = to_lidar * q;
      RangeImage model = splatPoints(pts, pre.image);
      markEdges(&model, p_.d_edge, p_.k_edge);
      flow = estimateRangeFlow(model, pre.image, SE2(), SE2(), info_L, L, p_);
      delta_m3 = pose_.inverse() * (T_pred_L * flow.delta * Tbl_inv);
    } else {
      const SE2 prior_L = Tbl_inv * pr.delta * Tbl;
      flow = estimateRangeFlow(prev_image_, pre.image, prior_L, prior_L, info_L, L, p_);
      delta_m3 = Tbl * flow.delta * Tbl_inv;
    }
  }
  const bool flow_ok = flow.ran && flow.inlier_ratio >= p_.r_inlier_min;
  o.diag.flow_ran = flow.ran;
  o.diag.flow_inlier_ratio = flow.inlier_ratio;
  o.diag.flow_points = flow.used;
  o.diag.t_m3_ms = msSince(tm);

  // M4
  tm = Clock::now();
  const double tau = currentTau();
  o.diag.tau = tau;
  RegistrationResult reg;
  bool icp_ok = false;
  if (p_.enable_icp && map_ready) {
    RegistrationInput in;
    in.subset = &pre.subset;
    in.init = pose_ * (flow_ok ? delta_m3 : pr.delta);
    in.prev_pose = pose_;
    in.prior_delta = pr.delta;
    in.prior_info = prior_info;
    in.prior_var_ref = prior_var_ref;
    in.robust_axes = pr.has_wheel ? Vec3(1.0, 1.0, 1.0) : pr.has_imu ? Vec3(0.0, 0.0, 1.0) : Vec3();
    in.kinematic = p_.robot_model == RobotModel::DIFFERENTIAL;
    in.tau = tau;
    in.L = L;
    reg = registerToMap(map_, in, p_);
    icp_ok = healthy(reg, p_);
    if (!icp_ok && p_.csm_enable) {
      SE2 best;
      double score = 0.0;
      if (correlativeSearch(map_, pre.subset, pose_ * pr.delta, p_, &best, &score) &&
          score >= p_.csm_min_score) {
        in.init = best;
        const RegistrationResult reg2 = registerToMap(map_, in, p_);
        if (healthy(reg2, p_)) {
          reg = reg2;
          icp_ok = true;
          o.diag.csm_used = true;
        }
      }
    }
  }
  o.diag.prior_inflation_max = std::max(prior_infl_[0], std::max(prior_infl_[1], prior_infl_[2]));
  o.diag.prior_weight_min = std::min(reg.prior_weight[0], std::min(reg.prior_weight[1], reg.prior_weight[2]));
  if (pr.aided() && icp_ok) adaptPrior(reg.innovation_z, dt);
  o.diag.icp_ran = reg.ran;
  o.diag.icp_inlier_ratio = reg.inlier_ratio;
  o.diag.icp_correspondences = reg.n_corr;
  o.diag.icp_rms = reg.rms;
  o.diag.icp_iterations = reg.iterations;
  o.diag.t_m4_ms = msSince(tm);

  // M5 / M6: choose the estimate and its covariance.
  Status st;
  SE2 delta;
  Mat3 dcov;
  const Mat3 flow_cov = flow.ran ? flowCovariance(flow.H, flow.scale) : Mat3::zero();
  if (!p_.enable_icp) {
    st = flow_ok ? Status::OK : Status::PRIOR_ONLY;  // flow-only ablation
    delta = flow_ok ? delta_m3 : pr.delta;
    dcov = flow_ok ? flow_cov : pr.delta_cov;
  } else if (!map_ready) {
    st = Status::INITIALIZING;
    delta = flow_ok ? delta_m3 : pr.delta;
    dcov = flow_ok ? flow_cov : pr.delta_cov;
  } else if (icp_ok) {
    delta = pose_.inverse() * reg.pose;
    Mat3 Hinv;
    if (!inverse(reg.H, &Hinv)) Hinv = pr.delta_cov;
    // A young map is a single noisy scan whose errors the Hessian does not model:
    // inflate until young_map_frames insertions have accumulated.
    const double young = std::max(0.0, 1.0 - static_cast<double>(insertions_) / p_.young_map_frames);
    dcov = Hinv * (p_.gamma_cov * std::max(1.0, reg.chi2_red) * (1.0 + (p_.young_map_gain - 1.0) * young));
    const DegeneracyResult deg =
        analyzeDegeneracy(reg.H_data, reg.n_corr, L, p_.sigma_icp, p_.lambda_deg);
    o.diag.min_eigen = deg.min_eigen;
    if (deg.degenerate) {
      o.degenerate = true;
      o.degenerate_direction = deg.direction;
      if (pr.aided()) {
        st = Status::DEGENERATE_AIDED;
      } else {
        st = Status::DEGENERATE;
        dcov = inflateAlong(dcov, deg.direction, L, p_.gamma_deg);
      }
    } else {
      st = Status::OK;
    }
  } else if (flow_ok) {
    st = Status::FLOW_ONLY;
    delta = delta_m3;
    dcov = flow_cov;
  } else {
    st = Status::PRIOR_ONLY;
    delta = pr.delta;
    dcov = pr.delta_cov;
  }

  if (flow_ok && icp_ok) {
    const Vec3 e = (delta_m3.inverse() * delta).log();
    o.diag.flow_icp_inconsistent = mahalanobis2(e, dcov + flow_cov) > p_.chi2_3dof;
  }
  if (pr.aided() && icp_ok) {
    const Vec3 e = (pr.delta.inverse() * delta).log();
    o.diag.prior_inconsistent = mahalanobis2(e, dcov + pr.delta_cov) > p_.chi2_3dof;
  }

  const bool failed = p_.enable_icp && (st == Status::FLOW_ONLY || st == Status::PRIOR_ONLY);
  fail_count_ = failed ? fail_count_ + 1 : 0;
  if (fail_count_ > p_.n_reset) {
    st = Status::RESET;
    map_.clear();
    fail_count_ = 0;
  }

  // Pose and covariance propagation (9.3).
  pose_ = pose_ * delta;
  const Mat3 A = delta.inverse().adjoint();
  pose_cov_ = transformCovariance(A, pose_cov_) + dcov;
  twist_ = delta.log() * (1.0 / dt);
  twist_cov_ = dcov * (1.0 / (dt * dt));

  // M7 map update (10.4).
  bool insert = false;
  switch (st) {
    case Status::INITIALIZING:
    case Status::OK:
    case Status::DEGENERATE_AIDED:
    case Status::RESET:
      insert = true;
      break;
    case Status::DEGENERATE:
      insert = (++deg_counter_ % std::max(1, p_.n_deg_skip)) == 0;
      break;
    default:
      break;
  }
  if (st == Status::RESET) insertions_ = 0;
  if (insert && p_.enable_icp) {
    map_.insert(transformPoints(pose_, pre.subset));
    ++insertions_;
  }
  map_.removeFar(pose_.translation(), p_.r_map);

  if (st == Status::OK) {  // 8.3 adaptive threshold history
    const SE2 err = pr.delta.inverse() * delta;
    const double r_eff = std::min(p_.r_max, p_.r_map);
    const double dk = err.translation().norm() + 2.0 * r_eff * std::fabs(std::sin(0.5 * err.theta));
    if (dk > p_.delta_min) {
      delta_sum_sq_ += dk * dk;
      ++delta_count_;
    }
  }
  prior_.updateBias(t_prev_, t, twist_[2], st == Status::OK);

  prev_image_ = pre.image;
  last_ = std::move(pre);
  t_prev_ = t;

  o.pose = pose_;
  o.pose_cov = pose_cov_;
  o.delta = delta;
  o.delta_cov = dcov;
  o.twist = twist_;
  o.twist_cov = twist_cov_;
  o.status = st;
  o.diag.map_points = map_.numPoints();
  o.diag.t_total_ms = msSince(t_begin);
  *out = o;
  return true;
}

}  // namespace hyflo
