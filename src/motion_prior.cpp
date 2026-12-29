#include "hyflo/motion_prior.hpp"

#include <cmath>

namespace hyflo {

bool MotionPrior::averageWheel(double t0, double t1, WheelSample* out) const {
  WheelSample acc;
  int n = 0;
  const WheelSample* latest = nullptr;
  for (const WheelSample& s : wheel_) {
    if (s.t > t0 && s.t <= t1) {
      acc.vx += s.vx; acc.vy += s.vy; acc.wz += s.wz;
      ++n;
    }
    if (s.t <= t1) latest = &s;
  }
  if (n > 0) {
    out->vx = acc.vx / n; out->vy = acc.vy / n; out->wz = acc.wz / n;
    out->t = t1;
    return true;
  }
  if (latest && t1 - latest->t <= p_.sample_max_age) {
    *out = *latest;
    return true;
  }
  return false;
}

bool MotionPrior::averageImu(double t0, double t1, double* wz) const {
  double acc = 0.0;
  int n = 0;
  const ImuSample* latest = nullptr;
  for (const ImuSample& s : imu_) {
    if (s.t > t0 && s.t <= t1) { acc += s.wz; ++n; }
    if (s.t <= t1) latest = &s;
  }
  if (n > 0) { *wz = acc / n; return true; }
  if (latest && t1 - latest->t <= p_.sample_max_age) { *wz = latest->wz; return true; }
  return false;
}

namespace {

// Replaces component i of (xi, S) by an independent measurement (value, var).
void setComponent(Vec3* xi, Mat3* S, int i, double value, double var) {
  (*xi)[i] = value;
  for (int k = 0; k < 3; ++k) { (*S)(i, k) = 0.0; (*S)(k, i) = 0.0; }
  (*S)(i, i) = var;
}

}  // namespace

PriorResult MotionPrior::predict(double t_prev, double t_cur, const Vec3& last_twist,
                                 const Mat3& last_cov) const {
  PriorResult r;
  const double dt = t_cur - t_prev;

  // 6.2 constant velocity
  Vec3 xi = last_twist;
  Mat3 S = last_cov + Mat3::diag(p_.q_acc[0], p_.q_acc[1], p_.q_acc[2]) * dt;

  // 6.1 / 6.3 wheel odometry
  WheelSample w;
  r.has_wheel = averageWheel(t_prev, t_cur, &w);
  double w_rate = 0.0, w_var = 0.0;
  if (r.has_wheel) {
    const double v = std::hypot(w.vx, w.vy);
    const double sv = p_.a_v * v + p_.b_v;
    const double sw = p_.a_w * std::fabs(w.wz) + p_.b_w;
    setComponent(&xi, &S, 0, w.vx, sv * sv);
    setComponent(&xi, &S, 1, w.vy, sv * sv);
    w_rate = w.wz;
    w_var = sw * sw;
    setComponent(&xi, &S, 2, w_rate, w_var);
  }

  // Gyro, information-weighted with the wheel rate when both exist.
  double g;
  r.has_imu = averageImu(t_prev, t_cur, &g);
  if (r.has_imu) {
    const double g_rate = g - bias_;
    const double g_var = p_.sigma_gyro * p_.sigma_gyro;
    if (r.has_wheel) {
      const double info = 1.0 / w_var + 1.0 / g_var;
      setComponent(&xi, &S, 2, (w_rate / w_var + g_rate / g_var) / info, 1.0 / info);
    } else {
      setComponent(&xi, &S, 2, g_rate, g_var);
    }
  }

  // 6.5 soft non-holonomic constraint v_y = 0
  if (p_.robot_model == RobotModel::DIFFERENTIAL) {
    Mat3 info;
    if (inverse(S, &info)) {
      const Vec3 eta = info * xi;
      info(1, 1) += 1.0 / (p_.sigma_vy * p_.sigma_vy);
      Mat3 cov;
      if (inverse(info, &cov)) {
        xi = cov * eta;
        S = cov;
      }
    }
  }

  r.twist = xi;
  r.twist_cov = S;
  r.delta = SE2::exp(xi * dt);
  r.delta_cov = S * (dt * dt);
  return r;
}

void MotionPrior::updateBias(double t_prev, double t_cur, double omega_est, bool estimate_ok) {
  double g;
  if (!averageImu(t_prev, t_cur, &g)) return;
  WheelSample w;
  if (averageWheel(t_prev, t_cur, &w)) {
    const bool still = std::hypot(w.vx, w.vy) < 0.01 && std::fabs(w.wz) < 0.01;
    if (still) {
      if (still_since_ < 0.0) still_since_ = t_prev;
      if (t_cur - still_since_ >= p_.t_still) bias_ = 0.95 * bias_ + 0.05 * g;
      return;
    }
    still_since_ = -1.0;
  }
  // While moving, track the bias against HyFLO's own well-constrained rate
  // (spec 6.4 does this only without wheels; see docs/spec_deviations.md).
  if (estimate_ok) bias_ += 0.01 * (g - omega_est - bias_);
}

void MotionPrior::prune(double t_now) {
  const double t_old = t_now - p_.t_buffer;
  while (wheel_.size() > 1 && wheel_.front().t < t_old) wheel_.pop_front();
  while (imu_.size() > 1 && imu_.front().t < t_old) imu_.pop_front();
}

void MotionPrior::reset() {
  wheel_.clear();
  imu_.clear();
  bias_ = 0.0;
  still_since_ = -1.0;
}

}  // namespace hyflo
