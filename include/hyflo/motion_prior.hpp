// M2: motion prior from constant velocity, wheel odometry and gyro (spec section 6).
#pragma once

#include <cmath>
#include <deque>

#include "hyflo/params.hpp"
#include "hyflo/types.hpp"

namespace hyflo {

struct PriorResult {
  Vec3 twist;      // body-frame twist over the interval
  Mat3 twist_cov;
  SE2 delta;       // exp(twist * dt)
  Mat3 delta_cov;  // dt^2 * twist_cov
  bool has_wheel = false;
  bool has_imu = false;
  bool aided() const { return has_wheel || has_imu; }
  // Scales the variance of axis i by f[i] (cross terms by sqrt(f_i f_j)).
  void inflate(const Vec3& f) {
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) {
        const double k = std::sqrt(f[i] * f[j]);
        twist_cov(i, j) *= k;
        delta_cov(i, j) *= k;
      }
  }
};

class MotionPrior {
 public:
  explicit MotionPrior(const Params& p) : p_(p) {}

  void addWheel(const WheelSample& s) { wheel_.push_back(s); }
  void addImu(const ImuSample& s) { imu_.push_back(s); }

  // Predicts the motion over (t_prev, t_cur]. last_twist / last_cov are the
  // previous estimate, used by the constant-velocity model.
  PriorResult predict(double t_prev, double t_cur, const Vec3& last_twist, const Mat3& last_cov) const;

  // 6.4 gyro bias; omega_est is HyFLO's own rate estimate for the interval.
  void updateBias(double t_prev, double t_cur, double omega_est, bool estimate_ok);

  void prune(double t_now);
  void reset();
  double gyroBias() const { return bias_; }

 private:
  bool averageWheel(double t0, double t1, WheelSample* out) const;
  bool averageImu(double t0, double t1, double* wz) const;

  Params p_;
  std::deque<WheelSample> wheel_;
  std::deque<ImuSample> imu_;
  double bias_ = 0.0;
  double still_since_ = -1.0;
};

}  // namespace hyflo
