// HyFLO pipeline: M2 -> M1 -> M3 -> M4 -> M5 -> M6 -> M7 (spec section 4).
// Single-threaded; call processScan once per scan, in time order.
#pragma once

#include "hyflo/local_map.hpp"
#include "hyflo/motion_prior.hpp"
#include "hyflo/params.hpp"
#include "hyflo/preprocess.hpp"
#include "hyflo/types.hpp"

namespace hyflo {

class Odometry {
 public:
  explicit Odometry(const Params& p);

  void addWheel(const WheelSample& s) { prior_.addWheel(s); }
  void addImu(const ImuSample& s) { prior_.addImu(s); }

  // Returns false (and leaves *out untouched) for out-of-order or empty scans.
  bool processScan(const LaserScan& scan, OdometryOutput* out);

  // Clears the map and history and returns to INITIALIZING (spec 11.2).
  void reset();

  const LocalMap& localMap() const { return map_; }
  const PreprocessedScan& lastScan() const { return last_; }
  const Params& params() const { return p_; }
  int droppedScans() const { return dropped_; }

 private:
  double currentTau() const;
  Mat3 flowCovariance(const Mat3& H_L, double scale) const;
  void adaptPrior(const Vec3& z, double dt);

  Params p_;
  MotionPrior prior_;
  LocalMap map_;
  PreprocessedScan last_;

  bool initialized_ = false;
  double t_prev_ = 0.0;
  SE2 pose_;
  Mat3 pose_cov_;
  Vec3 twist_;
  Mat3 twist_cov_;
  RangeImage prev_image_;
  int fail_count_ = 0;
  int deg_counter_ = 0;
  int insertions_ = 0;
  double delta_sum_sq_ = 0.0;
  int delta_count_ = 0;
  int dropped_ = 0;
  Vec3 innov_mean_;                  // EMA of the normalised prior innovation per axis
  Vec3 prior_infl_{1.0, 1.0, 1.0};   // adaptive variance inflation of the prior per axis
};

}  // namespace hyflo
