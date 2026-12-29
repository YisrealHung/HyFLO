#pragma once

#include <limits>
#include <random>

#include "simulator.hpp"

namespace hyflo_test {

// A scan taken instantaneously (no motion distortion) from body pose T.
inline hyflo::LaserScan instantScan(const hyflo::sim::World& w, const hyflo::SE2& T, const hyflo::SE2& T_BL,
                                    const hyflo::sim::LidarModel& m, double t, double sigma,
                                    std::mt19937* rng) {
  std::normal_distribution<double> g(0.0, 1.0);
  hyflo::LaserScan s;
  s.t_start = s.t_end = t;
  const bool full = m.fov >= 2.0 * hyflo::kPi - 1e-9;
  s.angle_min = m.angle_min;
  s.angle_increment = full ? m.fov / m.beams : m.fov / (m.beams - 1);
  s.ranges.resize(m.beams);
  const hyflo::SE2 L = T * T_BL;
  for (int i = 0; i < m.beams; ++i) {
    const double r = w.raycast(L.translation(), L.theta + s.angle_min + i * s.angle_increment, t, m.r_max);
    s.ranges[i] = std::isfinite(r) && r >= m.r_min ? static_cast<float>(r + sigma * g(*rng))
                                                   : std::numeric_limits<float>::quiet_NaN();
  }
  return s;
}

}  // namespace hyflo_test
