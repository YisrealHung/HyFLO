// Spec 13.1 synthetic tests: M3 sign conventions, deskew, degeneracy, covariance.
#include <cstdio>
#include <random>

#include "hyflo/odometry.hpp"
#include "hyflo/range_flow.hpp"
#include "metrics.hpp"
#include "simulator.hpp"
#include "test_framework.hpp"
#include "test_helpers.hpp"

using namespace hyflo;
using namespace hyflo::sim;

namespace {

Params paramsFor(const LidarModel& m, const SE2& T_BL) {
  Params p;
  p.r_min = m.r_min;
  p.r_max = m.r_max;
  p.sigma_r = std::max(m.sigma, 0.005);
  p.T_BL = T_BL;
  return p;
}

}  // namespace

HYFLO_TEST(range_flow_recovers_known_motion) {
  const World w = makeOffice();
  const LidarModel m = rplidarLike();
  const Params p = paramsFor(m, SE2());
  std::mt19937 rng(1);
  const SE2 A(4.0, 3.0, 0.2);
  const SE2 motions[] = {SE2(0.05, 0.0, 0.0), SE2(0.0, 0.03, 0.0), SE2(0.0, 0.0, 0.03),
                         SE2(0.05, 0.02, 0.03), SE2(-0.04, 0.01, -0.05)};
  for (const SE2& d : motions) {
    const PreprocessedScan s0 = preprocess(hyflo_test::instantScan(w, A, SE2(), m, 0.0, 0.005, &rng), Vec3(), false, p);
    const PreprocessedScan s1 = preprocess(hyflo_test::instantScan(w, A * d, SE2(), m, 0.1, 0.005, &rng), Vec3(), false, p);
    const FlowResult f = estimateRangeFlow(s0.image, s1.image, SE2(), SE2(), Mat3::zero(), s1.median_range, p);
    CHECK(f.ran);
    CHECK_NEAR(f.delta.x, d.x, 0.005);
    CHECK_NEAR(f.delta.y, d.y, 0.005);
    CHECK_NEAR(f.delta.theta, d.theta, 0.2 * kPi / 180.0);
  }
}

HYFLO_TEST(deskew_straightens_rotating_scan) {
  const World w = makeOffice();
  LidarModel m = rplidarLike();
  m.sigma = 0.0;
  const SE2 T_BL(0.1, 0.0, 0.0);
  const Trajectory traj(SE2(6, 3, 0), {{2.0, 0.3, 3.0}});
  NoiseModel noise;
  const SimData data = simulate(w, traj, m, noise, T_BL, 7);
  const LaserScan& scan = data.scans.at(5);
  const Params p = paramsFor(m, T_BL);

  // Ground truth: every return expressed in the body frame at t_end.
  std::vector<Vec2> truth;
  const double dt_b = (scan.t_end - scan.t_start) / (scan.ranges.size() - 1);
  const SE2 end_inv = traj.pose(scan.t_end).inverse();
  for (size_t i = 0; i < scan.ranges.size(); ++i) {
    if (!std::isfinite(scan.ranges[i])) continue;
    const double a = scan.angle_min + i * scan.angle_increment;
    const SE2 L = traj.pose(scan.t_start + i * dt_b) * T_BL;
    truth.push_back(end_inv * (L * Vec2(scan.ranges[i] * std::cos(a), scan.ranges[i] * std::sin(a))));
  }
  auto rmsToTruth = [&](const std::vector<Vec2>& pts) {
    double s = 0.0;
    for (const Vec2& q : pts) {
      double best = 1e9;
      for (const Vec2& t : truth) best = std::min(best, (q - t).squaredNorm());
      s += best;
    }
    return std::sqrt(s / pts.size());
  };
  const Vec3 tw = traj.twist(scan.t_end);
  const double raw = rmsToTruth(preprocess(scan, Vec3(), false, p).points);
  const double fixed = rmsToTruth(preprocess(scan, tw, true, p).points);
  std::printf("  deskew RMS: raw %.4f m, deskewed %.4f m\n", raw, fixed);
  CHECK(fixed < 0.01);
  CHECK(raw > 5.0 * fixed);
}

HYFLO_TEST(corridor_flags_longitudinal_degeneracy) {
  const World w = makeCorridor(false);
  const LidarModel m = rplidarLike();
  const SE2 T_BL(0.1, 0.0, 0.0);
  const Trajectory traj(SE2(0, 1, 0), {{6.0, 0.5, 0.0}});
  const SimData data = simulate(w, traj, m, NoiseModel(), T_BL, 3);
  Odometry odo(paramsFor(m, T_BL));
  int degenerate = 0, frames = 0;
  double xdir = 0.0;
  for (const LaserScan& s : data.scans) {
    OdometryOutput o;
    if (!odo.processScan(s, &o) || o.status == Status::INITIALIZING) continue;
    ++frames;
    if (o.degenerate) {
      ++degenerate;
      xdir += std::fabs(o.degenerate_direction[0]);
    }
  }
  std::printf("  corridor: %d/%d frames degenerate\n", degenerate, frames);
  CHECK(frames > 40);
  CHECK(degenerate > 0.9 * frames);
  CHECK(degenerate > 0 && xdir / degenerate > 0.95);
}

HYFLO_TEST(office_is_not_degenerate) {
  const World w = makeOffice();
  const LidarModel m = rplidarLike();
  const SE2 T_BL(0.1, 0.0, 0.0);
  const Trajectory traj(SE2(3, 2, 0), {{6.0, 0.5, 0.0}});
  const SimData data = simulate(w, traj, m, NoiseModel(), T_BL, 4);
  Odometry odo(paramsFor(m, T_BL));
  int ok = 0, frames = 0;
  for (const LaserScan& s : data.scans) {
    OdometryOutput o;
    if (!odo.processScan(s, &o) || o.status == Status::INITIALIZING) continue;
    ++frames;
    ok += o.status == Status::OK;
  }
  CHECK(frames > 40);
  CHECK(ok == frames);
}

HYFLO_TEST(covariance_nees_monte_carlo) {
  const World w = makeOffice();
  const LidarModel m = rplidarLike();
  const Params p = paramsFor(m, SE2());
  const SE2 A(5.0, 3.0, 0.4), d(0.05, 0.01, 0.02);
  double sum = 0.0;
  const int trials = 40;
  for (int k = 0; k < trials; ++k) {
    std::mt19937 rng(100 + k);
    Odometry odo(p);
    OdometryOutput o0, o1;
    odo.processScan(hyflo_test::instantScan(w, A, SE2(), m, 0.0, m.sigma, &rng), &o0);
    odo.processScan(hyflo_test::instantScan(w, A * d, SE2(), m, 0.1, m.sigma, &rng), &o1);
    const Vec3 e = (d.inverse() * o1.delta).log();
    Mat3 Si;
    CHECK(inverse(o1.delta_cov, &Si));
    sum += e.dot(Si * e);
  }
  const double nees = sum / trials;
  std::printf("  mean NEES = %.2f (3 = consistent; gamma_cov = %.1f)\n", nees, p.gamma_cov);
  CHECK(nees > 0.3 && nees < 12.0);
}

HYFLO_TEST(office_loop_accuracy) {
  std::vector<Scenario> sc = standardScenarios();
  const Scenario& s = sc.at(0);
  const SimData data = simulate(s.world, s.traj, s.lidar, s.noise, s.T_BL, 11);
  Odometry odo(paramsFor(s.lidar, s.T_BL));
  size_t wi = 0, ii = 0;
  std::vector<SE2> gt, est;
  int bad = 0, nees_n = 0;
  double nees_sum = 0.0;
  for (const LaserScan& scan : data.scans) {
    while (wi < data.wheel.size() && data.wheel[wi].t <= scan.t_end) odo.addWheel(data.wheel[wi++]);
    while (ii < data.imu.size() && data.imu[ii].t <= scan.t_end) odo.addImu(data.imu[ii++]);
    OdometryOutput o;
    if (!odo.processScan(scan, &o)) continue;
    const SE2 g = s.traj.pose(scan.t_end);
    if (!gt.empty() && o.status == Status::OK) {  // per-frame NEES of the increment
      const Vec3 e = ((gt.back().inverse() * g).inverse() * o.delta).log();
      Mat3 Si;
      if (inverse(o.delta_cov, &Si)) { nees_sum += e.dot(Si * e); ++nees_n; }
    }
    gt.push_back(g);
    est.push_back(o.pose);
    bad += o.status == Status::FLOW_ONLY || o.status == Status::PRIOR_ONLY || o.status == Status::RESET;
  }
  const TrajectoryMetrics tm = evaluateTrajectory(gt, est);
  const double nees = nees_n ? nees_sum / nees_n : 0.0;
  std::printf("  office loop: ATE %.3f m, RPE %.2f %%, end error %.3f m, %d bad frames, steady NEES %.2f\n",
              tm.ate, tm.rpe_trans_pct, tm.final_error, bad, nees);
  CHECK(tm.ate < 0.15);
  CHECK(bad == 0);
  CHECK(nees > 0.3 && nees < 12.0);
}
