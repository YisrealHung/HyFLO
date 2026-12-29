// Robustness of the wheel motion prior against gross, persistent wheel errors:
// a large yaw-rate bias on the simulated wheel stream must not drag the estimate
// (the prior is down-weighted), while a degenerate corridor must still lean on
// the wheel for the unobservable axis.
#include <cstdio>
#include <string>

#include "hyflo/odometry.hpp"
#include "metrics.hpp"
#include "simulator.hpp"
#include "test_framework.hpp"

using namespace hyflo;
using namespace hyflo::sim;

namespace {

struct Outcome {
  double ate = 0.0, end_error = 0.0;
  int failed = 0;       // FLOW_ONLY / PRIOR_ONLY / RESET frames
  double min_weight = 1.0;
};

Outcome runScenario(const std::string& name, double wheel_bias_w, bool use_wheel, bool use_imu,
                    bool robust, unsigned seed = 5) {
  std::vector<Scenario> all = standardScenarios();
  const Scenario* sc = nullptr;
  for (const Scenario& s : all)
    if (s.name == name) sc = &s;
  Outcome out;
  if (!sc) { CHECK(sc != nullptr); return out; }

  NoiseModel noise = sc->noise;
  noise.wheel_bias_w += wheel_bias_w;
  const SimData data = simulate(sc->world, sc->traj, sc->lidar, noise, sc->T_BL, seed);

  Params p;
  p.r_min = sc->lidar.r_min;
  p.r_max = sc->lidar.r_max;
  p.sigma_r = std::max(sc->lidar.sigma, 0.005);
  p.T_BL = sc->T_BL;
  if (!robust) {
    p.prior_dcs_phi = 0.0;
    p.prior_adapt_tau = 0.0;
  }
  Odometry odo(p);
  std::vector<SE2> gt, est;
  size_t wi = 0, ii = 0;
  for (const LaserScan& scan : data.scans) {
    while (wi < data.wheel.size() && data.wheel[wi].t <= scan.t_end) {
      if (use_wheel) odo.addWheel(data.wheel[wi]);
      ++wi;
    }
    while (ii < data.imu.size() && data.imu[ii].t <= scan.t_end) {
      if (use_imu) odo.addImu(data.imu[ii]);
      ++ii;
    }
    OdometryOutput o;
    if (!odo.processScan(scan, &o)) continue;
    gt.push_back(sc->traj.pose(scan.t_end));
    est.push_back(o.pose);
    out.failed += o.status == Status::FLOW_ONLY || o.status == Status::PRIOR_ONLY || o.status == Status::RESET;
    out.min_weight = std::min(out.min_weight, o.diag.prior_weight_min);
  }
  const TrajectoryMetrics m = evaluateTrajectory(gt, est);
  out.ate = m.ate;
  out.end_error = m.final_error;
  return out;
}

}  // namespace

// A -0.1 rad/s yaw-rate bias (20x the nominal 0.005) with the default wheel noise
// model (sigma_w ~ 0.015 rad/s) is a 7-sigma error. open_hall is the scenario
// where the unprotected prior diverges (metres of ATE).
HYFLO_TEST(wheel_yaw_bias_is_rejected_in_open_hall) {
  for (const double bias : {-0.1, 0.15}) {
    for (const bool imu : {false, true}) {
      const Outcome off = runScenario("open_hall", bias, true, imu, false);
      const Outcome on = runScenario("open_hall", bias, true, imu, true);
      std::printf("  open_hall bias %+.2f rad/s imu=%d: ATE %.3f m without protection, %.3f m with (end %.3f m, "
                  "min prior weight %.4f)\n",
                  bias, imu, off.ate, on.ate, on.end_error, on.min_weight);
      CHECK(on.ate < 0.1);
      CHECK(on.end_error < 0.1);
      CHECK(on.failed == 0);
      CHECK(on.min_weight < 0.5);  // the mechanism actually engaged
    }
  }
}

// Same bias in the featureless corridor: the lidar cannot see the travel
// direction, so the wheel linear velocity must keep its weight.
HYFLO_TEST(wheel_yaw_bias_keeps_wheel_for_corridor_axis) {
  const Outcome lidar_only = runScenario("corridor", 0.0, false, false, true);
  for (const bool imu : {false, true}) {
    const Outcome on = runScenario("corridor", -0.1, true, imu, true);
    std::printf("  corridor bias -0.10 rad/s imu=%d: ATE %.3f m (lidar only %.3f m), end %.3f m\n", imu, on.ate,
                lidar_only.ate, on.end_error);
    CHECK(on.ate < 0.3);
    CHECK(on.end_error < 1.0);
    CHECK(on.ate < 0.1 * lidar_only.ate);
  }
}

// An unbiased wheel stream must not be penalised by the protection.
HYFLO_TEST(robust_prior_does_not_degrade_clean_wheel) {
  for (const char* name : {"office", "corridor_doors", "open_hall", "fast_rotation"}) {
    const Outcome off = runScenario(name, 0.0, true, true, false);
    const Outcome on = runScenario(name, 0.0, true, true, true);
    std::printf("  %s: ATE %.4f m (off) vs %.4f m (on), end %.4f vs %.4f m\n", name, off.ate, on.ate,
                off.end_error, on.end_error);
    CHECK(on.ate < 1.5 * off.ate + 0.002);
    CHECK(on.end_error < 1.5 * off.end_error + 0.01);
  }
}
