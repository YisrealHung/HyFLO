// Synthetic evaluation (spec 13.3 / 13.4): runs every scenario with several
// configurations and prints one markdown table per scenario.
//
// usage: hyflo_sim_eval [scenario-substring] [--seed N] [--csv DIR] [--wheel-bias-w X] [--wheel-scale-w X]
//                       [--param key=value ...]
//   --csv DIR writes every run, each scenario's map and runs.csv for tools/plot_report.py.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include "hyflo/odometry.hpp"
#include "metrics.hpp"
#include "simulator.hpp"

using namespace hyflo;
using namespace hyflo::sim;

namespace {

struct Config {
  const char* id;
  const char* name;
  bool odometry;  // false: wheel dead reckoning
  bool wheel, imu, icp, flow, p4;
};

const Config kConfigs[] = {
    {"wheel", "wheel dead reckoning", false, true, false, false, false, false},
    {"flow_only", "flow only (frame-to-frame)", true, false, false, false, true, false},
    {"hyflo_lidar", "HyFLO lidar only", true, false, false, true, true, false},
    {"hyflo_wheel", "HyFLO + wheel", true, true, false, true, true, false},
    {"hyflo_full", "HyFLO + wheel + IMU", true, true, true, true, true, false},
    {"hyflo_p4", "HyFLO + wheel + IMU + P4", true, true, true, true, true, true},
};

struct RunResult {
  TrajectoryMetrics m;
  double fail_pct = 0, deg_pct = 0, mean_ms = 0, p99_ms = 0;
  double m1_ms = 0, m3_ms = 0, m4_ms = 0;
  int frames = 0;
};

// --param key=value overrides (new robustness parameters and the wheel noise model).
std::vector<std::pair<std::string, double>> g_overrides;

void applyOverrides(Params* p) {
  for (const auto& kv : g_overrides) {
    const std::string& k = kv.first;
    const double v = kv.second;
    if (k == "prior_dcs_phi") p->prior_dcs_phi = v;
    else if (k == "prior_adapt_tau") p->prior_adapt_tau = v;
    else if (k == "prior_adapt_c") p->prior_adapt_c = v;
    else if (k == "a_v") p->a_v = v;
    else if (k == "b_v") p->b_v = v;
    else if (k == "a_w") p->a_w = v;
    else if (k == "b_w") p->b_w = v;
    else if (k == "sigma_gyro") p->sigma_gyro = v;
    else { std::fprintf(stderr, "unknown parameter %s\n", k.c_str()); std::exit(2); }
  }
}

Params paramsFor(const Scenario& s, const Config& c) {
  Params p;
  p.r_min = s.lidar.r_min;
  p.r_max = s.lidar.r_max;
  p.sigma_r = std::max(s.lidar.sigma, 0.005);
  p.T_BL = s.T_BL;
  p.enable_icp = c.icp;
  p.enable_flow = c.flow;
  p.flow_model_to_frame = c.p4;
  p.csm_enable = c.p4;
  applyOverrides(&p);
  return p;
}

RunResult run(const Scenario& s, const SimData& data, const Config& c, FILE* csv) {
  RunResult r;
  std::vector<SE2> gt, est;
  std::vector<double> times;
  int fails = 0, degs = 0;
  if (!c.odometry) {
    SE2 T;
    double t_last = 0.0;
    size_t wi = 0;
    for (const LaserScan& scan : data.scans) {
      while (wi < data.wheel.size() && data.wheel[wi].t <= scan.t_end) {
        const WheelSample& w = data.wheel[wi++];
        T = T * SE2::exp(Vec3(w.vx, w.vy, w.wz) * (w.t - t_last));
        t_last = w.t;
      }
      const SE2 g = s.traj.pose(scan.t_end);
      gt.push_back(g);
      est.push_back(T);
      if (csv)
        std::fprintf(csv, "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,-\n", scan.t_end, g.x, g.y, g.theta, T.x, T.y, T.theta);
    }
  } else {
    Odometry odo(paramsFor(s, c));
    size_t wi = 0, ii = 0;
    for (const LaserScan& scan : data.scans) {
      while (wi < data.wheel.size() && data.wheel[wi].t <= scan.t_end) {
        if (c.wheel) odo.addWheel(data.wheel[wi]);
        ++wi;
      }
      while (ii < data.imu.size() && data.imu[ii].t <= scan.t_end) {
        if (c.imu) odo.addImu(data.imu[ii]);
        ++ii;
      }
      OdometryOutput o;
      if (!odo.processScan(scan, &o)) continue;
      const SE2 g = s.traj.pose(scan.t_end);
      gt.push_back(g);
      est.push_back(o.pose);
      times.push_back(o.diag.t_total_ms);
      r.m1_ms += o.diag.t_m1_ms;
      r.m3_ms += o.diag.t_m3_ms;
      r.m4_ms += o.diag.t_m4_ms;
      fails += o.status == Status::FLOW_ONLY || o.status == Status::PRIOR_ONLY || o.status == Status::RESET;
      degs += o.degenerate;
      if (csv)
        std::fprintf(csv, "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%s\n", o.stamp, g.x, g.y, g.theta, o.pose.x,
                     o.pose.y, o.pose.theta, toString(o.status));
    }
  }
  r.frames = static_cast<int>(gt.size());
  r.m = evaluateTrajectory(gt, est);
  if (!times.empty()) {
    double sum = 0;
    for (double t : times) sum += t;
    r.mean_ms = sum / times.size();
    std::sort(times.begin(), times.end());
    r.p99_ms = times[std::min(times.size() - 1, static_cast<size_t>(0.99 * times.size()))];
    r.m1_ms /= times.size();
    r.m3_ms /= times.size();
    r.m4_ms /= times.size();
    r.fail_pct = 100.0 * fails / times.size();
    r.deg_pct = 100.0 * degs / times.size();
  }
  return r;
}

}  // namespace

int main(int argc, char** argv) {
  const char* filter = nullptr;
  const char* csv_dir = nullptr;
  unsigned seed = 42;
  double wheel_bias_w = 0.0, wheel_scale_w = 0.0;  // added to the scenario's wheel noise model
  for (int i = 1; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--seed") && i + 1 < argc) seed = static_cast<unsigned>(std::atoi(argv[++i]));
    else if (!std::strcmp(argv[i], "--csv") && i + 1 < argc) csv_dir = argv[++i];
    else if (!std::strcmp(argv[i], "--wheel-bias-w") && i + 1 < argc) wheel_bias_w = std::atof(argv[++i]);
    else if (!std::strcmp(argv[i], "--wheel-scale-w") && i + 1 < argc) wheel_scale_w = std::atof(argv[++i]);
    else if (!std::strcmp(argv[i], "--param") && i + 1 < argc) {
      const std::string kv = argv[++i];
      const size_t eq = kv.find('=');
      if (eq == std::string::npos) { std::fprintf(stderr, "bad --param %s\n", kv.c_str()); return 2; }
      g_overrides.emplace_back(kv.substr(0, eq), std::atof(kv.c_str() + eq + 1));
    }
    else filter = argv[i];
  }

  // With --csv: one trajectory CSV per run, one map CSV per scenario and a
  // manifest (runs.csv) that tools/plot_report.py reads.
  FILE* manifest = nullptr;
  if (csv_dir) {
    manifest = std::fopen((std::string(csv_dir) + "/runs.csv").c_str(), "w");
    if (!manifest) {
      std::fprintf(stderr, "cannot write to %s\n", csv_dir);
      return 1;
    }
    std::fprintf(manifest, "scenario,focus,sensor,config_id,label,file,world_file,fail_pct,deg_pct,mean_ms,p99_ms\n");
  }

  for (const Scenario& s : standardScenarios()) {
    if (filter && s.name.find(filter) == std::string::npos) continue;
    NoiseModel noise = s.noise;
    noise.wheel_bias_w += wheel_bias_w;
    noise.wheel_scale_w += wheel_scale_w;
    const SimData data = simulate(s.world, s.traj, s.lidar, noise, s.T_BL, seed);
    const std::string world_file = s.name + "__world.csv";
    if (csv_dir) {
      FILE* wf = std::fopen((std::string(csv_dir) + "/" + world_file).c_str(), "w");
      if (wf) {
        std::fprintf(wf, "kind,x0,y0,x1,y1\n");
        for (const Segment& g : s.world.segments)
          std::fprintf(wf, "wall,%.4f,%.4f,%.4f,%.4f\n", g.a.x, g.a.y, g.b.x, g.b.y);
        for (const MovingDisk& d : s.world.disks)
          std::fprintf(wf, "person,%.4f,%.4f,%.4f,%.4f\n", d.a.x, d.a.y, d.b.x, d.b.y);
        std::fclose(wf);
      }
    }
    std::printf("\n### %s (%s; %s %d beams %.0f Hz; %d scans)\n\n", s.name.c_str(), s.focus.c_str(),
                s.lidar.name.c_str(), s.lidar.beams, s.lidar.rate_hz, static_cast<int>(data.scans.size()));
    std::printf("| configuration | ATE (m) | RPE (%%) | heading (deg/100 m) | end error (m) | failure (%%) | degenerate (%%) | mean (ms) | p99 (ms) | M1/M3/M4 (ms) |\n");
    std::printf("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |\n");
    for (const Config& c : kConfigs) {
      FILE* csv = nullptr;
      const std::string run_file = s.name + "__" + c.id + ".csv";
      if (csv_dir) {
        csv = std::fopen((std::string(csv_dir) + "/" + run_file).c_str(), "w");
        if (csv) std::fprintf(csv, "t,gt_x,gt_y,gt_theta,x,y,theta,status\n");
      }
      const RunResult r = run(s, data, c, csv);
      if (csv) std::fclose(csv);
      if (manifest) {
        char sensor[64];
        std::snprintf(sensor, sizeof(sensor), "%s %d beams %.0f Hz", s.lidar.name.c_str(), s.lidar.beams,
                      s.lidar.rate_hz);
        std::fprintf(manifest, "%s,\"%s\",\"%s\",%s,\"%s\",%s,%s,%.2f,%.2f,%.3f,%.3f\n", s.name.c_str(), s.focus.c_str(), sensor,
                     c.id, c.name, run_file.c_str(), world_file.c_str(), r.fail_pct, r.deg_pct, r.mean_ms,
                     r.p99_ms);
      }
      if (c.odometry) {
        std::printf("| %s | %.3f | %.2f | %.1f | %.3f | %.1f | %.1f | %.2f | %.2f | %.1f/%.1f/%.1f |\n", c.name,
                    r.m.ate, r.m.rpe_trans_pct, r.m.rpe_rot_deg_100m, r.m.final_error, r.fail_pct,
                    r.deg_pct, r.mean_ms, r.p99_ms, r.m1_ms, r.m3_ms, r.m4_ms);
      } else {
        std::printf("| %s | %.3f | %.2f | %.1f | %.3f | - | - | - | - | - |\n", c.name, r.m.ate,
                    r.m.rpe_trans_pct, r.m.rpe_rot_deg_100m, r.m.final_error);
      }
      std::fflush(stdout);
    }
  }
  if (manifest) std::fclose(manifest);
  return 0;
}
