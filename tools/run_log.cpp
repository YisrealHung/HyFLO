// Runs HyFLO on a text log and writes the trajectory (one line per scan).
//
// usage: hyflo_run <log.txt> [out.txt] [--diag] [--no-wheel] [--no-imu] [--param key=value ...]
//
// Log format (one record per line, time-ordered, '#' starts a comment):
//   SCAN  t_start t_end angle_min angle_increment n r_0 ... r_{n-1}   (nan = no return)
//   WHEEL t vx vy wz
//   IMU   t wz
//   PARAM key value
// Output: "t x y theta status" per processed scan.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>

#include "hyflo/odometry.hpp"

using namespace hyflo;

namespace {

bool setParam(Params* p, const std::string& key, double v) {
  struct Entry { const char* name; double* field; };
  const Entry doubles[] = {
      {"r_min", &p->r_min},       {"r_max", &p->r_max},           {"sigma_r", &p->sigma_r},
      {"d_iso", &p->d_iso},       {"d_edge", &p->d_edge},         {"k_edge", &p->k_edge},
      {"v_reg", &p->v_reg},       {"v_map", &p->v_map},           {"r_map", &p->r_map},
      {"tau0", &p->tau0},         {"tau_min", &p->tau_min},       {"sigma_icp", &p->sigma_icp},
      {"a_v", &p->a_v},           {"b_v", &p->b_v},               {"a_w", &p->a_w},
      {"b_w", &p->b_w},           {"sigma_gyro", &p->sigma_gyro}, {"lambda_deg", &p->lambda_deg},
      {"prior_dcs_phi", &p->prior_dcs_phi},
      {"prior_adapt_tau", &p->prior_adapt_tau}, {"prior_adapt_c", &p->prior_adapt_c},
      {"gamma_cov", &p->gamma_cov}, {"rms_max", &p->rms_max},     {"r_inlier_min", &p->r_inlier_min},
  };
  for (const Entry& e : doubles)
    if (key == e.name) { *e.field = v; return true; }
  if (key == "T_BL_x") { p->T_BL = SE2(v, p->T_BL.y, p->T_BL.theta); return true; }
  if (key == "T_BL_y") { p->T_BL = SE2(p->T_BL.x, v, p->T_BL.theta); return true; }
  if (key == "T_BL_theta") { p->T_BL = SE2(p->T_BL.x, p->T_BL.y, v); return true; }
  if (key == "robot_model_omni") { p->robot_model = v != 0 ? RobotModel::OMNI : RobotModel::DIFFERENTIAL; return true; }
  if (key == "enable_flow") { p->enable_flow = v != 0; return true; }
  if (key == "enable_icp") { p->enable_icp = v != 0; return true; }
  if (key == "model_to_frame") { p->flow_model_to_frame = v != 0; return true; }
  if (key == "csm_enable") { p->csm_enable = v != 0; return true; }
  if (key == "n_max") { p->n_max = static_cast<int>(v); return true; }
  return false;
}

double parseRange(const std::string& tok) {
  char* end = nullptr;
  const double v = std::strtod(tok.c_str(), &end);
  if (end == tok.c_str()) return std::numeric_limits<double>::quiet_NaN();
  return v;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: hyflo_run <log.txt> [out.txt] [--param key=value ...]\n");
    return 2;
  }
  Params p;
  const char* out_path = nullptr;
  bool diag = false, use_wheel = true, use_imu = true;
  for (int i = 2; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--diag")) {
      diag = true;
    } else if (!std::strcmp(argv[i], "--no-wheel")) {
      use_wheel = false;
    } else if (!std::strcmp(argv[i], "--no-imu")) {
      use_imu = false;
    } else if (!std::strcmp(argv[i], "--param") && i + 1 < argc) {
      const std::string kv = argv[++i];
      const size_t eq = kv.find('=');
      if (eq == std::string::npos || !setParam(&p, kv.substr(0, eq), std::atof(kv.c_str() + eq + 1))) {
        std::fprintf(stderr, "unknown parameter: %s\n", kv.c_str());
        return 2;
      }
    } else {
      out_path = argv[i];
    }
  }

  std::ifstream in(argv[1]);
  if (!in) {
    std::fprintf(stderr, "cannot open %s\n", argv[1]);
    return 1;
  }
  // PARAM lines must come first; the odometry is created at the first data record.
  Odometry* odo = nullptr;
  FILE* out = out_path ? std::fopen(out_path, "w") : stdout;
  if (!out) {
    std::fprintf(stderr, "cannot write %s\n", out_path);
    return 1;
  }
  std::string line;
  int scans = 0;
  double total_ms = 0.0;
  while (std::getline(in, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::istringstream ss(line);
    std::string tag;
    ss >> tag;
    if (tag == "PARAM") {
      std::string key;
      double v;
      ss >> key >> v;
      if (odo || !setParam(&p, key, v)) std::fprintf(stderr, "ignored PARAM %s\n", key.c_str());
      continue;
    }
    if (!odo) odo = new Odometry(p);
    if (tag == "WHEEL") {
      WheelSample w;
      ss >> w.t >> w.vx >> w.vy >> w.wz;
      if (use_wheel) odo->addWheel(w);
    } else if (tag == "IMU") {
      ImuSample m;
      ss >> m.t >> m.wz;
      if (use_imu) odo->addImu(m);
    } else if (tag == "SCAN") {
      LaserScan s;
      int n = 0;
      ss >> s.t_start >> s.t_end >> s.angle_min >> s.angle_increment >> n;
      s.ranges.resize(n);
      std::string tok;
      for (int i = 0; i < n && ss >> tok; ++i) s.ranges[i] = static_cast<float>(parseRange(tok));
      OdometryOutput o;
      if (!odo->processScan(s, &o)) continue;
      ++scans;
      total_ms += o.diag.t_total_ms;
      std::fprintf(out, "%.6f %.6f %.6f %.6f %s", o.stamp, o.pose.x, o.pose.y, o.pose.theta,
                   toString(o.status));
      if (diag) {
        const Diagnostics& d = o.diag;
        std::fprintf(out, " flow=%d flow_in=%.2f flow_pts=%d icp=%d icp_in=%.2f corr=%d rms=%.4f tau=%.3f eig=%.3f pw=%.3f infl=%.2f ms=%.2f",
                     d.flow_ran, d.flow_inlier_ratio, d.flow_points, d.icp_ran, d.icp_inlier_ratio,
                     d.icp_correspondences, d.icp_rms, d.tau, d.min_eigen, d.prior_weight_min, d.prior_inflation_max, d.t_total_ms);
      }
      std::fputc('\n', out);
    }
  }
  if (out != stdout) std::fclose(out);
  std::fprintf(stderr, "%d scans, mean %.2f ms/scan\n", scans, scans ? total_ms / scans : 0.0);
  delete odo;
  return 0;
}
