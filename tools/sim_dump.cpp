// Writes one simulator scenario as a HyFLO text log (see run_log.cpp) plus its ground truth.
// Used to feed the ROS 2 node through tools/log_to_rosbag.py.
//
// usage: hyflo_sim_dump <scenario-substring> <out_log.txt> <out_gt.txt> [--seed N]
//   out_log: PARAM / SCAN / WHEEL / IMU records, time-ordered (scan at its end time).
//   out_gt:  "t x y theta" of the body in the world frame at every scan end time.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "simulator.hpp"

using namespace hyflo;
using namespace hyflo::sim;

namespace {

struct Event {
  double t;
  int order;  // sensors before the scan that ends at the same time
  std::string line;
};

}  // namespace

int main(int argc, char** argv) {
  if (argc < 4) {
    std::fprintf(stderr, "usage: hyflo_sim_dump <scenario-substring> <out_log.txt> <out_gt.txt> [--seed N]\n");
    return 2;
  }
  unsigned seed = 42;
  for (int i = 4; i + 1 < argc; ++i)
    if (!std::strcmp(argv[i], "--seed")) seed = static_cast<unsigned>(std::atoi(argv[i + 1]));

  for (const Scenario& s : standardScenarios()) {
    if (s.name.find(argv[1]) == std::string::npos) continue;
    const SimData d = simulate(s.world, s.traj, s.lidar, s.noise, s.T_BL, seed);
    std::vector<Event> ev;
    for (const WheelSample& w : d.wheel) {
      char buf[160];
      std::snprintf(buf, sizeof(buf), "WHEEL %.6f %.6f %.6f %.6f", w.t, w.vx, w.vy, w.wz);
      ev.push_back({w.t, 0, buf});
    }
    for (const ImuSample& m : d.imu) {
      char buf[96];
      std::snprintf(buf, sizeof(buf), "IMU %.6f %.6f", m.t, m.wz);
      ev.push_back({m.t, 0, buf});
    }
    FILE* gt = std::fopen(argv[3], "w");
    if (!gt) return 1;
    std::fprintf(gt, "# t x y theta\n");
    for (const LaserScan& sc : d.scans) {
      std::string line = "SCAN";
      char buf[64];
      std::snprintf(buf, sizeof(buf), " %.6f %.6f %.9f %.9f %d", sc.t_start, sc.t_end, sc.angle_min,
                    sc.angle_increment, static_cast<int>(sc.ranges.size()));
      line += buf;
      for (float r : sc.ranges) {
        if (std::isfinite(r)) {
          std::snprintf(buf, sizeof(buf), " %.4f", r);
          line += buf;
        } else {
          line += " nan";
        }
      }
      ev.push_back({sc.t_end, 1, std::move(line)});
      const SE2 g = s.traj.pose(sc.t_end);
      std::fprintf(gt, "%.6f %.6f %.6f %.6f\n", sc.t_end, g.x, g.y, g.theta);
    }
    std::fclose(gt);
    std::stable_sort(ev.begin(), ev.end(), [](const Event& a, const Event& b) {
      return a.t != b.t ? a.t < b.t : a.order < b.order;
    });
    FILE* out = std::fopen(argv[2], "w");
    if (!out) return 1;
    std::fprintf(out, "# scenario %s; lidar mounting T_BL = %.4f %.4f %.4f; r_min %.3f r_max %.3f sigma %.4f\n",
                 s.name.c_str(), s.T_BL.x, s.T_BL.y, s.T_BL.theta, s.lidar.r_min, s.lidar.r_max, s.lidar.sigma);
    for (const Event& e : ev) std::fprintf(out, "%s\n", e.line.c_str());
    std::fclose(out);
    std::printf("%s: %zu scans, %zu wheel, %zu imu; T_BL=(%.3f, %.3f, %.3f) r=[%.2f, %.1f] sigma=%.3f\n",
                s.name.c_str(), d.scans.size(), d.wheel.size(), d.imu.size(), s.T_BL.x, s.T_BL.y, s.T_BL.theta,
                s.lidar.r_min, s.lidar.r_max, s.lidar.sigma);
    return 0;
  }
  std::fprintf(stderr, "no scenario matches %s\n", argv[1]);
  return 1;
}
