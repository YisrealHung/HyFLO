// Planar lidar / wheel / gyro simulator with exact ground truth (spec 13.1, 13.3).
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "hyflo/types.hpp"

namespace hyflo {
namespace sim {

struct Segment {
  Vec2 a, b;
};

// A disk moving back and forth between a and b (a walking person).
struct MovingDisk {
  Vec2 a, b;
  double radius = 0.25;
  double period = 8.0;
  Vec2 at(double t) const;
};

struct World {
  std::vector<Segment> segments;
  std::vector<MovingDisk> disks;

  void addSegment(double x0, double y0, double x1, double y1) { segments.push_back({{x0, y0}, {x1, y1}}); }
  void addBox(double x0, double y0, double x1, double y1);
  // Distance along the ray, or +inf when nothing is hit within max_range.
  double raycast(const Vec2& o, double angle, double t, double max_range) const;
};

struct LidarModel {
  std::string name = "rplidar";
  int beams = 720;
  double angle_min = -kPi;
  double fov = 2.0 * kPi;
  double rate_hz = 10.0;
  double r_min = 0.15;
  double r_max = 12.0;
  double sigma = 0.01;
  double dropout = 0.0;  // probability of a missing return
};

LidarModel rplidarLike();  // 360 deg, 0.5 deg, 10 Hz, 12 m
LidarModel hokuyoLike();   // 270 deg, 0.25 deg, 40 Hz, 30 m

struct Command {
  double duration, v, w;
};

class Trajectory {
 public:
  Trajectory() = default;
  Trajectory(const SE2& start, const std::vector<Command>& cmds, double dt = 1e-3);
  SE2 pose(double t) const;
  Vec3 twist(double t) const;
  double duration() const { return duration_; }

 private:
  double dt_ = 1e-3;
  double duration_ = 0.0;
  std::vector<SE2> poses_;
  std::vector<Vec3> twists_;
};

struct NoiseModel {
  double wheel_rate = 50.0;
  double wheel_scale_v = 0.02;   // systematic scale error
  double wheel_scale_w = 0.03;
  double wheel_bias_w = 0.005;   // [rad/s]
  double wheel_sigma_v = 0.01;
  double wheel_sigma_w = 0.01;
  double imu_rate = 100.0;
  double gyro_bias = 0.01;
  double gyro_sigma = 0.005;
};

struct SimData {
  std::vector<LaserScan> scans;
  std::vector<WheelSample> wheel;
  std::vector<ImuSample> imu;
};

SimData simulate(const World& world, const Trajectory& traj, const LidarModel& lidar,
                 const NoiseModel& noise, const SE2& T_BL, uint32_t seed);

struct Scenario {
  std::string name;
  std::string focus;
  World world;
  Trajectory traj;
  LidarModel lidar;
  NoiseModel noise;
  SE2 T_BL;
};

World makeOffice();
World makeCorridor(bool doors);
World makeHall();
std::vector<Command> officeLoop(double v);

// The scenario set of spec 13.3 (synthetic part).
std::vector<Scenario> standardScenarios();

}  // namespace sim
}  // namespace hyflo
