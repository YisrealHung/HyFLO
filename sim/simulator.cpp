#include "simulator.hpp"

#include <cmath>
#include <limits>
#include <random>

namespace hyflo {
namespace sim {

Vec2 MovingDisk::at(double t) const {
  const double phase = 0.5 - 0.5 * std::cos(2.0 * kPi * t / period);
  return a + (b - a) * phase;
}

void World::addBox(double x0, double y0, double x1, double y1) {
  addSegment(x0, y0, x1, y0);
  addSegment(x1, y0, x1, y1);
  addSegment(x1, y1, x0, y1);
  addSegment(x0, y1, x0, y0);
}

double World::raycast(const Vec2& o, double angle, double t, double max_range) const {
  const Vec2 d(std::cos(angle), std::sin(angle));
  double best = std::numeric_limits<double>::infinity();
  for (const Segment& s : segments) {
    const Vec2 e = s.b - s.a;
    const double denom = d.cross(e);
    if (std::fabs(denom) < 1e-12) continue;
    const Vec2 ao = s.a - o;
    const double dist = ao.cross(e) / denom;
    const double u = ao.cross(d) / denom;
    if (dist > 1e-9 && u >= 0.0 && u <= 1.0 && dist < best) best = dist;
  }
  for (const MovingDisk& m : disks) {
    const Vec2 oc = o - m.at(t);
    const double b = oc.dot(d);
    const double c = oc.squaredNorm() - m.radius * m.radius;
    if (c < 0.0) continue;  // sensor inside the disk
    const double disc = b * b - c;
    if (disc < 0.0) continue;
    const double dist = -b - std::sqrt(disc);
    if (dist > 1e-9 && dist < best) best = dist;
  }
  return best <= max_range ? best : std::numeric_limits<double>::infinity();
}

LidarModel rplidarLike() { return LidarModel(); }

LidarModel hokuyoLike() {
  LidarModel m;
  m.name = "hokuyo";
  m.beams = 1081;
  m.fov = 1.5 * kPi;
  m.angle_min = -0.75 * kPi;
  m.rate_hz = 40.0;
  m.r_min = 0.1;
  m.r_max = 30.0;
  m.sigma = 0.01;
  return m;
}

Trajectory::Trajectory(const SE2& start, const std::vector<Command>& cmds, double dt) : dt_(dt) {
  SE2 T = start;
  poses_.push_back(T);
  for (const Command& c : cmds) {
    const int steps = static_cast<int>(std::lround(c.duration / dt));
    for (int i = 0; i < steps; ++i) {
      twists_.push_back(Vec3(c.v, 0.0, c.w));
      T = T * SE2::exp(Vec3(c.v * dt, 0.0, c.w * dt));
      poses_.push_back(T);
    }
  }
  twists_.push_back(twists_.empty() ? Vec3() : twists_.back());
  duration_ = (poses_.size() - 1) * dt;
}

SE2 Trajectory::pose(double t) const {
  if (t <= 0.0) return poses_.front();
  if (t >= duration_) return poses_.back();
  const double f = t / dt_;
  const size_t i = static_cast<size_t>(f);
  const double a = f - i;
  const SE2& p0 = poses_[i];
  const SE2& p1 = poses_[i + 1];
  return SE2(p0.x + a * (p1.x - p0.x), p0.y + a * (p1.y - p0.y),
             p0.theta + a * wrapAngle(p1.theta - p0.theta));
}

Vec3 Trajectory::twist(double t) const {
  if (t <= 0.0) return twists_.front();
  const size_t i = std::min(static_cast<size_t>(t / dt_), twists_.size() - 1);
  return twists_[i];
}

SimData simulate(const World& world, const Trajectory& traj, const LidarModel& lidar,
                 const NoiseModel& noise, const SE2& T_BL, uint32_t seed) {
  SimData out;
  std::mt19937 rng(seed);
  std::normal_distribution<double> gauss(0.0, 1.0);
  std::uniform_real_distribution<double> uni(0.0, 1.0);

  const double period = 1.0 / lidar.rate_hz;
  const bool full = lidar.fov >= 2.0 * kPi - 1e-9;
  const double inc = full ? lidar.fov / lidar.beams : lidar.fov / (lidar.beams - 1);
  const double dt_beam = period * (lidar.fov / (2.0 * kPi)) / lidar.beams;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  for (int k = 0;; ++k) {
    LaserScan s;
    s.t_start = k * period;
    s.t_end = s.t_start + (lidar.beams - 1) * dt_beam;
    if (s.t_end > traj.duration()) break;
    s.angle_min = lidar.angle_min;
    s.angle_increment = inc;
    s.ranges.resize(lidar.beams);
    for (int i = 0; i < lidar.beams; ++i) {
      const double ti = s.t_start + i * dt_beam;
      const SE2 L = traj.pose(ti) * T_BL;
      const double r = world.raycast(L.translation(), L.theta + lidar.angle_min + i * inc, ti, lidar.r_max);
      if (!std::isfinite(r) || r < lidar.r_min || uni(rng) < lidar.dropout) {
        s.ranges[i] = nan;
      } else {
        s.ranges[i] = static_cast<float>(r + lidar.sigma * gauss(rng));
      }
    }
    out.scans.push_back(std::move(s));
  }

  for (int j = 1; j / noise.wheel_rate <= traj.duration(); ++j) {
    const double t = j / noise.wheel_rate;
    const Vec3 tw = traj.twist(t);
    WheelSample w;
    w.t = t;
    w.vx = tw[0] * (1.0 + noise.wheel_scale_v) + noise.wheel_sigma_v * gauss(rng);
    w.vy = 0.2 * noise.wheel_sigma_v * gauss(rng);
    w.wz = tw[2] * (1.0 + noise.wheel_scale_w) + noise.wheel_bias_w + noise.wheel_sigma_w * gauss(rng);
    out.wheel.push_back(w);
  }
  for (int j = 1; j / noise.imu_rate <= traj.duration(); ++j) {
    const double t = j / noise.imu_rate;
    ImuSample m;
    m.t = t;
    m.wz = traj.twist(t)[2] + noise.gyro_bias + noise.gyro_sigma * gauss(rng);
    out.imu.push_back(m);
  }
  return out;
}

World makeOffice() {
  World w;
  w.addBox(0, 0, 20, 12);
  w.addBox(6, 5, 7, 6);
  w.addBox(12, 4, 13, 5);
  w.addBox(14, 7, 15.5, 8);
  w.addBox(8, 7, 10, 8);
  w.addSegment(5, 0, 5, 0.8);
  w.addSegment(11, 0, 11, 1.0);
  w.addSegment(15, 12, 15, 11.0);
  w.addSegment(8, 12, 8, 11.2);
  w.addSegment(0, 6, 0.8, 6);
  w.addSegment(20, 5, 19.2, 5);
  return w;
}

World makeCorridor(bool doors) {
  World w;
  w.addSegment(-100, 0, 100, 0);
  if (!doors) {
    w.addSegment(-100, 2, 100, 2);
    return w;
  }
  double x = -100;
  for (double d = -40; d <= 60; d += 4.0) {
    w.addSegment(x, 2, d, 2);
    w.addSegment(d, 2, d, 2.3);
    w.addSegment(d, 2.3, d + 0.9, 2.3);
    w.addSegment(d + 0.9, 2.3, d + 0.9, 2);
    x = d + 0.9;
  }
  w.addSegment(x, 2, 100, 2);
  return w;
}

World makeHall() {
  World w;
  w.addBox(0, 0, 60, 60);
  for (int i = 0; i < 6; ++i) {
    const double a = i * kPi / 3.0;
    const double cx = 30 + 8 * std::cos(a), cy = 30 + 8 * std::sin(a);
    w.addBox(cx - 0.25, cy - 0.25, cx + 0.25, cy + 0.25);
  }
  return w;
}

std::vector<Command> officeLoop(double v) {
  const double arc = 0.5 * kPi * 1.0 / v;  // quarter circle of radius 1 m
  return {{1.0, 0, 0},       {14.0 / v, v, 0}, {arc, v, v}, {6.0 / v, v, 0}, {arc, v, v},
          {14.0 / v, v, 0},  {arc, v, v},      {6.0 / v, v, 0}, {arc, v, v}, {1.0, 0, 0}};
}

std::vector<Scenario> standardScenarios() {
  std::vector<Scenario> out;
  const SE2 T_BL(0.1, 0.0, 0.0);

  Scenario office;
  office.name = "office";
  office.focus = "basic accuracy";
  office.world = makeOffice();
  office.traj = Trajectory(SE2(3, 2, 0), officeLoop(0.5));
  office.T_BL = T_BL;
  out.push_back(office);

  Scenario corr;
  corr.name = "corridor";
  corr.focus = "degeneracy (featureless)";
  corr.world = makeCorridor(false);
  corr.traj = Trajectory(SE2(0, 1, 0), {{1.0, 0, 0}, {30.0, 0.5, 0}, {1.0, 0, 0}});
  corr.T_BL = T_BL;
  out.push_back(corr);

  Scenario doors = corr;
  doors.name = "corridor_doors";
  doors.focus = "corridor with door recesses";
  doors.world = makeCorridor(true);
  out.push_back(doors);

  Scenario hall;
  hall.name = "open_hall";
  hall.focus = "few returns (fallback)";
  hall.world = makeHall();
  hall.traj = Trajectory(SE2(30, 26, 0), {{1.0, 0, 0}, {2.0 * kPi / 0.1, 0.4, 0.1}, {1.0, 0, 0}});
  hall.T_BL = T_BL;
  out.push_back(hall);

  Scenario people = office;
  people.name = "office_people";
  people.focus = "moving people";
  people.world.disks = {{{8, 0.8}, {8, 4.0}, 0.25, 8.0},   {{14, 1.0}, {14, 3.5}, 0.25, 7.0},
                        {{4, 10.6}, {16, 10.6}, 0.25, 20.0}, {{16.5, 6}, {19.5, 6}, 0.25, 6.0},
                        {{0.5, 4}, {3.5, 4}, 0.25, 9.0},    {{10, 9.0}, {10, 11.0}, 0.25, 5.0}};
  out.push_back(people);

  Scenario spin = office;
  spin.name = "fast_rotation";
  spin.focus = "deskew, 2.5 rad/s spins";
  const double w = 2.5, turn = 2.0 * kPi / w;
  spin.traj = Trajectory(SE2(3, 2, 0), {{1.0, 0, 0}, {4.0, 0.5, 0}, {turn, 0, w}, {8.0, 0.5, 0},
                                        {turn, 0, -w}, {8.0, 0.5, 0}, {turn, 0, w}, {8.0, 0.5, 0},
                                        {1.0, 0, 0}});
  out.push_back(spin);

  Scenario slow = office;
  slow.name = "low_rate_5hz";
  slow.focus = "large inter-scan motion";
  slow.lidar.rate_hz = 5.0;
  out.push_back(slow);

  Scenario hok = office;
  hok.name = "office_hokuyo";
  hok.focus = "1081 beams at 40 Hz (cost)";
  hok.lidar = hokuyoLike();
  out.push_back(hok);
  return out;
}

}  // namespace sim
}  // namespace hyflo
