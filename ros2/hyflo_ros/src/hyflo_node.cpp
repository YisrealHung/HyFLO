// HyFLO ROS 2 node (spec section 11.3). Builds on ROS 2 Humble and Jazzy.
//
// Subscribes  scan_topic (LaserScan), optionally wheel_topic (Odometry) and imu_topic (Imu).
// Publishes   odom_topic (Odometry), status_topic (DiagnosticArray),
//             local_map_topic (PointCloud2, optional), TF odom_frame -> base_frame (optional).
// Service     ~/reset (std_srvs/Trigger).
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_srvs/srv/trigger.hpp>

// Header names differ between distributions (.h in Humble, .hpp in newer ones).
#if __has_include(<tf2/exceptions.hpp>)
#include <tf2/exceptions.hpp>
#else
#include <tf2/exceptions.h>
#endif
#if __has_include(<tf2_ros/buffer.hpp>)
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>
#else
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#endif

#include "hyflo/odometry.hpp"

namespace {

using Rot = std::array<double, 9>;  // row-major 3x3

Rot rotationFromQuaternion(double x, double y, double z, double w) {
  const double n = std::sqrt(x * x + y * y + z * z + w * w);
  if (n < 1e-12) return {1, 0, 0, 0, 1, 0, 0, 0, 1};
  x /= n; y /= n; z /= n; w /= n;
  return {1 - 2 * (y * y + z * z), 2 * (x * y - z * w),     2 * (x * z + y * w),
          2 * (x * y + z * w),     1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
          2 * (x * z - y * w),     2 * (y * z + x * w),     1 - 2 * (x * x + y * y)};
}

double yawFromQuaternion(double x, double y, double z, double w) {
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

const char* levelName(uint8_t l) { return l == 0 ? "OK" : l == 1 ? "WARN" : "ERROR"; }

}  // namespace

class HyfloNode : public rclcpp::Node {
 public:
  HyfloNode() : Node("hyflo_node") {
    loadParameters();

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    if (publish_tf_) tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 10);
    status_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(status_topic_, 10);
    if (publish_local_map_) map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(local_map_topic_, 1);

    // SensorDataQoS (best effort) connects to both reliable and best-effort publishers.
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        scan_topic_, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) { onScan(*m); });
    if (use_wheel_)
      wheel_sub_ = create_subscription<nav_msgs::msg::Odometry>(
          wheel_topic_, rclcpp::SensorDataQoS(),
          [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { onWheel(*m); });
    if (use_imu_)
      imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
          imu_topic_, rclcpp::SensorDataQoS(),
          [this](sensor_msgs::msg::Imu::ConstSharedPtr m) { onImu(*m); });

    reset_srv_ = create_service<std_srvs::srv::Trigger>(
        "~/reset", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                          std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          if (odo_) odo_->reset();
          pending_.clear();
          res->success = true;
          res->message = "HyFLO reset; waiting for the next scan";
          RCLCPP_INFO(get_logger(), "%s", res->message.c_str());
        });

    wait_timer_ = create_wall_timer(std::chrono::milliseconds(10), [this]() { tryProcess(); });
    if (publish_local_map_)
      map_timer_ = create_wall_timer(std::chrono::milliseconds(static_cast<int64_t>(local_map_period_ * 1000.0)),
                                     [this]() { publishMap(); });

    RCLCPP_INFO(get_logger(), "HyFLO: scan=%s wheel=%s imu=%s -> %s (%s -> %s, tf %s)", scan_topic_.c_str(),
                use_wheel_ ? wheel_topic_.c_str() : "off", use_imu_ ? imu_topic_.c_str() : "off",
                odom_topic_.c_str(), odom_frame_.c_str(), base_frame_.c_str(), publish_tf_ ? "on" : "off");
  }

 private:
  struct PendingScan {
    hyflo::LaserScan scan;
    std::chrono::steady_clock::time_point arrival;
  };

  // ------------------------------------------------------------ parameters
  double dparam(const std::string& n, double d) { return declare_parameter<double>(n, d); }
  bool bparam(const std::string& n, bool d) { return declare_parameter<bool>(n, d); }
  int iparam(const std::string& n, int d) { return static_cast<int>(declare_parameter<int64_t>(n, d)); }
  std::string sparam(const std::string& n, const std::string& d) { return declare_parameter<std::string>(n, d); }

  void loadParameters() {
    use_wheel_ = bparam("use_wheel", false);
    use_imu_ = bparam("use_imu", false);
    scan_topic_ = sparam("scan_topic", "/scan");
    wheel_topic_ = sparam("wheel_topic", "/wheel/odom");
    imu_topic_ = sparam("imu_topic", "/imu");
    odom_topic_ = sparam("odom_topic", "/hyflo/odom");
    status_topic_ = sparam("status_topic", "/hyflo/status");
    local_map_topic_ = sparam("local_map_topic", "/hyflo/local_map");
    odom_frame_ = sparam("odom_frame", "odom");
    base_frame_ = sparam("base_frame", "base_link");
    lidar_frame_ = sparam("lidar_frame", "");
    publish_tf_ = bparam("publish_tf", true);
    publish_local_map_ = bparam("publish_local_map", false);
    local_map_period_ = std::max(0.1, dparam("local_map_period", 1.0));

    scan_stamp_at_end_ = bparam("scan_stamp_at_end", false);
    assume_sweep_ = bparam("assume_sweep_if_no_time_increment", true);
    max_sensor_wait_ = dparam("max_sensor_wait", 0.05);
    wheel_from_pose_ = bparam("wheel_twist_from_pose", false);

    use_tf_extrinsic_ = bparam("use_tf_extrinsic", true);
    tf_wait_timeout_ = dparam("tf_wait_timeout", 5.0);
    lidar_x_ = dparam("lidar_x", 0.0);
    lidar_y_ = dparam("lidar_y", 0.0);
    lidar_yaw_ = dparam("lidar_yaw", 0.0);
    lidar_upside_down_ = bparam("lidar_upside_down", false);
    imu_use_tf_ = bparam("imu_use_tf", true);
    unused_cov_ = dparam("unused_covariance", 1e3);

    hyflo::Params& p = hp_;
    const std::string robot = sparam("hyflo.robot_model", "differential");
    p.robot_model = robot == "omni" ? hyflo::RobotModel::OMNI : hyflo::RobotModel::DIFFERENTIAL;
    if (robot != "omni" && robot != "differential")
      RCLCPP_WARN(get_logger(), "hyflo.robot_model '%s' unknown; using differential", robot.c_str());
    p.r_min = dparam("hyflo.r_min", -1.0);  // <= 0: take LaserScan.range_min
    p.r_max = dparam("hyflo.r_max", -1.0);  // <= 0: take LaserScan.range_max
    p.sigma_r = dparam("hyflo.sigma_r", p.sigma_r);
    p.d_iso = dparam("hyflo.d_iso", p.d_iso);
    p.d_edge = dparam("hyflo.d_edge", p.d_edge);
    p.k_edge = dparam("hyflo.k_edge", p.k_edge);
    p.v_reg = dparam("hyflo.v_reg", p.v_reg);
    const std::vector<double> masks = declare_parameter<std::vector<double>>("hyflo.masked_angles", std::vector<double>{});
    // Pairs with hi <= lo are placeholders (YAML cannot hold a typed empty list).
    for (size_t i = 0; i + 1 < masks.size(); i += 2)
      if (masks[i + 1] > masks[i]) p.masked_angles.emplace_back(masks[i], masks[i + 1]);

    const std::vector<double> q = declare_parameter<std::vector<double>>(
        "hyflo.q_acc", std::vector<double>{p.q_acc[0], p.q_acc[1], p.q_acc[2]});
    if (q.size() == 3) p.q_acc = hyflo::Vec3(q[0], q[1], q[2]);
    p.a_v = dparam("hyflo.a_v", p.a_v);
    p.b_v = dparam("hyflo.b_v", p.b_v);
    p.a_w = dparam("hyflo.a_w", p.a_w);
    p.b_w = dparam("hyflo.b_w", p.b_w);
    p.sigma_vy = dparam("hyflo.sigma_vy", p.sigma_vy);
    p.t_still = dparam("hyflo.t_still", p.t_still);
    p.sigma_gyro = dparam("hyflo.sigma_gyro", p.sigma_gyro);
    p.sample_max_age = dparam("hyflo.sample_max_age", p.sample_max_age);
    p.t_buffer = dparam("hyflo.t_buffer", p.t_buffer);

    p.enable_flow = bparam("hyflo.enable_flow", p.enable_flow);
    p.flow_model_to_frame = bparam("hyflo.flow_model_to_frame", p.flow_model_to_frame);
    p.n_pyr = iparam("hyflo.n_pyr", p.n_pyr);
    p.flow_max_iter = iparam("hyflo.flow_max_iter", p.flow_max_iter);
    p.lambda_d = dparam("hyflo.lambda_d", p.lambda_d);
    p.cauchy_c = dparam("hyflo.cauchy_c", p.cauchy_c);
    p.s_min = dparam("hyflo.s_min", p.s_min);
    p.n_min_flow = iparam("hyflo.n_min_flow", p.n_min_flow);
    p.flow_max_cond = dparam("hyflo.flow_max_cond", p.flow_max_cond);
    p.flow_max_diff = dparam("hyflo.flow_max_diff", p.flow_max_diff);

    p.enable_icp = bparam("hyflo.enable_icp", p.enable_icp);
    p.v_map = dparam("hyflo.v_map", p.v_map);
    p.n_max = iparam("hyflo.n_max", p.n_max);
    p.r_map = dparam("hyflo.r_map", p.r_map);
    p.tau0 = dparam("hyflo.tau0", p.tau0);
    p.tau_min = dparam("hyflo.tau_min", p.tau_min);
    p.delta_min = dparam("hyflo.delta_min", p.delta_min);
    p.r_n = dparam("hyflo.r_n", p.r_n);
    p.n_normal = iparam("hyflo.n_normal", p.n_normal);
    p.eps_line = dparam("hyflo.eps_line", p.eps_line);
    p.sigma_kin = dparam("hyflo.sigma_kin", p.sigma_kin);
    p.sigma_icp = dparam("hyflo.sigma_icp", p.sigma_icp);
    p.prior_dcs_phi = dparam("hyflo.prior_dcs_phi", p.prior_dcs_phi);
    p.prior_adapt_tau = dparam("hyflo.prior_adapt_tau", p.prior_adapt_tau);
    p.prior_adapt_c = dparam("hyflo.prior_adapt_c", p.prior_adapt_c);
    p.n_icp = iparam("hyflo.n_icp", p.n_icp);
    p.eps_icp = dparam("hyflo.eps_icp", p.eps_icp);

    p.lambda_deg = dparam("hyflo.lambda_deg", p.lambda_deg);
    p.gamma_cov = dparam("hyflo.gamma_cov", p.gamma_cov);
    p.gamma_deg = dparam("hyflo.gamma_deg", p.gamma_deg);
    p.young_map_frames = iparam("hyflo.young_map_frames", p.young_map_frames);
    p.young_map_gain = dparam("hyflo.young_map_gain", p.young_map_gain);

    p.r_inlier_min = dparam("hyflo.r_inlier_min", p.r_inlier_min);
    p.n_corr_min = iparam("hyflo.n_corr_min", p.n_corr_min);
    p.rms_max = dparam("hyflo.rms_max", p.rms_max);
    p.gamma_fb = dparam("hyflo.gamma_fb", p.gamma_fb);
    p.n_reset = iparam("hyflo.n_reset", p.n_reset);
    p.n_init = iparam("hyflo.n_init", p.n_init);
    p.csm_enable = bparam("hyflo.csm_enable", p.csm_enable);
    p.csm_dxy = dparam("hyflo.csm_dxy", p.csm_dxy);
    p.csm_dtheta = dparam("hyflo.csm_dtheta", p.csm_dtheta);
    p.csm_min_score = dparam("hyflo.csm_min_score", p.csm_min_score);
    p.n_deg_skip = iparam("hyflo.n_deg_skip", p.n_deg_skip);
  }

  // ------------------------------------------------------------- time base
  // Times handed to the core are seconds since the first message, which keeps
  // full nanosecond precision in doubles.
  double toSec(const builtin_interfaces::msg::Time& s) {
    const int64_t ns = rclcpp::Time(s).nanoseconds();
    if (!origin_set_) {
      origin_ns_ = ns;
      origin_set_ = true;
    }
    return static_cast<double>(ns - origin_ns_) * 1e-9;
  }
  rclcpp::Time toStamp(double t) const {
    return rclcpp::Time(origin_ns_ + static_cast<int64_t>(std::llround(t * 1e9)), get_clock()->get_clock_type());
  }

  // ------------------------------------------------------------- extrinsics
  bool lookup(const std::string& target, const std::string& source, geometry_msgs::msg::TransformStamped* out) {
    try {
      *out = tf_buffer_->lookupTransform(target, source, tf2::TimePointZero, std::chrono::milliseconds(50));
      return true;
    } catch (const tf2::TransformException& e) {
      last_tf_error_ = e.what();
      return false;
    }
  }

  // Creates the odometry once the lidar mounting is known (TF or parameters).
  bool initOdometry(const sensor_msgs::msg::LaserScan& m) {
    const std::string frame = lidar_frame_.empty() ? m.header.frame_id : lidar_frame_;
    double x = lidar_x_, y = lidar_y_, yaw = lidar_yaw_;
    bool mirror = lidar_upside_down_;
    if (use_tf_extrinsic_) {
      if (tf_wait_start_ == std::chrono::steady_clock::time_point()) tf_wait_start_ = std::chrono::steady_clock::now();
      geometry_msgs::msg::TransformStamped tf;
      if (lookup(base_frame_, frame, &tf)) {
        const auto& r = tf.transform.rotation;
        const Rot R = rotationFromQuaternion(r.x, r.y, r.z, r.w);
        x = tf.transform.translation.x;
        y = tf.transform.translation.y;
        yaw = std::atan2(R[3], R[0]);  // lidar x axis projected on the base plane
        // Mirrored when the lidar y axis points opposite to base_z x lidar_x.
        mirror = (R[1] * -std::sin(yaw) + R[4] * std::cos(yaw)) < 0.0;
        if (std::fabs(R[8]) < 0.98)
          RCLCPP_WARN(get_logger(), "lidar frame %s is tilted %.1f deg from the base plane; HyFLO assumes a level scan",
                      frame.c_str(), std::acos(std::min(1.0, std::fabs(R[8]))) * 180.0 / hyflo::kPi);
      } else {
        const double waited = std::chrono::duration<double>(std::chrono::steady_clock::now() - tf_wait_start_).count();
        if (waited < tf_wait_timeout_) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "waiting for TF %s -> %s: %s", base_frame_.c_str(),
                               frame.c_str(), last_tf_error_.c_str());
          return false;
        }
        RCLCPP_WARN(get_logger(), "no TF %s -> %s after %.1f s; using lidar_x/lidar_y/lidar_yaw parameters",
                    base_frame_.c_str(), frame.c_str(), tf_wait_timeout_);
      }
    }
    mirror_scan_ = mirror;
    hyflo::Params p = hp_;
    p.T_BL = hyflo::SE2(x, y, yaw);
    if (p.r_min <= 0.0) p.r_min = std::max(0.0, static_cast<double>(m.range_min));
    if (p.r_max <= 0.0) p.r_max = m.range_max > 0.0f ? m.range_max : 30.0;
    odo_ = std::make_unique<hyflo::Odometry>(p);
    RCLCPP_INFO(get_logger(), "lidar %s at (%.3f, %.3f, %.1f deg)%s, range [%.2f, %.2f] m", frame.c_str(), x, y,
                yaw * 180.0 / hyflo::kPi, mirror ? ", mirrored (upside down)" : "", p.r_min, p.r_max);
    return true;
  }

  // --------------------------------------------------------------- inputs
  hyflo::LaserScan convertScan(const sensor_msgs::msg::LaserScan& m) {
    hyflo::LaserScan s;
    const int n = static_cast<int>(m.ranges.size());
    const double stamp = toSec(m.header.stamp);
    double inc = m.angle_increment;
    double amin = m.angle_min;
    double dt = m.time_increment;
    if (dt == 0.0 && assume_sweep_ && m.scan_time > 0.0f) dt = m.scan_time * std::fabs(inc) / (2.0 * hyflo::kPi);

    s.ranges.assign(m.ranges.begin(), m.ranges.end());
    std::vector<double> bt(n);
    for (int i = 0; i < n; ++i) bt[i] = stamp + i * dt;
    if (scan_stamp_at_end_ && n > 0) {
      const double shift = bt[n - 1] - stamp;
      for (double& t : bt) t -= shift;
    }
    if (inc < 0.0 && n > 0) {  // the core expects increasing angles
      amin = amin + (n - 1) * inc;
      inc = -inc;
      std::reverse(s.ranges.begin(), s.ranges.end());
      std::reverse(bt.begin(), bt.end());
    }
    if (mirror_scan_ && n > 0) {  // upside-down mounting: angle -> -angle
      amin = -(amin + (n - 1) * inc);
      std::reverse(s.ranges.begin(), s.ranges.end());
      std::reverse(bt.begin(), bt.end());
    }
    s.angle_min = amin;
    s.angle_increment = inc;
    if (n > 0 && dt != 0.0) {
      s.t_start = std::min(bt.front(), bt.back());
      s.t_end = std::max(bt.front(), bt.back());
      s.beam_times = std::move(bt);
    } else {
      s.t_start = s.t_end = stamp;
    }
    return s;
  }

  void onScan(const sensor_msgs::msg::LaserScan& m) {
    if (!odo_ && !initOdometry(m)) return;
    pending_.push_back({convertScan(m), std::chrono::steady_clock::now()});
    tryProcess();
  }

  void onWheel(const nav_msgs::msg::Odometry& m) {
    const double t = toSec(m.header.stamp);
    hyflo::WheelSample w;
    w.t = t;
    if (wheel_from_pose_) {
      const auto& q = m.pose.pose.orientation;
      const double yaw = yawFromQuaternion(q.x, q.y, q.z, q.w);
      const double px = m.pose.pose.position.x, py = m.pose.pose.position.y;
      const bool have = have_last_wheel_pose_;
      const double dt = t - last_wheel_pose_[3];
      const std::array<double, 4> prev = last_wheel_pose_;
      last_wheel_pose_ = {px, py, yaw, t};
      have_last_wheel_pose_ = true;
      if (!have || dt <= 1e-6) return;
      const double c = std::cos(prev[2]), s = std::sin(prev[2]);
      const double dx = px - prev[0], dy = py - prev[1];
      w.vx = (c * dx + s * dy) / dt;
      w.vy = (-s * dx + c * dy) / dt;
      w.wz = std::remainder(yaw - prev[2], 2.0 * hyflo::kPi) / dt;
    } else {
      if (!m.child_frame_id.empty() && m.child_frame_id != base_frame_ && !warned_wheel_frame_) {
        RCLCPP_WARN(get_logger(), "wheel odometry twist is in '%s', expected '%s'; it is used without transformation",
                    m.child_frame_id.c_str(), base_frame_.c_str());
        warned_wheel_frame_ = true;
      }
      w.vx = m.twist.twist.linear.x;
      w.vy = m.twist.twist.linear.y;
      w.wz = m.twist.twist.angular.z;
    }
    last_wheel_t_ = std::max(last_wheel_t_, t);
    last_wheel_wall_ = std::chrono::steady_clock::now();
    if (odo_) odo_->addWheel(w);
    tryProcess();
  }

  void onImu(const sensor_msgs::msg::Imu& m) {
    if (!imu_rot_ready_) {
      bool resolved = !imu_use_tf_ || m.header.frame_id.empty() || m.header.frame_id == base_frame_;
      if (!resolved) {
        geometry_msgs::msg::TransformStamped tf;
        if (lookup(base_frame_, m.header.frame_id, &tf)) {
          const auto& r = tf.transform.rotation;
          imu_rot_ = rotationFromQuaternion(r.x, r.y, r.z, r.w);
          resolved = true;
          RCLCPP_INFO(get_logger(), "IMU frame %s resolved through TF", m.header.frame_id.c_str());
        } else {
          if (imu_wait_start_ == std::chrono::steady_clock::time_point()) imu_wait_start_ = std::chrono::steady_clock::now();
          const double waited = std::chrono::duration<double>(std::chrono::steady_clock::now() - imu_wait_start_).count();
          if (waited < tf_wait_timeout_) return;
          RCLCPP_WARN(get_logger(), "no TF %s -> %s; assuming the IMU is aligned with the base", base_frame_.c_str(),
                      m.header.frame_id.c_str());
          resolved = true;
        }
      }
      imu_rot_ready_ = resolved;
    }
    const auto& w = m.angular_velocity;
    hyflo::ImuSample s;
    s.t = toSec(m.header.stamp);
    s.wz = imu_rot_[6] * w.x + imu_rot_[7] * w.y + imu_rot_[8] * w.z;  // z row of R_base_imu * omega
    last_imu_t_ = std::max(last_imu_t_, s.t);
    last_imu_wall_ = std::chrono::steady_clock::now();
    if (odo_) odo_->addImu(s);
    tryProcess();
  }

  // A scan is processed once the aiding sensors have reached its end time, or
  // after max_sensor_wait (so a silent sensor cannot stall the odometry).
  void tryProcess() {
    const auto now = std::chrono::steady_clock::now();
    while (!pending_.empty() && odo_) {
      const PendingScan& ps = pending_.front();
      const bool wheel_ready = !use_wheel_ || last_wheel_t_ >= ps.scan.t_end;
      const bool imu_ready = !use_imu_ || last_imu_t_ >= ps.scan.t_end;
      const double waited = std::chrono::duration<double>(now - ps.arrival).count();
      if (!(wheel_ready && imu_ready) && waited < max_sensor_wait_) return;
      if (!(wheel_ready && imu_ready)) warnStaleSensors(now);
      process(ps.scan);
      pending_.pop_front();
    }
  }

  void warnStaleSensors(std::chrono::steady_clock::time_point now) {
    auto age = [now](std::chrono::steady_clock::time_point t) {
      return t == std::chrono::steady_clock::time_point() ? 1e9 : std::chrono::duration<double>(now - t).count();
    };
    if (use_wheel_ && age(last_wheel_wall_) > 1.0)
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "use_wheel is true but no %s message for 1 s",
                           wheel_topic_.c_str());
    if (use_imu_ && age(last_imu_wall_) > 1.0)
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "use_imu is true but no %s message for 1 s",
                           imu_topic_.c_str());
  }

  // -------------------------------------------------------------- outputs
  void process(const hyflo::LaserScan& scan) {
    hyflo::OdometryOutput o;
    if (!odo_->processScan(scan, &o)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "scan dropped (out of order or empty)");
      return;
    }
    const rclcpp::Time stamp = toStamp(o.stamp);
    publishStatus(o, stamp);  // before the odometry, so loggers can pair them by stamp
    publishOdometry(o, stamp);
    ++frames_;
    total_ms_ += o.diag.t_total_ms;
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 10000, "%d scans, %.2f ms/scan, status %s, map %d points",
                         frames_, total_ms_ / frames_, hyflo::toString(o.status), static_cast<int>(o.diag.map_points));
  }

  // HyFLO covariances are 3x3 over (x, y, yaw); nav_msgs uses 6x6 over (x, y, z, roll, pitch, yaw).
  void fillCovariance(const hyflo::Mat3& m, std::array<double, 36>* c) const {
    c->fill(0.0);
    const int idx[3] = {0, 1, 5};
    for (int a = 0; a < 3; ++a)
      for (int b = 0; b < 3; ++b) (*c)[idx[a] * 6 + idx[b]] = m(a, b);
    (*c)[2 * 6 + 2] = (*c)[3 * 6 + 3] = (*c)[4 * 6 + 4] = unused_cov_;
  }

  void publishOdometry(const hyflo::OdometryOutput& o, const rclcpp::Time& stamp) {
    nav_msgs::msg::Odometry od;
    od.header.stamp = stamp;
    od.header.frame_id = odom_frame_;
    od.child_frame_id = base_frame_;
    od.pose.pose.position.x = o.pose.x;
    od.pose.pose.position.y = o.pose.y;
    od.pose.pose.orientation.z = std::sin(0.5 * o.pose.theta);
    od.pose.pose.orientation.w = std::cos(0.5 * o.pose.theta);
    // pose_cov is a body-frame (right) perturbation; nav_msgs expects it in odom_frame.
    hyflo::Mat3 J = hyflo::Mat3::identity();
    const double c = std::cos(o.pose.theta), s = std::sin(o.pose.theta);
    J(0, 0) = c; J(0, 1) = -s; J(1, 0) = s; J(1, 1) = c;
    std::array<double, 36> cov;
    fillCovariance(hyflo::transformCovariance(J, o.pose_cov), &cov);
    std::copy(cov.begin(), cov.end(), od.pose.covariance.begin());
    od.twist.twist.linear.x = o.twist[0];
    od.twist.twist.linear.y = o.twist[1];
    od.twist.twist.angular.z = o.twist[2];
    fillCovariance(o.twist_cov, &cov);
    std::copy(cov.begin(), cov.end(), od.twist.covariance.begin());
    odom_pub_->publish(od);

    if (tf_broadcaster_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header = od.header;
      tf.child_frame_id = base_frame_;
      tf.transform.translation.x = o.pose.x;
      tf.transform.translation.y = o.pose.y;
      tf.transform.rotation = od.pose.pose.orientation;
      tf_broadcaster_->sendTransform(tf);
    }
  }

  void publishStatus(const hyflo::OdometryOutput& o, const rclcpp::Time& stamp) {
    using diagnostic_msgs::msg::DiagnosticStatus;
    DiagnosticStatus st;
    st.name = "hyflo";
    st.hardware_id = base_frame_;
    switch (o.status) {
      case hyflo::Status::INITIALIZING:
      case hyflo::Status::OK:
      case hyflo::Status::DEGENERATE_AIDED:
        st.level = DiagnosticStatus::OK;
        break;
      case hyflo::Status::DEGENERATE:
      case hyflo::Status::FLOW_ONLY:
      case hyflo::Status::PRIOR_ONLY:
        st.level = DiagnosticStatus::WARN;
        break;
      default:
        st.level = DiagnosticStatus::ERROR;
        break;
    }
    st.message = hyflo::toString(o.status);
    const hyflo::Diagnostics& d = o.diag;
    auto kv = [&st](const std::string& k, const std::string& v) {
      diagnostic_msgs::msg::KeyValue e;
      e.key = k;
      e.value = v;
      st.values.push_back(e);
    };
    auto num = [](double v) {
      char b[32];
      std::snprintf(b, sizeof(b), "%.4g", v);
      return std::string(b);
    };
    kv("status", hyflo::toString(o.status));
    kv("level", levelName(st.level));
    kv("degenerate", o.degenerate ? "true" : "false");
    kv("min_eigen", num(d.min_eigen));
    kv("valid_ratio", num(d.valid_ratio));
    kv("flow_ran", d.flow_ran ? "true" : "false");
    kv("flow_inlier_ratio", num(d.flow_inlier_ratio));
    kv("icp_inlier_ratio", num(d.icp_inlier_ratio));
    kv("icp_correspondences", std::to_string(d.icp_correspondences));
    kv("icp_rms_m", num(d.icp_rms));
    kv("icp_iterations", std::to_string(d.icp_iterations));
    kv("tau_m", num(d.tau));
    kv("flow_icp_inconsistent", d.flow_icp_inconsistent ? "true" : "false");
    kv("prior_inconsistent", d.prior_inconsistent ? "true" : "false");
    kv("prior_weight_min", num(d.prior_weight_min));
    kv("prior_inflation_max", num(d.prior_inflation_max));
    kv("csm_used", d.csm_used ? "true" : "false");
    kv("map_points", std::to_string(d.map_points));
    kv("time_m1_ms", num(d.t_m1_ms));
    kv("time_m3_ms", num(d.t_m3_ms));
    kv("time_m4_ms", num(d.t_m4_ms));
    kv("time_total_ms", num(d.t_total_ms));
    kv("dropped_scans", std::to_string(odo_->droppedScans()));
    diagnostic_msgs::msg::DiagnosticArray arr;
    arr.header.stamp = stamp;
    arr.status.push_back(st);
    status_pub_->publish(arr);
  }

  void publishMap() {
    if (!odo_ || !map_pub_ || map_pub_->get_subscription_count() == 0) return;
    const std::vector<hyflo::Vec2> pts = odo_->localMap().points();
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = now();
    cloud.header.frame_id = odom_frame_;
    sensor_msgs::PointCloud2Modifier mod(cloud);
    mod.setPointCloud2FieldsByString(1, "xyz");
    mod.resize(pts.size());
    sensor_msgs::PointCloud2Iterator<float> ix(cloud, "x"), iy(cloud, "y"), iz(cloud, "z");
    for (const hyflo::Vec2& p : pts) {
      *ix = static_cast<float>(p.x);
      *iy = static_cast<float>(p.y);
      *iz = 0.0f;
      ++ix; ++iy; ++iz;
    }
    map_pub_->publish(cloud);
  }

  // --------------------------------------------------------------- state
  hyflo::Params hp_;
  std::unique_ptr<hyflo::Odometry> odo_;

  bool use_wheel_ = false, use_imu_ = false;
  std::string scan_topic_, wheel_topic_, imu_topic_, odom_topic_, status_topic_, local_map_topic_;
  std::string odom_frame_, base_frame_, lidar_frame_;
  bool publish_tf_ = true, publish_local_map_ = false;
  double local_map_period_ = 1.0;
  bool scan_stamp_at_end_ = false, assume_sweep_ = true, wheel_from_pose_ = false;
  double max_sensor_wait_ = 0.05;
  bool use_tf_extrinsic_ = true, lidar_upside_down_ = false, imu_use_tf_ = true;
  double tf_wait_timeout_ = 5.0, lidar_x_ = 0.0, lidar_y_ = 0.0, lidar_yaw_ = 0.0, unused_cov_ = 1e3;

  bool origin_set_ = false;
  int64_t origin_ns_ = 0;
  bool mirror_scan_ = false;
  std::deque<PendingScan> pending_;
  double last_wheel_t_ = -std::numeric_limits<double>::infinity();
  double last_imu_t_ = -std::numeric_limits<double>::infinity();
  std::chrono::steady_clock::time_point last_wheel_wall_, last_imu_wall_, tf_wait_start_, imu_wait_start_;
  std::array<double, 4> last_wheel_pose_{{0, 0, 0, 0}};
  bool have_last_wheel_pose_ = false, warned_wheel_frame_ = false;
  Rot imu_rot_{{1, 0, 0, 0, 1, 0, 0, 0, 1}};
  bool imu_rot_ready_ = false;
  std::string last_tf_error_;
  int frames_ = 0;
  double total_ms_ = 0.0;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr status_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr wait_timer_, map_timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<HyfloNode>());
  rclcpp::shutdown();
  return 0;
}
