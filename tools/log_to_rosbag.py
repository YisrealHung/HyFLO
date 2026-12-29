#!/usr/bin/env python3
"""Convert a HyFLO text log (SCAN / WHEEL / IMU records) into a ROS 2 bag (sqlite3).

Needs a sourced ROS 2 environment (rosbag2_py). Topics written:
  /scan (sensor_msgs/LaserScan, stamped at the first beam, recorded at the last beam)
  /wheel/odom (nav_msgs/Odometry, twist in base_link)
  /imu (sensor_msgs/Imu, angular_velocity.z only)

usage: log_to_rosbag.py in_log.txt out_bag_dir [--t0 100] [--r-min 0.15] [--r-max 12]
                        [--frame-lidar laser] [--frame-base base_link]
The log time is shifted by --t0 so that no stamp is zero.
"""
import argparse
import math
import os
import shutil

import rosbag2_py
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Imu, LaserScan


def stamp(t):
    ns = int(round(t * 1e9))
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000), ns


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log")
    ap.add_argument("out")
    ap.add_argument("--t0", type=float, default=100.0)
    ap.add_argument("--r-min", type=float, default=0.15)
    ap.add_argument("--r-max", type=float, default=12.0)
    ap.add_argument("--frame-lidar", default="laser")
    ap.add_argument("--frame-base", default="base_link")
    a = ap.parse_args()

    if os.path.exists(a.out):
        shutil.rmtree(a.out)
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=a.out, storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("", ""))
    for i, (name, typ) in enumerate((("/scan", "sensor_msgs/msg/LaserScan"),
                                     ("/wheel/odom", "nav_msgs/msg/Odometry"),
                                     ("/imu", "sensor_msgs/msg/Imu"))):
        try:  # Jazzy and later take an id
            meta = rosbag2_py.TopicMetadata(id=i, name=name, type=typ, serialization_format="cdr")
        except TypeError:  # Humble
            meta = rosbag2_py.TopicMetadata(name=name, type=typ, serialization_format="cdr")
        writer.create_topic(meta)

    n = {"scan": 0, "wheel": 0, "imu": 0}
    with open(a.log) as f:
        for line in f:
            tok = line.split()
            if not tok or tok[0].startswith("#"):
                continue
            if tok[0] == "SCAN":
                t0, t1, amin, inc, cnt = float(tok[1]), float(tok[2]), float(tok[3]), float(tok[4]), int(tok[5])
                m = LaserScan()
                m.header.stamp, _ = stamp(t0 + a.t0)
                m.header.frame_id = a.frame_lidar
                m.angle_min = amin
                m.angle_increment = inc
                m.angle_max = amin + inc * (cnt - 1)
                m.time_increment = (t1 - t0) / (cnt - 1)
                m.scan_time = m.time_increment * cnt
                m.range_min = a.r_min
                m.range_max = a.r_max
                m.ranges = [float(v) if v != "nan" else math.nan for v in tok[6:6 + cnt]]
                _, ns = stamp(t1 + a.t0)
                writer.write("/scan", serialize_message(m), ns)
                n["scan"] += 1
            elif tok[0] == "WHEEL":
                t, vx, vy, wz = (float(v) for v in tok[1:5])
                m = Odometry()
                m.header.stamp, ns = stamp(t + a.t0)
                m.header.frame_id = "odom"
                m.child_frame_id = a.frame_base
                m.twist.twist.linear.x = vx
                m.twist.twist.linear.y = vy
                m.twist.twist.angular.z = wz
                writer.write("/wheel/odom", serialize_message(m), ns)
                n["wheel"] += 1
            elif tok[0] == "IMU":
                t, wz = float(tok[1]), float(tok[2])
                m = Imu()
                m.header.stamp, ns = stamp(t + a.t0)
                m.header.frame_id = a.frame_base
                m.orientation_covariance[0] = -1.0
                m.angular_velocity.z = wz
                writer.write("/imu", serialize_message(m), ns)
                n["imu"] += 1
    del writer
    print("wrote %s: %s" % (a.out, n))


if __name__ == "__main__":
    main()
