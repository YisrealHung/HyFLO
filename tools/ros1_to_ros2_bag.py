#!/usr/bin/env python3
"""Convert selected topics of a ROS 1 bag into a ROS 2 bag (sqlite3), without any ROS 1 install.

Needs a sourced ROS 2 environment (rosbag2_py) and tools/ros1bag.py next to this file.
Supported types: sensor_msgs/LaserScan, nav_msgs/Odometry, sensor_msgs/Imu.
Header stamps are kept as recorded; the bag record time is the ROS 1 receive time.
/tf is deliberately not converted by default: replaying the recorded odom->base TF would
collide with the TF that hyflo_node publishes.

usage: ros1_to_ros2_bag.py in.bag out_bag_dir /eve/scan /eve/odom /eve/imu/data
"""
import os
import shutil
import sys

import rosbag2_py
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Imu, LaserScan

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ros1bag as rb  # noqa: E402

TYPES = {
    "sensor_msgs/LaserScan": ("sensor_msgs/msg/LaserScan", rb.decode_laserscan),
    "nav_msgs/Odometry": ("nav_msgs/msg/Odometry", rb.decode_odometry),
    "sensor_msgs/Imu": ("sensor_msgs/msg/Imu", rb.decode_imu),
}


def stamp(t):
    ns = int(round(t * 1e9))
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


def fill_header(h, d):
    h.stamp = stamp(d["stamp"])
    h.frame_id = d["frame_id"]


def build(typ, m):
    if typ == "sensor_msgs/LaserScan":
        o = LaserScan()
        fill_header(o.header, m["header"])
        o.angle_min, o.angle_max, o.angle_increment = m["angle_min"], m["angle_max"], m["angle_increment"]
        o.time_increment, o.scan_time = m["time_increment"], m["scan_time"]
        o.range_min, o.range_max = m["range_min"], m["range_max"]
        o.ranges, o.intensities = m["ranges"], m["intensities"]
    elif typ == "nav_msgs/Odometry":
        o = Odometry()
        fill_header(o.header, m["header"])
        o.child_frame_id = m["child_frame_id"]
        p, q = m["pose"]["p"], m["pose"]["q"]
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = p
        o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = q
        o.pose.covariance = m["pose_cov"]
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = m["linear"]
        o.twist.twist.angular.x, o.twist.twist.angular.y, o.twist.twist.angular.z = m["angular"]
        o.twist.covariance = m["twist_cov"]
    else:
        o = Imu()
        fill_header(o.header, m["header"])
        o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w = m["orientation"]
        o.orientation_covariance = m["orientation_cov"]
        o.angular_velocity.x, o.angular_velocity.y, o.angular_velocity.z = m["angular_velocity"]
        o.angular_velocity_covariance = m["angular_velocity_cov"]
        o.linear_acceleration.x, o.linear_acceleration.y, o.linear_acceleration.z = m["linear_acceleration"]
    return o


def main():
    if len(sys.argv) < 4:
        raise SystemExit(__doc__)
    src, dst, topics = sys.argv[1], sys.argv[2], sys.argv[3:]
    bag = rb.Bag(src)
    msgs = []
    for topic, typ, t, raw in bag.messages(set(topics)):
        if typ not in TYPES:
            raise SystemExit("unsupported type %s on %s" % (typ, topic))
        msgs.append((t, topic, typ, raw))
    msgs.sort(key=lambda x: x[0])

    if os.path.exists(dst):
        shutil.rmtree(dst)
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=dst, storage_id="sqlite3"), rosbag2_py.ConverterOptions("", ""))
    done = {}
    for t, topic, typ, raw in msgs:
        if topic not in done:
            ros2_type = TYPES[typ][0]
            try:  # Jazzy and later take an id
                meta = rosbag2_py.TopicMetadata(id=len(done), name=topic, type=ros2_type, serialization_format="cdr")
            except TypeError:  # Humble
                meta = rosbag2_py.TopicMetadata(name=topic, type=ros2_type, serialization_format="cdr")
            w.create_topic(meta)
            done[topic] = 0
        w.write(topic, serialize_message(build(typ, TYPES[typ][1](raw))), int(round(t * 1e9)))
        done[topic] += 1
    del w
    print("wrote %s: %s" % (dst, done))


if __name__ == "__main__":
    main()
