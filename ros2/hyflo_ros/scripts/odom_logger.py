#!/usr/bin/env python3
"""Record nav_msgs/Odometry topics to "t x y theta status" text files for
hyflo/tools/plot_report.py and eval_traj.py.

  ros2 run hyflo_ros odom_logger.py --ros-args \
      -p topics:="['/hyflo/odom', '/wheel/odom']" -p out_dir:=/tmp/hyflo_run

One file per topic (slashes become underscores). For the topic named by
status_odom_topic, the HyFLO status from status_topic is written as the 5th column.
Stop with Ctrl-C; files are flushed on every line.
"""
import math
import os

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

try:
    from rclpy.executors import ExternalShutdownException
except ImportError:  # older distros only raise KeyboardInterrupt
    class ExternalShutdownException(Exception):
        pass


class OdomLogger(Node):
    def __init__(self):
        super().__init__("odom_logger")
        topics = self.declare_parameter("topics", ["/hyflo/odom", "/wheel/odom"]).value
        out_dir = self.declare_parameter("out_dir", "hyflo_run").value
        self.status_odom = self.declare_parameter("status_odom_topic", "/hyflo/odom").value
        status_topic = self.declare_parameter("status_topic", "/hyflo/status").value
        os.makedirs(out_dir, exist_ok=True)
        self.status = {}
        self.pending = {}
        self.files = {}
        for t in topics:
            path = os.path.join(out_dir, t.strip("/").replace("/", "_") + ".txt")
            f = open(path, "w")
            f.write("# t x y theta status  (%s)\n" % t)
            self.files[t] = f
            self.create_subscription(Odometry, t, lambda m, t=t: self.on_odom(t, m), qos_profile_sensor_data)
            self.get_logger().info("recording %s -> %s" % (t, path))
        self.create_subscription(DiagnosticArray, status_topic, self.on_status, 10)

    @staticmethod
    def stamp(h):
        return h.stamp.sec + h.stamp.nanosec * 1e-9

    def on_status(self, msg):
        for s in msg.status:
            if s.name == "hyflo":
                key = round(self.stamp(msg.header), 6)
                if key in self.pending:  # odometry arrived first
                    self.write(*self.pending.pop(key), s.message)
                else:
                    self.status[key] = s.message

    def write(self, topic, t, x, y, yaw, st):
        f = self.files[topic]
        f.write("%.6f %.6f %.6f %.6f %s\n" % (t, x, y, yaw, st))
        f.flush()

    def on_odom(self, topic, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        t = self.stamp(m.header)
        row = (topic, t, m.pose.pose.position.x, m.pose.pose.position.y, yaw)
        if topic != self.status_odom:
            self.write(*row, "-")
            return
        key = round(t, 6)
        if key in self.status:  # status arrived first
            self.write(*row, self.status.pop(key))
        else:
            self.pending[key] = row
        # status and odometry travel on different topics, so either may come first;
        # anything still unpaired after a while is written without a status
        for stale in [k for k in self.pending if k < key - 1.0]:
            self.write(*self.pending.pop(stale), "-")
        if len(self.status) > 1000:
            self.status.clear()

    def flush_pending(self):
        for key in sorted(self.pending):
            self.write(*self.pending[key], "-")
        self.pending.clear()


def main():
    rclpy.init()
    node = OdomLogger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):  # Jazzy raises the latter on Ctrl-C
        pass
    node.flush_pending()
    for f in node.files.values():
        f.close()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
