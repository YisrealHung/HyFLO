# Third-party notices

The HyFLO core library, tests and tools use only the C++17 standard library.
No third-party source code is included or linked. The Python helper scripts in
`tools/` use the Python standard library only.

## Algorithm references

The M3 range-flow stage uses the range flow constraint published in the
following paper. This is a citation of the method; no code from the authors'
GPLv3 implementation (`rf2o_laser_odometry`) is included or linked.

- M. Jaimez, J. G. Monroy, J. Gonzalez-Jimenez, "Planar Odometry from a Radial
  Laser Scanner. A Range Flow-based Approach," IEEE International Conference on
  Robotics and Automation (ICRA), 2016.

## ROS 2 package (`ros2/hyflo_ros`)

The node links against, but does not include or modify, the following ROS 2
packages. When distributing binaries of the node, ship their license texts.

| Package | License |
| --- | --- |
| rclcpp, rclpy, launch, launch_ros | Apache-2.0 |
| sensor_msgs, nav_msgs, geometry_msgs, diagnostic_msgs, std_srvs | Apache-2.0 |
| tf2, tf2_ros | BSD-3-Clause |

Licenses as published by the ROS 2 project; confirm against the package.xml of
the installed distribution (Humble / Jazzy) before release.
