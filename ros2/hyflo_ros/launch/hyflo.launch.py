from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = LaunchConfiguration("config")
    use_sim_time = LaunchConfiguration("use_sim_time")
    return LaunchDescription([
        DeclareLaunchArgument(
            "config",
            default_value=PathJoinSubstitution([FindPackageShare("hyflo_ros"), "config", "hyflo.yaml"]),
            description="HyFLO parameter file"),
        DeclareLaunchArgument("use_sim_time", default_value="false", description="Use /clock (bag playback)"),
        Node(
            package="hyflo_ros",
            executable="hyflo_node",
            name="hyflo_node",
            output="screen",
            parameters=[config, {"use_sim_time": use_sim_time}],
        ),
    ])
