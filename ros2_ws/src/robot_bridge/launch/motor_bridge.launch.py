import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("robot_bridge"), "config", "motor_bridge.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="/dev/arduino"),
        DeclareLaunchArgument("dry_run", default_value="false"),
        Node(
            package="robot_bridge",
            executable="motor_bridge",
            name="motor_bridge",
            output="screen",
            parameters=[cfg, {
                "port": ParameterValue(LaunchConfiguration("port"), value_type=str),
                "dry_run": ParameterValue(LaunchConfiguration("dry_run"), value_type=bool),
            }],
        ),
    ])
