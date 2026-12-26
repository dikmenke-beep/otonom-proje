"""SLAM (slam_toolbox, haritalama modu). bringup acikken calistir.

  ros2 launch robot_bringup slam.launch.py
Haritayi kaydet (ayri terminal):
  ros2 run nav2_map_server map_saver_cli -f ~/maps/sinif
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    params = os.path.join(get_package_share_directory('robot_bringup'), 'config', 'slam.yaml')
    slam_launch = os.path.join(get_package_share_directory('slam_toolbox'),
                               'launch', 'online_async_launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(slam_launch),
            launch_arguments={'slam_params_file': params, 'use_sim_time': 'false'}.items()),
    ])
