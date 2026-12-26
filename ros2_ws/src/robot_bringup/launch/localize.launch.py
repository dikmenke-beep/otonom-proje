"""Kayitli haritada KONUM BULMA (slam_toolbox localization modu). bringup acikken calistir.

Haritayi once seri hale getir (haritalama acikken, bir kere):
  ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '/home/robot/maps/sinif'}"
Sonra her seferinde:
  ros2 launch robot_bringup localize.launch.py            # harita: ~/maps/sinif
  ros2 launch robot_bringup localize.launch.py map:=/home/robot/maps/baska
Robotu haritalamaya BASLADIGIN noktaya ve yone koy (map_start_at_dock). Kaymissa RViz'de
"2D Pose Estimate" ile duzelt.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    base = os.path.join(get_package_share_directory('robot_bringup'), 'config', 'slam.yaml')
    map_arg = DeclareLaunchArgument('map', default_value=os.path.expanduser('~/maps/sinif'),
                                    description='serialize_map ile kaydedilen dosya (uzantisiz)')
    params = RewrittenYaml(
        source_file=base, root_key='', convert_types=True,
        param_rewrites={'mode': 'localization',
                        'map_file_name': LaunchConfiguration('map'),
                        'map_start_at_dock': 'true'})
    loc_launch = os.path.join(get_package_share_directory('slam_toolbox'),
                              'launch', 'localization_launch.py')
    return LaunchDescription([
        map_arg,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(loc_launch),
            launch_arguments={'slam_params_file': params, 'use_sim_time': 'false'}.items()),
    ])
