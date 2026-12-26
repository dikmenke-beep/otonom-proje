"""Nav2 (gercek robot). bringup ve slam acikken calistir.

  ros2 launch robot_bringup nav.launch.py
Hedef gonder:  ros2 run robot_bringup nav_goal --ahead 1.0

robot_radius, config/robot_params.yaml'daki robot olculerinden hesaplanir:
  robot_radius = yarim kosegen + 2 cm pay ; durdurma bolgesi = robot_radius + 5 cm
"""
import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import LogInfo
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def robot_radius(share):
    with open(os.path.join(share, 'config', 'robot_params.yaml')) as f:
        robot = yaml.safe_load(f)['robot']
    return round(0.5 * math.hypot(robot['length'], robot['width']) + 0.02, 3)


def generate_launch_description():
    share = get_package_share_directory('robot_bringup')
    radius = robot_radius(share)
    params = RewrittenYaml(
        source_file=os.path.join(share, 'config', 'nav2.yaml'),
        param_rewrites={'robot_radius': str(radius), 'radius': str(round(radius + 0.05, 3))},
        convert_types=True)
    bt_xml = os.path.join(share, 'config', 'nav_bt.xml')
    servers = [
        ('nav2_controller', 'controller_server'),
        ('nav2_planner', 'planner_server'),
        ('nav2_behaviors', 'behavior_server'),
        ('nav2_collision_monitor', 'collision_monitor'),
        ('nav2_bt_navigator', 'bt_navigator'),
    ]
    nodes = [
        Node(package=package, executable=name, name=name, output='screen',
             parameters=[params, {'default_nav_to_pose_bt_xml': bt_xml} if name == 'bt_navigator' else {}],
             remappings=[('cmd_vel', 'cmd_vel_nav')]
             if name in ('controller_server', 'behavior_server') else [])
        for package, name in servers
    ]
    return LaunchDescription([
        LogInfo(msg=f'robot_radius = {radius} m, durdurma bolgesi = {radius + 0.05:.3f} m'),
        *nodes,
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'use_sim_time': False, 'autostart': True,
                          'node_names': [name for _, name in servers]}]),
    ])
