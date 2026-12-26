"""Start the lifecycle-managed navigation servers for live SLAM."""
from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    directory = Path(__file__).resolve().parent
    parameters = str(directory / 'navigation.yaml')
    servers = [
        ('nav2_controller', 'controller_server'),
        ('nav2_planner', 'planner_server'),
        ('nav2_collision_monitor', 'collision_monitor'),
        ('nav2_behaviors', 'behavior_server'),
        ('nav2_bt_navigator', 'bt_navigator'),
    ]
    nodes = [
        Node(
            package=package,
            executable=name,
            name=name,
            output='screen',
            parameters=[
                parameters,
                {'default_nav_to_pose_bt_xml': str(directory / 'replan.xml')}
                if name == 'bt_navigator' else {},
            ],
            remappings=[('cmd_vel', 'cmd_vel_nav')] if name in ('controller_server', 'behavior_server') else [],
        )
        for package, name in servers
    ]
    return LaunchDescription(nodes + [
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'autostart': True,
                'node_names': [name for _, name in servers],
            }],
        ),
    ])
