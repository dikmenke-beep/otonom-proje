"""Start the whole real robot with one command: bringup -> SLAM -> Nav2 -> relay -> ready check.

  ros2 launch robot_bringup robot.launch.py
  ros2 launch robot_bringup robot.launch.py motors:=false                  # sensors only, wheels never move
  ros2 launch robot_bringup robot.launch.py use_ekf:=false use_imu:=false  # rf2o only, no EKF and no IMU
  ros2 launch robot_bringup robot.launch.py use_relay:=false               # /cmd_vel only through collision_monitor
  ros2 launch robot_bringup robot.launch.py map:=~/maps/alex1              # start in a saved map

Without map:= a new map is built from zero. With map:= slam_toolbox loads <map>.posegraph and <map>.data
(saved with /slam_toolbox/serialize_map) and only localizes in it. Put the robot where that mapping run
started, facing the same way, or correct it in RViz with "2D Pose Estimate".

EKF and IMU are on by default: do not move the robot during the first seconds, the gyro bias is measured then.

Each step starts only after the previous one really works (a message or service answer, not a fixed delay).
If a step does not become ready in time, everything is shut down and the reason is printed.
No goal is sent. When "ROBOT READY" appears, use another terminal:
  ros2 run robot_bringup nav_goal --ahead 0.5
Ctrl+C here stops everything.
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

ODOM_TIMEOUT = 60       # s; LiDAR start + first rf2o result
MAP_TIMEOUT = 60        # s; first slam_toolbox map
NAV_TIMEOUT = 90        # s; all Nav2 servers active
XY_GOAL_TOLERANCE = 0.25  # m

WAIT_ODOM = 'ros2 topic echo --once /odom nav_msgs/msg/Odometry > /dev/null'
WAIT_MAP = 'ros2 topic echo --once /map nav_msgs/msg/OccupancyGrid > /dev/null'
WAIT_NAV = ('until timeout 10 ros2 service call /lifecycle_manager_navigation/is_active '
            'std_srvs/srv/Trigger 2>/dev/null | grep -q "success=True"; do sleep 1; done')
# Deactivating collision_monitor breaks its bond, so lifecycle_manager restarts all Nav2 servers
# (collision_monitor included). Give that restart time to begin, then wait until Nav2 is active again.
DEACTIVATE_MONITOR = f'ros2 lifecycle set /collision_monitor deactivate && sleep 5 && {WAIT_NAV}'
FINAL_CHECK = (f'ros2 param set /controller_server goal_checker.xy_goal_tolerance {XY_GOAL_TOLERANCE} '
               '&& ros2 run robot_bringup nav_goal --where')


def include(name, **arguments):
    path = os.path.join(get_package_share_directory('robot_bringup'), 'launch', name)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=arguments.items())


def step(title, command, timeout, then, hint):
    """Run a shell command; on success start the `then` actions, otherwise shut everything down."""
    process = ExecuteProcess(cmd=['timeout', str(timeout), 'bash', '-c', command], output='screen')

    def on_exit(event, context):
        if context.is_shutdown:
            return None
        if event.returncode == 0:
            return [LogInfo(msg=f'[robot] OK: {title}'), *then]
        return [LogInfo(msg=f'[robot] FAILED: {title} (limit {timeout} s). {hint}'),
                EmitEvent(event=Shutdown(reason=f'{title} failed'))]

    return [LogInfo(msg=f'[robot] Waiting: {title}'),
            RegisterEventHandler(OnProcessExit(target_action=process, on_exit=on_exit)),
            process]


def saved_map_params(map_path):
    """Write a copy of slam.yaml that localizes in a saved pose graph; return its path."""
    base = os.path.splitext(os.path.expanduser(map_path))[0]
    missing = [base + ext for ext in ('.posegraph', '.data') if not os.path.isfile(base + ext)]
    if missing:
        raise RuntimeError(f'Saved map not found: {", ".join(missing)}')
    source = os.path.join(get_package_share_directory('robot_bringup'), 'config', 'slam.yaml')
    with open(source) as f:
        params = yaml.safe_load(f)
    params['slam_toolbox']['ros__parameters'].update(
        mode='localization', map_file_name=base, map_start_at_dock=True)
    with tempfile.NamedTemporaryFile('w', prefix='slam_saved_map_', suffix='.yaml', delete=False) as f:
        yaml.safe_dump(params, f)
    return f.name


def slam_actions(map_path):
    if not map_path:
        return [include('slam.launch.py')]
    launch_file = os.path.join(get_package_share_directory('slam_toolbox'), 'launch', 'localization_launch.py')
    return [LogInfo(msg=f'[robot] Saved map: {map_path}'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(launch_file),
                launch_arguments={'slam_params_file': saved_map_params(map_path),
                                  'use_sim_time': 'false'}.items())]


def setup(context):
    use_relay = LaunchConfiguration('use_relay').perform(context).lower() == 'true'
    relay = os.path.expanduser(LaunchConfiguration('relay_script').perform(context))
    if use_relay and not os.path.isfile(relay):
        raise RuntimeError(f'Relay script not found: {relay} (set relay_script:=<path> or use_relay:=false)')

    ready = step('goal tolerance and robot pose', FINAL_CHECK, 40,
                 [LogInfo(msg='[robot] ===== ROBOT READY ===== send a goal from another terminal: '
                              'ros2 run robot_bringup nav_goal --ahead 0.5')],
                 'Is the map -> base_footprint TF available?')
    if use_relay:
        after_nav = step('collision_monitor deactivated, Nav2 active', DEACTIVATE_MONITOR, NAV_TIMEOUT,
                         [ExecuteProcess(cmd=['python3', '-u', relay], output='screen'), *ready],
                         'Check the Nav2 output above.')
    else:
        after_nav = ready

    nav = [include('nav.launch.py'),
           *step('Nav2 active', WAIT_NAV, NAV_TIMEOUT, after_nav, 'Check the Nav2 output above.')]
    slam = [*slam_actions(LaunchConfiguration('map').perform(context)),
            *step('/map from SLAM', WAIT_MAP, MAP_TIMEOUT, nav,
                  'If slam_toolbox printed "queue is full", start again.')]
    return [include('bringup.launch.py', **{name: LaunchConfiguration(name)
                                            for name in ('motors', 'use_ekf', 'use_imu')}),
            *step('/odom from bringup', WAIT_ODOM, ODOM_TIMEOUT, slam,
                  'Check /dev/lidar and the rplidar_node output.')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('motors', default_value='true', description='false: do not start the motor bridge'),
        DeclareLaunchArgument('use_ekf', default_value='true', description='true: rf2o -> EKF -> /odom'),
        DeclareLaunchArgument('use_imu', default_value='true', description='true: MPU-6050 (with use_ekf:=true)'),
        DeclareLaunchArgument('use_relay', default_value='true',
                              description='true: deactivate collision_monitor and run relay_script'),
        DeclareLaunchArgument('map', default_value='',
                              description='saved map without extension, e.g. ~/maps/alex1; empty: build a new map'),
        DeclareLaunchArgument('relay_script', default_value='~/relay.py'),
        OpaqueFunction(function=setup),
    ])
