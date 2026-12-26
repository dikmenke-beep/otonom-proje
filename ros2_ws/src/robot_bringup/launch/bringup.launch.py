"""Robotun temel sistemi: model (TF) + motor koprusu + LiDAR + tarama filtresi + rf2o odometri
(+ istege bagli EKF) + hiz/iz yayini (+ istege bagli Foxglove).

  ros2 launch robot_bringup bringup.launch.py
  ros2 launch robot_bringup bringup.launch.py use_ekf:=true        # rf2o -> EKF -> /odom (IMU'suz)
  ros2 launch robot_bringup bringup.launch.py use_ekf:=true use_imu:=true   # + MPU-6050 (pazartesi)
  ros2 launch robot_bringup bringup.launch.py motors:=false        # sadece sensorler (robot elde)
  ros2 launch robot_bringup bringup.launch.py foxglove:=true   # (istege bagli, kurulu ise)

Cikan topicler: /scan, /scan_filtered, /odom, /robot_velocity, /robot_speed, /trajectory,
/motor_voltage, /motor_pwm, /tf (odom -> base_footprint -> laser)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('robot_bringup')
    cfg = lambda name: os.path.join(share, 'config', name)
    xacro_file = os.path.join(share, 'urdf', 'robot.urdf.xacro')

    use_ekf = LaunchConfiguration('use_ekf')
    use_imu = LaunchConfiguration('use_imu')
    # IMU varsa EKF ayari ekf_imu.yaml (rf2o hiz + jiroskop donus), yoksa ekf.yaml (sadece rf2o)
    ekf_params = PythonExpression(["'", cfg('ekf_imu.yaml'), "' if '", use_imu,
                                   "' == 'true' else '", cfg('ekf.yaml'), "'"])
    motors = LaunchConfiguration('motors')

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('use_ekf', default_value='false',
                              description='true: rf2o -> EKF -> /odom (pazartesi IMU ile)'),
        DeclareLaunchArgument('use_imu', default_value='false',
                              description='true: MPU-6050 + Madgwick filtresi, EKF jiroskobu kullanir '
                                          '(use_ekf:=true ile birlikte)'),
        DeclareLaunchArgument('motors', default_value='true',
                              description='false: motor koprusunu acma'),
        DeclareLaunchArgument('foxglove', default_value='false',
                              description='Foxglove ile bilgisayardan izleme (port 8765)'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/lidar'),
        DeclareLaunchArgument('arduino_port', default_value='/dev/arduino'),

        # 1) Robot modeli -> sabit TF'ler (base_footprint -> base_link, laser, imu_link)
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}], output='screen'),

        # 2) Motor koprusu (Arduino)
        Node(package='robot_bridge', executable='motor_bridge', name='motor_bridge',
             condition=IfCondition(motors), output='screen',
             parameters=[cfg('robot_bridge.yaml'),
                         {'port': ParameterValue(LaunchConfiguration('arduino_port'), value_type=str)}]),

        # 3) LiDAR (RPLIDAR C1)
        Node(package='rplidar_ros', executable='rplidar_node', name='rplidar_node', output='screen',
             parameters=[{
                 'channel_type': 'serial',
                 'serial_port': ParameterValue(LaunchConfiguration('lidar_port'), value_type=str),
                 'serial_baudrate': 460800,
                 'frame_id': 'laser',
                 'inverted': False,
                 'angle_compensate': True,
                 'scan_mode': 'Standard',
             }]),

        # 4) Tarama filtresi: /scan -> /scan_filtered (robotun kendi parcalari)
        Node(package='robot_bringup', executable='scan_filter', name='scan_filter',
             parameters=[cfg('scan_filter.yaml')], output='screen'),

        # 5a) rf2o tek basina: /odom + TF (odom -> base_footprint)
        Node(package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node',
             name='rf2o_laser_odometry', output='screen',
             arguments=['--ros-args', '--log-level', 'rf2o_laser_odometry:=warn'], condition=UnlessCondition(use_ekf),
             parameters=[{
                 'laser_scan_topic': '/scan_filtered',
                 'odom_topic': '/odom',
                 'publish_tf': True,
                 'base_frame_id': 'base_footprint',
                 'odom_frame_id': 'odom',
                 'init_pose_from_topic': '',
                 'freq': 10.0,
             }]),

        # 5b) rf2o -> EKF: rf2o /odom_rf2o yayinlar (TF yok), EKF /odom + TF yayinlar
        Node(package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node',
             name='rf2o_laser_odometry', output='screen',
             arguments=['--ros-args', '--log-level', 'rf2o_laser_odometry:=warn'], condition=IfCondition(use_ekf),
             parameters=[{
                 'laser_scan_topic': '/scan_filtered',
                 'odom_topic': '/odom_rf2o',
                 'publish_tf': False,
                 'base_frame_id': 'base_footprint',
                 'odom_frame_id': 'odom',
                 'init_pose_from_topic': '',
                 'freq': 10.0,
             }]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             output='screen', condition=IfCondition(use_ekf),
             parameters=[ekf_params],
             remappings=[('odometry/filtered', '/odom')]),

        # 5c) IMU (pazartesi): MPU-6050 -> /imu/data_raw -> Madgwick -> /imu/data
        Node(package='robot_bridge', executable='mpu6050', name='mpu6050', output='screen',
             condition=IfCondition(use_imu)),
        Node(package='imu_filter_madgwick', executable='imu_filter_madgwick_node',
             name='imu_filter', output='screen', condition=IfCondition(use_imu),
             parameters=[{'use_mag': False, 'publish_tf': False, 'world_frame': 'enu'}]),

        # 6) Hiz ve iz: /robot_velocity, /robot_speed, /trajectory
        Node(package='robot_bringup', executable='telemetry', name='telemetry', output='screen'),

        # 7) Foxglove: bilgisayarin tarayicisindan canli izleme
        Node(package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_bridge',
             condition=IfCondition(LaunchConfiguration('foxglove')),
             parameters=[{'port': 8765, 'send_buffer_limit': 50000000}], output='screen'),
    ])
