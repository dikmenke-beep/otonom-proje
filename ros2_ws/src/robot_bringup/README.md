# robot_bringup

Test robotu (4WD kit + Raspberry Pi 5 + RPLIDAR C1) icin tek komutla baslatma,
LiDAR odometrisi (rf2o), hiz/iz yayini, SLAM ve Nav2.

| Komut | Ne yapar |
|---|---|
| `ros2 launch robot_bringup bringup.launch.py` | model/TF + motor koprusu + LiDAR + filtre + rf2o + hiz/iz + Foxglove |
| `ros2 launch robot_bringup slam.launch.py` | slam_toolbox ile haritalama |
| `ros2 launch robot_bringup nav.launch.py` | Nav2 (robot_radius olculerden) |
| `ros2 run robot_bringup calibrate straight --speed 0.2 --distance 1.0` | duz surus kalibrasyonu |
| `ros2 run robot_bringup calibrate rotate --speed 0.8 --time 5` | yerinde donus kalibrasyonu |
| `ros2 run robot_bringup nav_goal --ahead 1.0` | Nav2'ye hedef |

Olculer: `config/robot_params.yaml` (tek kaynak). Kopru ayarlari: `config/robot_bridge.yaml`.

Topicler: `/scan` (ham), `/scan_filtered`, `/odom`, `/robot_velocity` (TwistStamped),
`/robot_speed` (Float64), `/trajectory` (Path), `/motor_voltage`, `/motor_pwm`, `/map`, `/plan`.

TF: `map -> odom` (SLAM) -> `base_footprint` (rf2o ya da EKF) -> `base_link`, `laser`, `imu_link` (URDF).
