# Otonom navigasyon - küçük skid-steer robot (EE490)

MEF Üniversitesi EE490 bitirme projesi: elle yönlendirilen mobil robot projesinin otonom navigasyon katmanı.
ROS 2 Jazzy, Raspberry Pi 5 (Ubuntu 24.04), RPLIDAR C1, MPU-6050, Arduino Uno + L298N.

## İçerik

| Klasör | Ne var |
|---|---|
| `ros2_ws/src/robot_bringup` | Launch dosyaları (bringup, slam, nav, localize), Nav2 / slam_toolbox / EKF ayarları, davranış ağacı (`nav_bt.xml`), URDF, RViz ayarı, kalibrasyon ve `nav_goal` araçları |
| `ros2_ws/src/robot_bridge` | `/cmd_vel` → motor gerilimi köprüsü (Arduino seri protokolü), MPU-6050 sürücüsü, WASD teleop |
| `arduino/motor_bridge` | Arduino Uno + L298N motor sürücü kodu (v2) |
| `maps` | Sınıf haritası (5 cm çözünürlük) |
| `tools` | `robot_baslat.sh` (tek komutla otonom başlatma), `relay.py` (/cmd_vel_nav → /cmd_vel), `wasd.py` |
| `simulation` | Gazebo + TurtleBot3 simülasyonu, dinamik engel demosu (`simulation/README.md`) |

## Yazılım zinciri

RPLIDAR C1 → `scan_filter` → rf2o lazer odometrisi → EKF (robot_localization, IMU ile 30 Hz) → slam_toolbox (mapping) → Nav2 (NavFn + DWB, özel BT) → `motor_bridge` → Arduino → L298N.

Önemli ayarlar: hedef toleransı xy 0.25 m / yaw 0.35 rad, en yüksek hız 0.22 m/s, şişirme yarıçapı 0.30 m,
kurtarma = yerel maliyet haritasını temizle → 15 cm geri → 1 s bekle (en fazla 4 deneme).

## Derleme (Pi üzerinde)

```bash
cd ~/ros2_ws && colcon build --symlink-install
source install/setup.bash
ros2 launch robot_bringup bringup.launch.py
ros2 launch robot_bringup slam.launch.py
ros2 launch robot_bringup nav.launch.py
```

Ekip: Kerem Dikmen, Hüseyin Avni Sarıkaya, Zeynep Yılmaz.
