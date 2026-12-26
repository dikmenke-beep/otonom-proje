# robot_bridge — ROS 2 ↔ Arduino motor köprüsü

ROS 2 Jazzy (Ubuntu 24.04) paketi. `/cmd_vel` komutunu sağ/sol voltaj ve yön komutuna çevirip
seri porttan Arduino'ya (`motor_bridge.ino`) gönderir.

## Topic'ler

| Topic | Tip | Yön | İçerik |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | abone | `linear.x` [m/s], `angular.z` [rad/s] |
| `/motor_voltage_cmd` | `std_msgs/Float64MultiArray` | abone | `[sağ_V, sol_V]` işaretli, **doğrudan voltaj testi** |
| `/motor_voltage` | `geometry_msgs/Vector3Stamped` | yayın | x = sağ, y = sol: istenen (gönderilen) voltaj [V], işaretli |
| `/motor_pwm` | `geometry_msgs/Vector3Stamped` | yayın | x = sağ, y = sol: Arduino'nun uyguladığı PWM, işaretli |

İşaret: pozitif = ileri, negatif = geri. Arduino'ya giden satır: `SagV,SolV,SwSag,SwSol`.

## Hız → voltaj eşlemesi (açık çevrim, yaklaşık)

```
v_sağ = v + ω·L/2      v_sol = v − ω·L/2          (L = track_width, ETKİN açıklık)
|V| = deadband_v + (|v_teker| / max_wheel_speed) · (v_max − deadband_v)     (0 hız → 0 V)
```

Bu bir hız kontrolü değildir; gerçek hızın komuta eşit olduğu varsayılmaz.
Gerçek hız ve konum LiDAR + IMU ile ayrıca tahmin edilecek.

## Kurulum

```bash
sudo apt install python3-serial ros-jazzy-teleop-twist-keyboard
sudo usermod -aG dialout $USER      # seri port izni; sonra oturumu kapatıp aç
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
# robot_bridge klasörünü buraya koy
cd ~/ros2_ws && colcon build --packages-select robot_bridge
source install/setup.bash
```

## Çalıştırma

```bash
# Arduino olmadan deneme
ros2 launch robot_bridge motor_bridge.launch.py dry_run:=true

# Gerçek Arduino ile
ls /dev/ttyACM* /dev/ttyUSB*
ros2 launch robot_bridge motor_bridge.launch.py port:=/dev/ttyACM0

# Başka terminalde klavyeyle sür (w ileri, a sola, s geri, d sağa, z dur)
ros2 run robot_bridge wasd_teleop

# Doğrudan voltaj testi (sağ 3.5 V ileri, sol 3.5 V geri)
ros2 topic pub -r 10 /motor_voltage_cmd std_msgs/msg/Float64MultiArray "{data: [3.5, -3.5]}"

# İzleme
ros2 topic echo /motor_voltage
ros2 topic echo /motor_pwm
```

## Ayarlanacak parametreler (`config/motor_bridge.yaml`)

- `track_width`: etkin teker açıklığı. Robotu yerinde döndürüp ölçülerek ayarlanacak.
- `max_wheel_speed`: 6 V'ta yaklaşık teker hızı. Robotu 6 V ile düz sürüp hızı ölçerek ayarlanacak.
- `deadband_v`: 2.75 V (14.12.2026, tekerlekler havada). Yerde biraz daha yüksek olabilir.

## Güvenlik

- `cmd_vel` 0.5 s gelmezse node 0 V gönderir.
- Node her 50 ms'de komut gönderir; Arduino'da `TIMEOUT_MS = 300` olmalı (bağlantı koparsa motorlar durur).
- Node kapanırken `S` (dur) gönderir.
