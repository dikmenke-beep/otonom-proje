"""calibrate: duz surus ve yerinde donus testi; rf2o olcumu ile koprunun ayarlarini karsilastirir.

Kullanim (bringup acikken, robot yerde, onunde en az 1.5 m bos alan):
  ros2 run robot_bringup calibrate straight --speed 0.2 --time 5
  ros2 run robot_bringup calibrate rotate --speed 0.8 --time 5
  ros2 run robot_bringup calibrate straight --speed 0.2 --distance 1.0   (1 m gidip dur)

Robot komutu bitirince durur. Sonra serit metreyle olc ve --tape ile ver ya da sadece karsilastir:
  ros2 run robot_bringup calibrate straight --speed 0.2 --distance 1.0 --tape 0.97
Ctrl+C her an robotu durdurur.
"""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node

from robot_bringup.calib_math import (
    mean_steady, new_max_wheel_speed, new_track_width, path_length, unwrap_total_yaw)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Calibrate(Node):
    def __init__(self):
        super().__init__('calibrate')
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.samples = []        # (t, x, y, yaw, vx, wz)
        self.create_subscription(Odometry, '/odom', self.on_odom, 50)

    def on_odom(self, msg):
        p, q, tw = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        self.samples.append((time.monotonic(), p.x, p.y, yaw_of(q), tw.linear.x, tw.angular.z))

    def bridge_params(self):
        client = self.create_client(GetParameters, '/motor_bridge/get_parameters')
        if not client.wait_for_service(timeout_sec=3.0):
            return None
        req = GetParameters.Request(names=['max_wheel_speed', 'track_width'])
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
        if not fut.done() or fut.result() is None:
            return None
        values = [v.double_value for v in fut.result().values]
        return dict(max_wheel_speed=values[0], track_width=values[1])

    def send(self, v, w):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.pub.publish(msg)

    def stop(self):
        for _ in range(5):
            self.send(0.0, 0.0)
            time.sleep(0.05)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('mode', choices=['straight', 'rotate'])
    ap.add_argument('--speed', type=float, required=True,
                    help='straight: m/s (or. 0.2) | rotate: rad/s (or. 0.8)')
    ap.add_argument('--time', type=float, default=5.0, help='surus suresi s (varsayilan 5)')
    ap.add_argument('--distance', type=float, default=None,
                    help='straight: bu kadar metre gidince dur (rf2o olcumune gore)')
    ap.add_argument('--tape', type=float, default=None,
                    help='straight: metreyle olctugun mesafe (m) | rotate: elle olctugun aci (derece)')
    a = ap.parse_args()

    rclpy.init()
    node = Calibrate()
    try:
        bridge = node.bridge_params()
        t_wait = time.monotonic() + 5.0
        while not node.samples and time.monotonic() < t_wait:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not node.samples:
            print('HATA: /odom gelmiyor. Bringup (rf2o) acik mi?')
            return 1
        start_index = len(node.samples)
        x0, y0, yaw0 = node.samples[-1][1:4]
        v, w = (a.speed, 0.0) if a.mode == 'straight' else (0.0, a.speed)
        print(f'Basliyor: {a.mode} komut={a.speed} '
              f'{"m/s" if a.mode == "straight" else "rad/s"}, en fazla {a.time:.1f} s')
        t0 = time.monotonic()
        while time.monotonic() - t0 < a.time:
            node.send(v, w)
            rclpy.spin_once(node, timeout_sec=0.05)
            if a.distance and a.mode == 'straight':
                x, y = node.samples[-1][1:3]
                if math.hypot(x - x0, y - y0) >= a.distance:
                    break
        t1 = time.monotonic()
        node.stop()
        # durduktan sonra 1.5 s daha olcum al (yavaslama)
        t_end = time.monotonic() + 1.5
        while time.monotonic() < t_end:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        node.stop()
        print('Durduruldu.')
        return 1
    finally:
        node.stop()

    run = node.samples[start_index - 1:]
    drive = [s for s in run if t0 <= s[0] <= t1]
    print('\n================ SONUC ================')
    print(f'Surus suresi: {t1 - t0:.2f} s, odometri ornegi: {len(drive)}')
    if a.mode == 'straight':
        dist = path_length([(s[1], s[2]) for s in run])
        straight = math.dist(run[0][1:3], run[-1][1:3])
        drift = math.degrees(unwrap_total_yaw([s[3] for s in run]))
        speed = mean_steady([(s[0], s[4]) for s in run], t0, t1)
        print(f'rf2o mesafe (yol boyu):  {dist:.3f} m   (baslangic-bitis duz: {straight:.3f} m)')
        print(f'rf2o ortalama hiz:       {speed:.3f} m/s   (komut {a.speed:.3f} m/s, ilk 1 s haric)')
        print(f'Yon sapmasi:             {drift:+.1f} derece  (+ sola, - saga kaydi)')
        if a.tape:
            err = (dist - a.tape) / a.tape * 100
            print(f'Metre: {a.tape:.3f} m  ->  rf2o hatasi {err:+.1f} %')
        if bridge and math.isfinite(speed):
            rec = new_max_wheel_speed(bridge['max_wheel_speed'], a.speed, speed)
            print(f'\nKopru max_wheel_speed simdi {bridge["max_wheel_speed"]:.3f} -> ONERILEN {rec:.3f}')
            print(f'  Uygula:  ros2 param set /motor_bridge max_wheel_speed {rec:.3f}')
            print('  Kalici:  config/robot_bridge.yaml icindeki max_wheel_speed degerini degistir')
    else:
        total = unwrap_total_yaw([s[3] for s in run])
        wz = mean_steady([(s[0], s[5]) for s in run], t0, t1)
        print(f'rf2o toplam donus:       {math.degrees(total):+.1f} derece')
        print(f'rf2o ortalama donus hizi:{wz:+.3f} rad/s   (komut {a.speed:+.3f} rad/s, ilk 1 s haric)')
        if a.tape:
            print(f'Elle olculen: {a.tape:+.1f} derece -> rf2o hatasi '
                  f'{(abs(math.degrees(total)) - abs(a.tape)) / abs(a.tape) * 100:+.1f} %')
        if bridge and math.isfinite(wz):
            rec = new_track_width(bridge['track_width'], a.speed, wz)
            print(f'\nKopru track_width simdi {bridge["track_width"]:.3f} -> ONERILEN {rec:.3f}')
            print(f'  Uygula:  ros2 param set /motor_bridge track_width {rec:.3f}')
            print('  Kalici:  config/robot_bridge.yaml icindeki track_width degerini degistir')
    if not bridge:
        print('\n(Kopru parametreleri okunamadi; /motor_bridge calisiyor mu?)')
    print('=======================================')
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
