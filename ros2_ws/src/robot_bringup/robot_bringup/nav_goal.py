"""nav_goal: Nav2'ye komut satirindan hedef gonderir (RViz gerekmez).

Ornekler (koordinatlar harita = map cercevesinde, metre; harita baslangici robotun ilk yeri):
  ros2 run robot_bringup nav_goal --ahead 1.0            # robotun 1 m onune git
  ros2 run robot_bringup nav_goal --ahead 1.5 --left 0.5 # 1.5 m ileri, 0.5 m sola
  ros2 run robot_bringup nav_goal 2.0 0.5                # haritada (2.0, 0.5) noktasina git
  ros2 run robot_bringup nav_goal 2.0 0.5 90             # ... ve sonunda 90 derece yone don
  ros2 run robot_bringup nav_goal --tour "1.5,0 1.5,1.0 0,1.0 0,0"   # sirayla birden fazla hedef
  ros2 run robot_bringup nav_goal --where                # robot haritada nerede?
Ctrl+C hedefi iptal eder (robot durur).
"""
import argparse
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Goals(Node):
    def __init__(self):
        super().__init__('nav_goal')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.goal_handle = None

    def pose(self, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                t = self.buffer.lookup_transform('map', 'base_footprint', Time()).transform
                return t.translation.x, t.translation.y, yaw_of(t.rotation)
            except Exception:
                continue
        raise RuntimeError('map -> base_footprint TF yok (SLAM calisiyor mu?)')

    def go(self, x, y, yaw):
        if not self.client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError('Nav2 (navigate_to_pose) hazir degil. nav.launch.py acik mi?')
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        print(f'Hedef: ({x:.2f}, {y:.2f}) yon {math.degrees(yaw):.0f} derece')
        fut = self.client.send_goal_async(goal, feedback_callback=self.on_feedback)
        rclpy.spin_until_future_complete(self, fut)
        self.goal_handle = fut.result()
        if not self.goal_handle.accepted:
            raise RuntimeError('Hedef reddedildi')
        began = time.monotonic()
        res = self.goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, res)
        self.goal_handle = None
        status = res.result().status
        ok = status == GoalStatus.STATUS_SUCCEEDED
        print(f'  -> {"BASARILI" if ok else "BASARISIZ (status %d)" % status} '
              f'{time.monotonic() - began:.1f} s, son konum {tuple(round(v, 2) for v in self.pose())}')
        return ok

    def on_feedback(self, fb):
        f = fb.feedback
        now = time.monotonic()
        if now - getattr(self, '_last_fb', 0) > 3.0:
            self._last_fb = now
            print(f'  kalan {f.distance_remaining:.2f} m, kurtarma {f.number_of_recoveries}')

    def cancel(self):
        if self.goal_handle is not None:
            fut = self.goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
            print('Hedef iptal edildi.')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('x', nargs='?', type=float)
    ap.add_argument('y', nargs='?', type=float)
    ap.add_argument('yaw_deg', nargs='?', type=float)
    ap.add_argument('--ahead', type=float, help='robotun onune bu kadar metre')
    ap.add_argument('--left', type=float, default=0.0, help='--ahead ile: sola (+) / saga (-) metre')
    ap.add_argument('--tour', type=str, help='"x,y x,y ..." sirayla hedefler')
    ap.add_argument('--where', action='store_true', help='sadece robotun harita konumunu yaz')
    a = ap.parse_args()
    rclpy.init()
    node = Goals()
    code = 0
    try:
        x0, y0, yaw0 = node.pose()
        print(f'Robot haritada: ({x0:.2f}, {y0:.2f}), yon {math.degrees(yaw0):.0f} derece')
        if a.where:
            return 0
        if a.ahead is not None:
            gx = x0 + math.cos(yaw0) * a.ahead - math.sin(yaw0) * a.left
            gy = y0 + math.sin(yaw0) * a.ahead + math.cos(yaw0) * a.left
            code = 0 if node.go(gx, gy, yaw0) else 1
        elif a.tour:
            points = [tuple(map(float, p.split(','))) for p in a.tour.split()]
            for i, (x, y) in enumerate(points, 1):
                print(f'[{i}/{len(points)}]')
                if not node.go(x, y, math.atan2(y - node.pose()[1], x - node.pose()[0])):
                    code = 1
                    break
        elif a.x is not None and a.y is not None:
            yaw = math.radians(a.yaw_deg) if a.yaw_deg is not None else math.atan2(a.y - y0, a.x - x0)
            code = 0 if node.go(a.x, a.y, yaw) else 1
        else:
            ap.print_help()
    except KeyboardInterrupt:
        node.cancel()
        code = 1
    except RuntimeError as exc:
        print(f'HATA: {exc}')
        code = 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == '__main__':
    raise SystemExit(main())
