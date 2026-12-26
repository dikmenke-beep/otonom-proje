"""Passive recorder for the evidence plot: robot path (map frame) and global plans.

Only listens; it does not publish anything.
Writes <folder>/trajectory.csv and <folder>/plans.jsonl
"""
import json
import math
from pathlib import Path
import sys

import rclpy
from nav_msgs.msg import Path as PathMsg
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


class Recorder(Node):
    def __init__(self, folder):
        super().__init__('evidence_recorder',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.folder = Path(folder)
        self.trajectory = (self.folder / 'trajectory.csv').open('w', buffering=1)
        self.trajectory.write('sim_s,x,y,yaw\n')
        self.plans = (self.folder / 'plans.jsonl').open('w', buffering=1)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(PathMsg, '/plan', self.on_plan, 10)
        self.create_timer(0.2, self.on_timer)
        self.last_plan = -1.0

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_timer(self):
        try:
            t = self.buffer.lookup_transform('map', 'base_footprint', Time()).transform
        except Exception:
            return
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.trajectory.write(f'{self.now_s():.2f},{t.translation.x:.3f},'
                              f'{t.translation.y:.3f},{yaw:.3f}\n')

    def on_plan(self, msg):
        now = self.now_s()
        if now - self.last_plan < 0.9:   # at most ~1 plan per second
            return
        self.last_plan = now
        points = [(round(p.pose.position.x, 3), round(p.pose.position.y, 3))
                  for p in msg.poses[::4]]
        if msg.poses:
            last = msg.poses[-1].pose.position
            points.append((round(last.x, 3), round(last.y, 3)))
        self.plans.write(json.dumps({'sim_s': round(now, 2), 'points': points}) + '\n')


def main():
    rclpy.init()
    node = Recorder(sys.argv[1] if len(sys.argv) > 1 else '.')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        node.trajectory.close()
        node.plans.close()


if __name__ == '__main__':
    main()
