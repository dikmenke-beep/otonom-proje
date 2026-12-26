"""Dispatch the numbered goals in a fresh SLAM session from the original spawn."""
import argparse
import math
import time
from collections import Counter
from collections import deque

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TwistStamped
from lifecycle_msgs.srv import GetState
from map_msgs.msg import OccupancyGridUpdate
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import GetCostmap
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


SPAWN = (-2.0, -0.5)
WATCHED_INPUTS = ('/clock', '/scan', '/odom')
GOALS = (
    ('1', -1.10, -1.65),
    ('2', 0.00, -1.90),
    ('3', 1.65, -1.10),
    ('4', 1.65, 1.10),
    ('5', 0.00, 1.90),
    ('6', -0.55, 1.65),
    ('7', -1.65, 0.55),
    ('START', *SPAWN),
)


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class Mission:
    def __init__(self, node):
        self.node = node
        self.latest = {}
        self.received = {}
        self.counts = Counter()
        self.clock_progress = None
        self.timing = {topic: deque(maxlen=2048) for topic in WATCHED_INPUTS}
        self.max_gap = Counter()
        self.max_stamp_lag = Counter()
        self.last_spin = None
        self.max_spin_gap = 0.0
        self.active_goal = None
        self.result = None
        self.nearest_return = math.inf
        self.nearest_return_at = None
        self.next_progress = 0.0
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)
        self.action = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        self.state = node.create_client(GetState, '/bt_navigator/get_state')
        self.costmap = node.create_client(GetCostmap, '/global_costmap/get_costmap')
        for topic, message in (
            ('/clock', Clock), ('/scan', LaserScan), ('/odom', Odometry),
            ('/map', OccupancyGrid), ('/plan', Path), ('/cmd_vel', TwistStamped),
            ('/global_costmap/costmap', OccupancyGrid),
            ('/global_costmap/costmap_updates', OccupancyGridUpdate),
            ('/local_costmap/costmap_updates', OccupancyGridUpdate),
        ):
            qos = qos_profile_sensor_data
            if topic in ('/map', '/global_costmap/costmap'):
                qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(message, topic, lambda msg, name=topic: self.receive(name, msg), qos)

    def receive(self, topic, msg):
        now = time.monotonic()
        previous = self.latest.get(topic)
        if topic in self.timing:
            stamp = seconds(msg.clock if topic == '/clock' else msg.header.stamp)
            history = self.timing[topic]
            if history:
                self.max_gap[topic] = max(self.max_gap[topic], now - history[-1][0])
            history.append((now, stamp))
            if topic != '/clock' and '/clock' in self.latest:
                self.max_stamp_lag[topic] = max(
                    self.max_stamp_lag[topic], seconds(self.latest['/clock'].clock) - stamp)
        if topic == '/clock' and (previous is None or seconds(msg.clock) > seconds(previous.clock)):
            self.clock_progress = now
        self.latest[topic] = msg
        self.received[topic] = now
        self.counts[topic] += 1
        if topic == '/scan' and self.active_goal:
            nearest = min((r for r in msg.ranges if math.isfinite(r)), default=math.inf)
            if nearest < self.nearest_return:
                self.nearest_return = nearest
                self.nearest_return_at = seconds(msg.header.stamp)
            if nearest < 0.18:
                raise RuntimeError(f'LiDAR return within 0.18 m during navigation ({nearest:.3f} m)')

    def report_timing(self, now):
        for topic, samples in self.timing.items():
            if len(samples) < 2:
                continue
            recent = [sample for sample in samples if now - sample[0] <= 10]
            gaps = sorted(b[0] - a[0] for a, b in zip(recent, recent[1:]))
            typical = gaps[len(gaps) // 2] if gaps else math.nan
            print(f'Timing {topic}: last wall age {now-samples[-1][0]:.3f}s, '
                  f'last stamp {samples[-1][1]:.3f}s, last stamp step '
                  f'{samples[-1][1]-samples[-2][1]:.3f}s sim, '
                  f'median recent arrival gap {typical:.3f}s, '
                  f'max arrival gap {self.max_gap[topic]:.3f}s, '
                  f'max lag behind received clock {self.max_stamp_lag[topic]:.3f}s sim',
                  flush=True)
        print(f'Max callback-loop gap {self.max_spin_gap:.3f}s', flush=True)

    def wait(self, condition, timeout, description):
        deadline = time.monotonic() + timeout
        while not condition():
            rclpy.spin_once(self.node, timeout_sec=0.05)
            now = time.monotonic()
            if self.active_goal and self.last_spin is not None:
                self.max_spin_gap = max(self.max_spin_gap, now - self.last_spin)
            self.last_spin = now
            if now >= deadline:
                self.report_timing(now)
                raise RuntimeError(f'Timed out waiting for {description}')
            if self.active_goal:
                ages = {'advancing /clock': now - self.clock_progress}
                ages.update({topic: now - self.received[topic] for topic in ('/scan', '/odom')})
                stalled = ', '.join(f'{topic} ({age:.2f} s)' for topic, age in ages.items() if age > 3.0)
                if stalled:
                    self.report_timing(now)
                    raise RuntimeError(f'Stalled input: {stalled}')
            if self.active_goal and now >= self.next_progress:
                self.next_progress = now + 10.0
                p = self.latest['/odom'].pose.pose.position
                print(f'Progress: odom ({p.x:.2f}, {p.y:.2f}), '
                      f'{self.counts["/plan"]} plans, nearest LiDAR {self.nearest_return:.2f} m',
                      flush=True)
                self.report_timing(now)

    def initialize(self):
        self.wait(lambda: all(self.counts[t] for t in ('/clock', '/scan', '/odom', '/map'))
                  and self.action.server_is_ready() and self.state.service_is_ready()
                  and self.costmap.service_is_ready(), 45, 'live SLAM and Nav2')
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            future = self.state.call_async(GetState.Request())
            self.wait(future.done, 4, 'navigator lifecycle state')
            if future.result().current_state.label == 'active':
                break
        else:
            raise RuntimeError('Navigator did not activate')
        start_clock = seconds(self.latest['/clock'].clock)
        self.wait(lambda: seconds(self.latest['/clock'].clock) > start_clock + 1.5
                  and self.buffer.can_transform('map', self.latest['/scan'].header.frame_id, Time()),
                  40, 'simulation time and navigator TF warmup')
        return self.pose()

    def pose(self):
        tf = self.buffer.lookup_transform('map', 'base_footprint', Time()).transform
        q = tf.rotation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        return tf.translation.x, tf.translation.y, yaw

    def verify_extent(self, goals):
        topic = '/global_costmap/costmap'
        self.wait(lambda: self.counts[topic] and self.latest[topic].info.width >= 200, 10,
                  'published 10 m rolling global costmap')
        grid = self.latest[topic]
        info = grid.info
        min_x, min_y = info.origin.position.x, info.origin.position.y
        max_x = min_x + info.width * info.resolution
        max_y = min_y + info.height * info.resolution
        unknown = grid.data.count(-1)
        print(f'Published global costmap {grid.header.frame_id}: '
              f'x=[{min_x:.2f}, {max_x:.2f}), y=[{min_y:.2f}, {max_y:.2f}), '
              f'{info.width}×{info.height}, unknown {unknown}/{len(grid.data)}', flush=True)
        if grid.header.frame_id != 'map' or not unknown:
            raise RuntimeError('Global costmap does not preserve unknown cells in map frame')
        if not all(min_x <= x < max_x and min_y <= y < max_y for _, x, y in goals):
            raise RuntimeError('Published global costmap does not contain every target')

    def navigate(self, label, x, y, yaw):
        future = self.costmap.call_async(GetCostmap.Request())
        self.wait(future.done, 5, 'current global costmap')
        grid = future.result().map
        info = grid.metadata
        ix = math.floor((x - info.origin.position.x) / info.resolution)
        iy = math.floor((y - info.origin.position.y) / info.resolution)
        if not (0 <= ix < info.size_x and 0 <= iy < info.size_y):
            raise RuntimeError(
                f'Goal {label} at map ({x:.3f}, {y:.3f}) is outside the live global costmap '
                f'(origin {info.origin.position.x:.2f}, {info.origin.position.y:.2f}; '
                f'{info.size_x}×{info.size_y} cells at {info.resolution:.2f} m)'
            )
        cost = grid.data[iy * info.size_x + ix]
        if 253 <= cost < 255:
            raise RuntimeError(f'Goal {label} is occupied or inside hard inflation (cost {cost})')
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.latest['/clock'].clock
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        print(f'Goal {label}: map ({x:.3f}, {y:.3f}), cost {cost}', flush=True)
        before = self.counts.copy()
        odom_start = self.latest['/odom'].pose.pose.position
        wall = time.monotonic()
        start = seconds(self.latest['/clock'].clock)
        self.active_goal = None
        self.result = None
        self.nearest_return = math.inf
        self.nearest_return_at = None
        self.next_progress = wall + 10.0
        self.max_gap.clear()
        self.max_stamp_lag.clear()
        self.max_spin_gap = 0.0
        future = self.action.send_goal_async(goal)
        self.wait(future.done, 8, f'Goal {label} acceptance')
        self.active_goal = future.result()
        if not self.active_goal.accepted:
            raise RuntimeError(f'Goal {label} rejected')
        self.result = self.active_goal.get_result_async()
        try:
            self.wait(self.result.done, 300, f'Goal {label} result')
        finally:
            delta = self.counts - before
            odom_end = self.latest['/odom'].pose.pose.position
            displacement = math.hypot(odom_end.x - odom_start.x, odom_end.y - odom_start.y)
            print(f'Goal {label} telemetry: {displacement:.3f} m odometry displacement, '
                  f'{self.nearest_return:.3f} m nearest LiDAR return, '
                  f'{delta["/plan"]} plans, {delta["/scan"]} scans, {delta["/map"]} maps, '
                  f'{delta["/global_costmap/costmap"]} full global costmaps, '
                  f'{delta["/global_costmap/costmap_updates"]} global patches, '
                  f'{delta["/local_costmap/costmap_updates"]} local patches', flush=True)
        result = self.result.result()
        self.active_goal = None
        print(f'Goal {label} result: status {result.status}, error {result.result.error_code}, '
              f'{time.monotonic()-wall:.1f} wall s, '
              f'{seconds(self.latest["/clock"].clock)-start:.1f} simulation s, '
              f'pose {self.pose()}', flush=True)
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'Goal {label} failed: {result.result.error_msg or result.result.error_code}')

    def run(self, goal_1_only):
        x0, y0, yaw0 = self.initialize()
        print(f'START live map pose: ({x0:.3f}, {y0:.3f}, {yaw0:.3f})', flush=True)
        goals = []
        for label, x, y in GOALS:
            dx, dy = x - SPAWN[0], y - SPAWN[1]
            goals.append((label, x0 + math.cos(yaw0)*dx - math.sin(yaw0)*dy,
                          y0 + math.sin(yaw0)*dx + math.cos(yaw0)*dy))
        self.verify_extent(goals)
        for label, x, y in goals[:1] if goal_1_only else goals:
            self.navigate(label, x, y, yaw0)

    def cancel(self):
        if self.active_goal and self.active_goal.accepted and not (self.result and self.result.done()):
            future = self.active_goal.cancel_goal_async()
            deadline = time.monotonic() + 3
            while not future.done() and time.monotonic() < deadline:
                rclpy.spin_once(self.node, timeout_sec=0.05)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--goal-1-only', action='store_true')
    options = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('tb3_numbered_mission')
    mission = Mission(node)
    try:
        mission.run(options.goal_1_only)
        print('Goal 1 test succeeded' if options.goal_1_only else 'Mission succeeded and returned to START',
              flush=True)
        return 0
    except (RuntimeError, KeyboardInterrupt) as exc:
        print(f'Mission stopped: {exc}', flush=True)
        return 1
    finally:
        if rclpy.ok():
            mission.cancel()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
