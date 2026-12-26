import csv
import json
import math
import os
from pathlib import Path
import signal
import threading
import time

from geometry_msgs.msg import TwistStamped
from gz.msgs10.world_stats_pb2 import WorldStatistics
from gz.transport13 import Node
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid, Odometry
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage


def ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nsec


def ros_stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def main():
    rclpy.init()
    ros = rclpy.create_node('phase15a_measurement')
    gz = Node()
    stats_topic = '/world/default/stats'
    lock = threading.Lock()
    last_stats = None

    def on_stats(msg):
        nonlocal last_stats
        with lock:
            now = time.monotonic_ns()
            if last_stats and now - last_stats[0] < 500_000_000:
                return
            last_stats = (now, ns(msg.sim_time), ns(msg.real_time), msg.real_time_factor, int(msg.paused))
            stat_rows.writerow(last_stats)

    def on_scan(msg):
        stamp = msg.header.stamp
        scan_rows.writerow((time.monotonic_ns(), stamp.sec * 10**9 + stamp.nanosec))

    with open('scan.csv', 'w', buffering=32768, newline='') as scan_file, \
         open('gazebo-stats.csv', 'w', buffering=32768, newline='') as stats_file:
        scan_rows, stat_rows = csv.writer(scan_file), csv.writer(stats_file)
        scan_rows.writerow(('monotonic_ns', 'scan_stamp_ns'))
        stat_rows.writerow(('monotonic_ns', 'simulation_ns', 'native_wall_ns', 'native_rtf', 'paused'))
        assert gz.subscribe(WorldStatistics, stats_topic, on_stats)
        qos = QoSProfile(depth=8, reliability=ReliabilityPolicy.BEST_EFFORT)
        deadline = time.monotonic() + 60
        while rclpy.ok():
            publishers = ros.get_publishers_info_by_topic('/scan')
            if publishers and all(p.topic_type == 'sensor_msgs/msg/LaserScan' for p in publishers):
                Path('scan-endpoints.json').write_text(json.dumps([
                    dict(node=p.node_name, type=p.topic_type,
                         reliability=p.qos_profile.reliability.name,
                         durability=p.qos_profile.durability.name)
                    for p in publishers
                ], indent=2))
                break
            if time.monotonic() >= deadline:
                raise RuntimeError('No LaserScan publisher discovered')
            time.sleep(0.2)
        ros.create_subscription(LaserScan, '/scan', on_scan, qos)
        startup = {}
        first_clock = None
        tf_seen = set()

        def clock(msg):
            nonlocal first_clock
            value = (msg.clock.sec,msg.clock.nanosec)
            if first_clock is None:
                first_clock = value
            elif value > first_clock:
                ros.destroy_subscription(startup.pop('clock'))

        def odom(msg):
            ros.destroy_subscription(startup.pop('odom'))

        def on_map(msg):
            if msg.info.width and msg.info.height and msg.header.frame_id == 'map':
                ros.destroy_subscription(startup.pop('map'))

        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        startup['map'] = ros.create_subscription(OccupancyGrid, '/map', on_map, map_qos)

        def tf(msg):
            tf_seen.update((t.header.frame_id,t.child_frame_id) for t in msg.transforms)
            if {('map','odom'),('odom','base_footprint')} <= tf_seen:
                ros.destroy_subscription(startup.pop('tf'))

        startup['clock'] = ros.create_subscription(Clock, '/clock', clock, qos)
        startup['odom'] = ros.create_subscription(Odometry, '/odom', odom, qos)
        startup['tf'] = ros.create_subscription(TFMessage, '/tf', tf, qos)
        telemetry_file = open('commands-odom.csv', 'x', buffering=32768, newline='')
        telemetry = csv.writer(telemetry_file)
        telemetry.writerow(('monotonic_ns', 'stamp_ns', 'topic',
                            'linear_x', 'linear_y', 'angular_z', 'x', 'y', 'yaw'))
        samples = 0
        max_samples = 128000
        subscriptions = []

        def capture(topic, stamp, twist, pose=None):
            nonlocal samples
            if samples >= max_samples:
                if samples == max_samples:
                    Path('recorder-limit.txt').write_text(f'Capture limit reached: {max_samples} rows\n')
                    samples += 1
                return
            position = ('', '', '')
            if pose is not None:
                q = pose.orientation
                yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
                position = (pose.position.x, pose.position.y, yaw)
            telemetry.writerow((time.monotonic_ns(), ros_stamp_ns(stamp), topic,
                                twist.linear.x, twist.linear.y, twist.angular.z, *position))
            samples += 1

        for topic in ('/cmd_vel_nav', '/cmd_vel'):
            subscriptions.append(ros.create_subscription(
                TwistStamped, topic, lambda msg, name=topic: capture(
                    name, msg.header.stamp, msg.twist), qos))
        subscriptions.append(ros.create_subscription(
            Odometry, '/odom', lambda msg: capture(
                '/odom', msg.header.stamp, msg.twist.twist, msg.pose.pose), qos))

        def verify_capture_endpoints():
            expected = {'/cmd_vel_nav': 'geometry_msgs/msg/TwistStamped',
                        '/cmd_vel': 'geometry_msgs/msg/TwistStamped',
                        '/odom': 'nav_msgs/msg/Odometry'}
            endpoints = {topic: ros.get_publishers_info_by_topic(topic) for topic in expected}
            if not all(entries and all(entry.topic_type == expected[topic] for entry in entries)
                       for topic, entries in endpoints.items()):
                return False
            Path('recorder.ready').write_text(json.dumps({
                topic: [{'node': entry.node_name, 'reliability': entry.qos_profile.reliability.name}
                        for entry in entries] for topic, entries in endpoints.items()
            }, indent=2))
            return True

        recorder_ready = False
        startup_ready = False
        last_flush = 0
        last_capture_flush = 0
        try:
            while rclpy.ok():
                rclpy.spin_once(ros, timeout_sec=0.5)
                if not startup and not startup_ready:
                    Path('startup.ready').write_text(json.dumps(
                        {'wall_minus_monotonic_ns':time.time_ns()-time.monotonic_ns(),
                         'clock':True,'odom':True,'map':True,'tf':True}))
                    startup_ready = True
                now = time.monotonic()
                if now - last_capture_flush >= 0.5:
                    telemetry_file.flush()
                    last_capture_flush = now
                if now - last_flush >= 2:
                    if not recorder_ready:
                        recorder_ready = verify_capture_endpoints()
                    telemetry_file.flush()
                    scan_file.flush()
                    with lock:
                        stats_file.flush()
                    last_flush = now
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
        finally:
            telemetry_file.close()
            gz.unsubscribe(stats_topic)
    ros.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
