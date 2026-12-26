import csv
import json
import os
from pathlib import Path
import signal
import threading
import time

from gz.msgs10.world_stats_pb2 import WorldStatistics
from gz.transport13 import Node
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage


def ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nsec


def main():
    rclpy.init()
    ros = rclpy.create_node('phase9e_measurement')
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

        def tf(msg):
            tf_seen.update((t.header.frame_id,t.child_frame_id) for t in msg.transforms)
            if {('map','odom'),('odom','base_footprint')} <= tf_seen:
                ros.destroy_subscription(startup.pop('tf'))

        startup['clock'] = ros.create_subscription(Clock, '/clock', clock, qos)
        startup['odom'] = ros.create_subscription(Odometry, '/odom', odom, qos)
        startup['tf'] = ros.create_subscription(TFMessage, '/tf', tf, qos)
        startup_ready = False
        last_flush = 0
        try:
            while rclpy.ok():
                rclpy.spin_once(ros, timeout_sec=0.5)
                if not startup and not startup_ready:
                    Path('startup.ready').write_text(json.dumps(
                        {'wall_minus_monotonic_ns':time.time_ns()-time.monotonic_ns(),
                         'clock':True,'odom':True,'tf':True}))
                    startup_ready = True
                now = time.monotonic()
                if now - last_flush >= 2:
                    scan_file.flush()
                    with lock:
                        stats_file.flush()
                    last_flush = now
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
        finally:
            gz.unsubscribe(stats_topic)
    ros.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
