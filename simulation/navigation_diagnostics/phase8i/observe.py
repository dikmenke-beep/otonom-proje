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
from rosgraph_msgs.msg import Clock


def ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nsec


def main():
    rclpy.init()
    ros = rclpy.create_node('phase8i_measurement')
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
        first_clock = None
        clock_subscription = None

        def check_clock(msg):
            nonlocal first_clock
            stamp = msg.clock.sec * 10**9 + msg.clock.nanosec
            if first_clock is None:
                first_clock = stamp
            elif stamp > first_clock:
                Path('clock.ready').touch()
                ros.destroy_subscription(clock_subscription)

        clock_subscription = ros.create_subscription(Clock, '/clock', check_clock, qos)
        last_flush = 0
        try:
            while rclpy.ok():
                rclpy.spin_once(ros, timeout_sec=0.5)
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
