import csv
import json
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

TOPICS = {
    '/cmd_vel_nav': (TwistStamped, 'geometry_msgs/msg/TwistStamped', 'controller_server'),
    '/cmd_vel': (TwistStamped, 'geometry_msgs/msg/TwistStamped', 'collision_monitor'),
    '/odom': (Odometry, 'nav_msgs/msg/Odometry', None),
    '/clock': (Clock, 'rosgraph_msgs/msg/Clock', None),
    '/tf': (TFMessage, 'tf2_msgs/msg/TFMessage', None),
}


def stamp(t):
    return t.sec * 1_000_000_000 + t.nanosec


def yaw(q):
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


def main():
    rclpy.init()
    node = rclpy.create_node('phase8c_passive_recorder')
    deadline = time.monotonic() + 40
    while time.monotonic() < deadline:
        graph = {}
        for topic, (_, type_name, publisher) in TOPICS.items():
            publishers = node.get_publishers_info_by_topic(topic)
            if publishers and all(p.topic_type == type_name for p in publishers):
                if publisher is None or any(p.node_name == publisher for p in publishers):
                    graph[topic] = publishers
        if len(graph) == len(TOPICS):
            break
        time.sleep(0.2)
    else:
        raise RuntimeError(f'Missing expected graph endpoints: {TOPICS.keys() - graph.keys()}')
    def describe(endpoint):
        qos = endpoint.qos_profile
        return dict(node=endpoint.node_name, namespace=endpoint.node_namespace,
                    type=endpoint.topic_type, reliability=qos.reliability.name,
                    durability=qos.durability.name, history=qos.history.name, depth=qos.depth,
                    liveliness=qos.liveliness.name, deadline_ns=qos.deadline.nanoseconds,
                    lifespan_ns=qos.lifespan.nanoseconds)
    Path('topic_endpoints.json').write_text(json.dumps({
        topic: dict(publishers=[describe(p) for p in publishers],
                    subscribers=[describe(s) for s in node.get_subscriptions_info_by_topic(topic)])
        for topic, publishers in graph.items()
    }, indent=2))
    clock_node = rclpy.create_node('phase8c_clock_sampler')
    last = {}
    ready = False
    seen = set()
    with open('trace.csv', 'w', newline='', buffering=65536) as out:
        rows = csv.writer(out)
        rows.writerow(('wall_ns', 'monotonic_ns', 'topic', 'stamp_ns', 'x', 'y', 'yaw', 'vx', 'wz'))
        def sample(topic, msg):
            now = time.monotonic_ns()
            period = {'/tf': 500_000_000, '/odom': 100_000_000}.get(topic, 0)
            if now - last.get(topic, 0) < period:
                return
            if topic == '/tf':
                transform = next((t for t in msg.transforms if t.header.frame_id == 'map'
                                  and t.child_frame_id == 'odom'), None)
                if transform is None:
                    return
                t = transform.transform
                row = (stamp(transform.header.stamp), t.translation.x, t.translation.y, yaw(t.rotation))
            elif topic == '/clock':
                row = (stamp(msg.clock),)
            elif topic == '/odom':
                pose, twist = msg.pose.pose, msg.twist.twist
                row = (stamp(msg.header.stamp), pose.position.x, pose.position.y,
                       yaw(pose.orientation), twist.linear.x, twist.angular.z)
            else:
                row = (stamp(msg.header.stamp), '', '', '', msg.twist.linear.x, msg.twist.angular.z)
            rows.writerow((time.time_ns(), now, topic, *row))
            seen.add(topic)
            last[topic] = now
        for topic, (msg_type, _, _) in TOPICS.items():
            reliable = all(p.qos_profile.reliability == ReliabilityPolicy.RELIABLE for p in graph[topic])
            qos = QoSProfile(depth=50 if topic.startswith('/cmd_vel') else 8,
                             reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)
            if topic == '/clock':
                qos.depth = 1
                clock_sub = clock_node.create_subscription(msg_type, topic, lambda _: None, qos)
            else:
                node.create_subscription(msg_type, topic, lambda msg, t=topic: sample(t, msg), qos)
        next_clock = time.monotonic()
        next_flush = next_clock + 2
        first_clock = None
        latest_clock = None
        deadline = time.monotonic() + 40
        try:
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=max(0.0, next_clock - time.monotonic()))
                now = time.monotonic()
                if now >= next_clock:
                    next_clock = now + 0.1
                    # Keep the depth-one clock reader out of the executor. Take
                    # only one latest sample per wall-time tick.
                    with clock_sub.handle:
                        packet = clock_sub.handle.take_message(Clock, False)
                    if packet is not None:
                        msg, _ = packet
                        latest_clock = stamp(msg.clock)
                        if first_clock is None:
                            first_clock = latest_clock
                        sample('/clock', msg)
                if now >= next_flush:
                    out.flush()
                    next_flush = now + 2
                if {'/clock', '/odom', '/tf'} <= seen and latest_clock > first_clock:
                    if not ready:
                        out.flush()
                        Path('recorder.ready').touch()
                        ready = True
                elif not ready and now > deadline:
                    raise RuntimeError(f'Missing live clock, odometry or map transform. Seen {seen}')
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
    clock_node.destroy_node()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
