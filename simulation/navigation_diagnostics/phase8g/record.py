import csv
import json
import math
from pathlib import Path
import time

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage

TOPICS = {
    '/cmd_vel_nav': (TwistStamped, 'geometry_msgs/msg/TwistStamped'),
    '/cmd_vel': (TwistStamped, 'geometry_msgs/msg/TwistStamped'),
    '/odom': (Odometry, 'nav_msgs/msg/Odometry'),
    '/tf': (TFMessage, 'tf2_msgs/msg/TFMessage'),
}


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def main():
    rclpy.init()
    node = rclpy.create_node('phase8g_passive_recorder')
    deadline = time.monotonic() + 50
    while True:
        graph = {t: node.get_publishers_info_by_topic(t) for t in TOPICS}
        if all(p and all(e.topic_type == TOPICS[t][1] for e in p) for t,p in graph.items()):
            break
        if time.monotonic() > deadline:
            raise RuntimeError('Recorder endpoints unavailable')
        time.sleep(0.25)
    Path('topic_endpoints.json').write_text(json.dumps({
        t: [{'node': e.node_name, 'type': e.topic_type,
             'reliability': e.qos_profile.reliability.name, 'durability': e.qos_profile.durability.name}
            for e in endpoints]
        for t,endpoints in graph.items()
    }, indent=2))
    last_odom, last_tf = 0, 0
    with open('trace.csv', 'w', newline='', buffering=65536) as file:
        out = csv.writer(file)
        out.writerow(('wall_ns', 'monotonic_ns', 'topic', 'stamp_ns', 'x', 'y', 'yaw', 'vx', 'wz'))

        def emit(topic, stamp, now, *values):
            out.writerow((time.time_ns(), now, topic, stamp.sec*10**9+stamp.nanosec, *values))

        def command(msg, topic):
            emit(topic, msg.header.stamp, time.monotonic_ns(), '', '', '', msg.twist.linear.x, msg.twist.angular.z)

        def odom(msg):
            nonlocal last_odom
            now = time.monotonic_ns()
            if now - last_odom >= 200_000_000:
                pose, twist = msg.pose.pose, msg.twist.twist
                emit('/odom', msg.header.stamp, now, pose.position.x, pose.position.y,
                     yaw(pose.orientation), twist.linear.x, twist.angular.z)
                last_odom = now

        def transform(msg):
            nonlocal last_tf
            now = time.monotonic_ns()
            if now - last_tf < 500_000_000:
                return
            for frame in msg.transforms:
                if frame.header.frame_id == 'map' and frame.child_frame_id == 'odom':
                    tf = frame.transform
                    emit('/tf', frame.header.stamp, now, tf.translation.x, tf.translation.y, yaw(tf.rotation))
                    last_tf = now
                    break

        for topic,(msg_type,_) in TOPICS.items():
            reliability = (ReliabilityPolicy.RELIABLE if all(
                p.qos_profile.reliability == ReliabilityPolicy.RELIABLE for p in graph[topic])
                else ReliabilityPolicy.BEST_EFFORT)
            if topic.startswith('/cmd_vel'):
                callback = lambda msg, t=topic: command(msg,t)
                depth = 64
            else:
                callback = odom if topic == '/odom' else transform
                depth = 8
            node.create_subscription(msg_type, topic, callback, QoSProfile(depth=depth, reliability=reliability))

        def flush():
            file.flush()
            if last_odom and last_tf and not ready[0]:
                Path('recorder.ready').touch()
                ready[0] = True

        ready = [False]
        node.create_timer(4, flush)
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
