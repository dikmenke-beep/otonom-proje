"""telemetry: odometriden hiz ve iz yayini.

Abone:  /odom              nav_msgs/Odometry  (rf2o ya da EKF)
Yayin:  /robot_velocity    geometry_msgs/TwistStamped  robotun govde cercevesinde hizi
                           (linear.x ileri m/s, angular.z donus rad/s)
        /robot_speed       std_msgs/Float64  ileri hiz (grafik icin kolay)
        /trajectory        nav_msgs/Path     odom cercevesinde gidilen yol
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from std_msgs.msg import Float64


class Telemetry(Node):
    def __init__(self):
        super().__init__('telemetry')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('path_step', 0.02)      # m; bu kadar ilerleyince ize nokta ekle
        self.declare_parameter('path_max_points', 20000)
        self.step = float(self.get_parameter('path_step').value)
        self.max_points = int(self.get_parameter('path_max_points').value)
        self.pub_vel = self.create_publisher(TwistStamped, 'robot_velocity', 10)
        self.pub_speed = self.create_publisher(Float64, 'robot_speed', 10)
        self.pub_path = self.create_publisher(Path, 'trajectory', 10)
        self.path = Path()
        self.last_xy = None
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value, self.on_odom, 20)
        self.create_timer(1.0, self.publish_path)

    def on_odom(self, msg):
        vel = TwistStamped()
        vel.header.stamp = msg.header.stamp
        vel.header.frame_id = msg.child_frame_id or 'base_footprint'
        vel.twist = msg.twist.twist
        self.pub_vel.publish(vel)
        self.pub_speed.publish(Float64(data=float(msg.twist.twist.linear.x)))

        p = msg.pose.pose.position
        if self.last_xy is None or math.hypot(p.x - self.last_xy[0], p.y - self.last_xy[1]) >= self.step:
            self.last_xy = (p.x, p.y)
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose = msg.pose.pose
            self.path.header.frame_id = msg.header.frame_id or 'odom'
            self.path.poses.append(pose)
            if len(self.path.poses) > self.max_points:
                del self.path.poses[: len(self.path.poses) - self.max_points]

    def publish_path(self):
        if self.path.poses:
            self.path.header.stamp = self.get_clock().now().to_msg()
            self.pub_path.publish(self.path)


def main():
    rclpy.init()
    node = Telemetry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
