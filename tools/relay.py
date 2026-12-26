#!/usr/bin/env python3
"""/cmd_vel_nav -> /cmd_vel aktarıcısı.

Nav2'nin controller_server'ı hız komutunu /cmd_vel_nav'a yazar (nav.launch.py remap).
Normalde collision_monitor bunu süzüp /cmd_vel'e verir. Gerçek robotta collision_monitor
robotu gereksiz yere durdurduğu için kapatıyoruz (lifecycle deactivate); bu düğüm de
komutu olduğu gibi motor köprüsüne (/cmd_vel, geometry_msgs/Twist) iletir.

Kullanım (Pi'de, Nav2 açıldıktan ve collision_monitor kapatıldıktan sonra):
    python3 ~/relay.py
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class Relay(Node):
    def __init__(self):
        super().__init__('cmd_vel_relay')
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Twist, 'cmd_vel_nav', self.pub.publish, 10)
        self.get_logger().info('relay: /cmd_vel_nav -> /cmd_vel')


def main():
    rclpy.init()
    node = Relay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())   # çıkarken robotu durdur
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
