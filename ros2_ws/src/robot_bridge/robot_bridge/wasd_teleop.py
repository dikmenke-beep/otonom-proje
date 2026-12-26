"""wasd_teleop: WASD + Z ile basit klavye kontrolu.

Tuslar (bir kez bas, robot o hareketi surdurur):
  w ileri   s geri   a sola don   d saga don
  z dur (bosluk da durdurur)
  + / -  : lineer hizi %10 artir / azalt
  ] / [  : donus hizini %10 artir / azalt
  Ctrl+C : cik (robotu durdurur)

Secilen hareket, z'ye basilana kadar rate_hz ile SUREKLI /cmd_vel'e yayinlanir.
Boylece kopru (motor_bridge) varsayilan cmd_timeout (0.5 s) ile calisabilir.
"""

import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

MOVES = {
    "w": (1.0, 0.0, "ILERI"),
    "s": (-1.0, 0.0, "GERI"),
    "a": (0.0, 1.0, "SOLA"),
    "d": (0.0, -1.0, "SAGA"),
}
STOP_KEYS = ("z", " ")

HELP = """
WASD teleop
  w ileri | a sola | s geri | d saga | z dur
  + / - hiz | ] / [ donus hizi | Ctrl+C cikis
"""


class WasdTeleop(Node):
    def __init__(self):
        super().__init__("wasd_teleop")
        self.declare_parameter("speed", 0.3)      # m/s
        self.declare_parameter("turn", 1.5)       # rad/s
        self.declare_parameter("rate_hz", 20.0)
        self.speed = float(self.get_parameter("speed").value)
        self.turn = float(self.get_parameter("turn").value)
        self.period = 1.0 / float(self.get_parameter("rate_hz").value)
        self.pub = self.create_publisher(Twist, "cmd_vel", 10)

    def publish(self, lin, ang):
        msg = Twist()
        msg.linear.x = float(lin)
        msg.angular.z = float(ang)
        self.pub.publish(msg)

    def stop(self):
        for _ in range(3):
            self.publish(0.0, 0.0)
            time.sleep(0.02)


def read_latest_key(timeout):
    """timeout icinde gelen karakterlerden sonuncusunu dondur (birikmeyi onler)."""
    key = None
    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    while ready:
        key = sys.stdin.read(1)
        ready, _, _ = select.select([sys.stdin], [], [], 0)
    return key


def main(args=None):
    if not sys.stdin.isatty():
        print("wasd_teleop bir terminalde calistirilmali.")
        return
    rclpy.init(args=args)
    node = WasdTeleop()
    old = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())
    print(HELP)

    lin_dir, ang_dir, label = 0.0, 0.0, "DUR"
    try:
        while rclpy.ok():
            key = read_latest_key(node.period)
            if key is not None:
                k = key.lower()
                if k in MOVES:
                    lin_dir, ang_dir, label = MOVES[k]
                elif k in STOP_KEYS:
                    lin_dir, ang_dir, label = 0.0, 0.0, "DUR"
                    node.stop()
                elif k in "+=":
                    node.speed *= 1.1
                elif k == "-":
                    node.speed /= 1.1
                elif k == "]":
                    node.turn *= 1.1
                elif k == "[":
                    node.turn /= 1.1

            if label != "DUR":
                node.publish(lin_dir * node.speed, ang_dir * node.turn)

            sys.stdout.write(
                f"\r[{label:5s}] hiz {node.speed:.2f} m/s | donus {node.turn:.2f} rad/s   ")
            sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        print("\nCikildi, robot durduruldu.")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
