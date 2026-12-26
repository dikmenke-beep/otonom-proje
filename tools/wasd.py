import sys, time, termios, tty, select, rclpy
from geometry_msgs.msg import Twist
V = float(sys.argv[1]) if len(sys.argv) > 1 else 0.15
W = float(sys.argv[2]) if len(sys.argv) > 2 else 0.5
keys = {'w': (V, 0.0), 's': (-V, 0.0), 'a': (0.0, W), 'd': (0.0, -W)}
rclpy.init(); n = rclpy.create_node('wasd')
pub = n.create_publisher(Twist, 'cmd_vel', 10)
old = termios.tcgetattr(sys.stdin); tty.setcbreak(sys.stdin.fileno())
print("W ileri | S geri | A sola | D saga (basili tut) | Bosluk: dur | Q: cikis")
cur = (0.0, 0.0); last = 0.0
try:
    while True:
        r, _, _ = select.select([sys.stdin], [], [], 0.05)
        if r:
            c = sys.stdin.read(1).lower()
            if c == 'q': break
            cur = keys.get(c, (0.0, 0.0)); last = time.time()
        if time.time() - last > 0.8: cur = (0.0, 0.0)
        t = Twist(); t.linear.x, t.angular.z = cur; pub.publish(t)
finally:
    pub.publish(Twist()); termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
    n.destroy_node(); rclpy.shutdown()
