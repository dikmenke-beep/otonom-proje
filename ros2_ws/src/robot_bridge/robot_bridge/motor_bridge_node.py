"""motor_bridge_node: ROS 2 <-> Arduino motor koprusu.

Abone:
  /cmd_vel             geometry_msgs/Twist          (v [m/s], w [rad/s])  -> acik cevrim voltaj esleme
  /motor_voltage_cmd   std_msgs/Float64MultiArray   [sag_V, sol_V] isaretli; DOGRUDAN voltaj test yolu
                                                    (geldiginde cmd_timeout suresince cmd_vel'e baskindir)
Yayin:
  /motor_voltage       geometry_msgs/Vector3Stamped  x = sag, y = sol  istenen (gonderilen) voltaj [V], isaretli
  /motor_pwm           geometry_msgs/Vector3Stamped  x = sag, y = sol  Arduino'nun o an uyguladigi PWM, isaretli

Seri protokol (Arduino motor_bridge.ino): "SagV,SolV,SwSag,SwSol\\n"
Node her periyotta (rate_hz) komut gonderir; komut gelmezse 0 gonderir. Arduino'nun kendi
TIMEOUT'u (300 ms) baglanti koparsa motorlari ayrica durdurur.
"""

import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Vector3Stamped
from std_msgs.msg import Float64MultiArray

from robot_bridge.bridge_logic import (
    twist_to_wheel_speeds,
    limit_wheel_speeds,
    speed_to_voltage,
    apply_kick,
    clamp_voltage,
    format_command,
    parse_reply,
)

try:
    import serial  # python3-serial
except ImportError:  # dry_run ile serial olmadan da calissin
    serial = None


class MotorBridge(Node):
    def __init__(self):
        super().__init__("motor_bridge")

        self.declare_parameter("port", "/dev/arduino")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("cmd_timeout", 0.5)        # s; bu surede komut gelmezse 0 V
        self.declare_parameter("track_width", 0.45)       # m; ETKIN teker acikligi (deneyle ayarla)
        self.declare_parameter("max_wheel_speed", 0.6)    # m/s; v_max voltajda yaklasik teker hizi (olc)
        self.declare_parameter("deadband_v", 2.75)        # V; 14.12 olcumu (tekerler havada)
        self.declare_parameter("min_drive_v", 0.0)        # V; SUREKLI taban: sifir olmayan her komut en az bu voltaji alir (0 = kapali)
        self.declare_parameter("zero_speed", 0.03)        # m/s; bundan kucuk teker hizi 0 V (taban voltaji kucuk komutlari sisirmesin)
        self.declare_parameter("kick_v", 0.0)             # V; KALKIS tekmesi: teker dururken baslatilinca kisa sure bu voltaj
        self.declare_parameter("kick_time", 0.3)          # s; tekmenin suresi
        self.declare_parameter("v_max", 6.0)              # V; Arduino'daki V_MAX ile ayni
        self.declare_parameter("dry_run", False)          # True: seri port yok, sadece log + topic

        p = lambda n: self.get_parameter(n).value
        self.port = p("port")
        self.baud = int(p("baud"))
        self.cmd_timeout = float(p("cmd_timeout"))
        self.track_width = float(p("track_width"))
        self.max_wheel_speed = float(p("max_wheel_speed"))
        self.deadband_v = float(p("deadband_v"))
        self.min_drive_v = float(p("min_drive_v"))
        self.zero_speed = float(p("zero_speed"))
        self.kick_v = float(p("kick_v"))
        self.kick_time = float(p("kick_time"))
        self.kick_enabled = True          # ham voltaj modunda (motor_voltage_cmd) tekme yok
        self.start_t = [0.0, 0.0]         # her tekerin bu yonde harekete basladigi an
        self.prev_sign = [0, 0]
        self.v_max = float(p("v_max"))
        self.dry_run = bool(p("dry_run"))

        self.pub_voltage = self.create_publisher(Vector3Stamped, "motor_voltage", 10)
        self.pub_pwm = self.create_publisher(Vector3Stamped, "motor_pwm", 10)
        self.create_subscription(Twist, "cmd_vel", self.on_cmd_vel, 10)
        self.create_subscription(Float64MultiArray, "motor_voltage_cmd", self.on_voltage_cmd, 10)

        self.target = (0.0, 0.0)          # (sag_V, sol_V) isaretli
        self.target_stamp = 0.0
        self.ser = None
        self.rx_buf = b""
        self.last_open_try = 0.0

        if self.dry_run:
            self.get_logger().warn("dry_run=True: seri port acilmayacak, komutlar sadece loglanacak.")
        else:
            if serial is None:
                raise RuntimeError("pyserial yok: sudo apt install python3-serial")
            self.open_serial()

        self.create_timer(1.0 / float(p("rate_hz")), self.on_timer)
        # Kalibrasyon degerleri calisirken degistirilebilsin:
        #   ros2 param set /motor_bridge max_wheel_speed 0.45
        self.add_on_set_parameters_callback(self.on_params)
        self.get_logger().info(
            f"motor_bridge hazir | port={self.port} track={self.track_width} m "
            f"max_speed={self.max_wheel_speed} m/s deadband={self.deadband_v} V min_drive={self.min_drive_v} V kick={self.kick_v} V/{self.kick_time} s v_max={self.v_max} V")

    def on_params(self, params):
        from rcl_interfaces.msg import SetParametersResult
        live = {"track_width", "max_wheel_speed", "deadband_v", "min_drive_v", "kick_v", "kick_time", "zero_speed"}
        for prm in params:
            if prm.name in live:
                try:
                    value = float(prm.value)
                except (TypeError, ValueError):
                    return SetParametersResult(successful=False, reason=f"{prm.name} sayi olmali")
                if value < 0.0 or (value == 0.0 and prm.name not in ("min_drive_v", "kick_v", "zero_speed")):
                    return SetParametersResult(successful=False, reason=f"{prm.name} gecersiz")
        for prm in params:
            if prm.name in live:
                setattr(self, prm.name, float(prm.value))
                self.get_logger().info(f"{prm.name} = {float(prm.value)} (canli guncellendi)")
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------------ seri
    def open_serial(self):
        self.last_open_try = time.monotonic()
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0)
        except Exception as e:  # noqa: BLE001
            self.ser = None
            self.get_logger().error(f"{self.port} acilamadi: {e}")
            return
        # Uno port acilinca resetlenir: READY bekle (en fazla 3 s)
        deadline = time.monotonic() + 3.0
        buf = b""
        while time.monotonic() < deadline:
            buf += self.ser.read(256)
            if b"READY" in buf:
                break
            time.sleep(0.05)
        if b"READY" in buf:
            self.get_logger().info(f"Arduino hazir ({self.port}).")
        else:
            self.get_logger().warn("READY gelmedi; yine de devam ediliyor.")
        self.rx_buf = b""

    def send_line(self, text):
        if self.dry_run:
            self.get_logger().info(f"[dry_run] -> {text}", throttle_duration_sec=1.0)
            return
        if self.ser is None:
            if time.monotonic() - self.last_open_try > 2.0:
                self.open_serial()
            return
        try:
            self.ser.write((text + "\n").encode("ascii"))
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"Seri yazma hatasi: {e}; yeniden baglanilacak.")
            self.close_serial()

    def read_replies(self):
        if self.ser is None:
            return
        try:
            self.rx_buf += self.ser.read(self.ser.in_waiting or 0)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"Seri okuma hatasi: {e}")
            self.close_serial()
            return
        *lines, self.rx_buf = self.rx_buf.split(b"\n")
        if len(self.rx_buf) > 256:  # bozuk veri birikmesin
            self.rx_buf = b""
        for raw in lines:
            r = parse_reply(raw.decode("ascii", errors="ignore"))
            if r is None:
                continue
            if r[0] == "OK":
                msg = Vector3Stamped()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = "base_link"
                msg.vector.x = float(r[1])
                msg.vector.y = float(r[2])
                self.pub_pwm.publish(msg)
            elif r[0] in ("ERR", "TIMEOUT", "READY"):
                self.get_logger().warn(f"Arduino: {r[0]}", throttle_duration_sec=1.0)

    def close_serial(self):
        try:
            if self.ser is not None:
                self.ser.close()
        finally:
            self.ser = None

    # ------------------------------------------------------------------ komutlar
    def on_cmd_vel(self, msg):
        vr, vl = twist_to_wheel_speeds(msg.linear.x, msg.angular.z, self.track_width)
        vr, vl = limit_wheel_speeds(vr, vl, self.max_wheel_speed)
        self.target = (
            speed_to_voltage(vr, self.max_wheel_speed, self.deadband_v, self.v_max, min_speed=self.zero_speed, min_drive_v=self.min_drive_v),
            speed_to_voltage(vl, self.max_wheel_speed, self.deadband_v, self.v_max, min_speed=self.zero_speed, min_drive_v=self.min_drive_v),
        )
        self.target_stamp = time.monotonic()
        self.kick_enabled = True

    def on_voltage_cmd(self, msg):
        if len(msg.data) != 2:
            self.get_logger().warn("motor_voltage_cmd iki deger ister: [sag_V, sol_V]")
            return
        self.target = (clamp_voltage(float(msg.data[0]), self.v_max),
                       clamp_voltage(float(msg.data[1]), self.v_max))
        self.target_stamp = time.monotonic()
        self.kick_enabled = False

    def on_timer(self):
        self.read_replies()
        if time.monotonic() - self.target_stamp > self.cmd_timeout:
            self.target = (0.0, 0.0)
        vr, vl = self.target
        now = time.monotonic()
        out = []
        for i, v in enumerate((vr, vl)):
            sign = (v > 0) - (v < 0)
            if sign != 0 and sign != self.prev_sign[i]:
                self.start_t[i] = now          # durdan kalkis ya da yon degisimi
            self.prev_sign[i] = sign
            if self.kick_enabled:
                v = apply_kick(v, now - self.start_t[i], self.kick_v, self.kick_time, self.v_max)
            out.append(v)
        vr, vl = out
        self.send_line(format_command(vr, vl, self.v_max))

        msg = Vector3Stamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.vector.x = float(clamp_voltage(vr, self.v_max))
        msg.vector.y = float(clamp_voltage(vl, self.v_max))
        self.pub_voltage.publish(msg)

    def stop(self):
        for _ in range(3):
            self.send_line("S")
            time.sleep(0.02)
        self.close_serial()


def main(args=None):
    rclpy.init(args=args)
    node = MotorBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
