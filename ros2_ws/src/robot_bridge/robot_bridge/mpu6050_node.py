"""mpu6050_node: GY-521 (MPU-6050) IMU'yu I2C'den okuyup sensor_msgs/Imu yayinlar.

Baglanti (Raspberry Pi 5):
  VCC -> Pin 1 (3.3V)   GND -> Pin 6   SCL -> Pin 5 (GPIO3)   SDA -> Pin 3 (GPIO2)
  AD0 bos (adres 0x68)

Yayin:
  imu/data_raw   sensor_msgs/Imu   ivme [m/s^2] + acisal hiz [rad/s], oryantasyon YOK
                 (orientation_covariance[0] = -1). Oryantasyon icin imu_filter_madgwick
                 bu topic'i alip imu/data yayinlar.
  imu/temperature sensor_msgs/Temperature

Baslangicta gyro sifir-kaymasi (bias) olculur: robot bu sirada HAREKETSIZ olmali.
"""

import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, Temperature

try:
    from smbus2 import SMBus
except ImportError:
    SMBus = None

G = 9.80665

# Registerlar
PWR_MGMT_1 = 0x6B
SMPLRT_DIV = 0x19
CONFIG = 0x1A
GYRO_CONFIG = 0x1B
ACCEL_CONFIG = 0x1C
ACCEL_XOUT_H = 0x3B
WHO_AM_I = 0x75

GYRO_RANGES = {250: (0x00, 131.0), 500: (0x08, 65.5), 1000: (0x10, 32.8), 2000: (0x18, 16.4)}
ACCEL_RANGES = {2: (0x00, 16384.0), 4: (0x08, 8192.0), 8: (0x10, 4096.0), 16: (0x18, 2048.0)}


def to_int16(hi, lo):
    v = (hi << 8) | lo
    return v - 65536 if v & 0x8000 else v


def parse_block(raw, accel_lsb, gyro_lsb):
    """14 baytlik blok -> (ax, ay, az [m/s^2], temp [C], gx, gy, gz [rad/s])."""
    vals = [to_int16(raw[i], raw[i + 1]) for i in range(0, 14, 2)]
    ax, ay, az, t, gx, gy, gz = vals
    acc = [a / accel_lsb * G for a in (ax, ay, az)]
    temp = t / 340.0 + 36.53
    gyr = [math.radians(g / gyro_lsb) for g in (gx, gy, gz)]
    return acc[0], acc[1], acc[2], temp, gyr[0], gyr[1], gyr[2]


class Mpu6050Node(Node):
    def __init__(self):
        super().__init__("mpu6050")
        self.declare_parameter("bus", 1)
        self.declare_parameter("address", 0x68)
        self.declare_parameter("frame_id", "imu_link")
        self.declare_parameter("rate_hz", 100.0)
        self.declare_parameter("gyro_range_dps", 500)
        self.declare_parameter("accel_range_g", 4)
        self.declare_parameter("calib_samples", 300)     # ~3 s; robot hareketsiz olmali

        p = lambda n: self.get_parameter(n).value
        if SMBus is None:
            raise RuntimeError("smbus2 yok: sudo apt install python3-smbus2")
        self.bus = SMBus(int(p("bus")))
        self.addr = int(p("address"))
        self.frame_id = p("frame_id")
        gsel, self.gyro_lsb = GYRO_RANGES[int(p("gyro_range_dps"))]
        asel, self.accel_lsb = ACCEL_RANGES[int(p("accel_range_g"))]

        who = self.bus.read_byte_data(self.addr, WHO_AM_I)
        if who != 0x68:
            self.get_logger().warn(f"WHO_AM_I=0x{who:02X} (beklenen 0x68). Klon cip olabilir, devam ediliyor.")
        self.bus.write_byte_data(self.addr, PWR_MGMT_1, 0x01)   # uyandir, saat = gyro X PLL
        time.sleep(0.1)
        self.bus.write_byte_data(self.addr, CONFIG, 0x03)       # DLPF ~44 Hz
        self.bus.write_byte_data(self.addr, SMPLRT_DIV, 0x04)   # 1 kHz / 5 = 200 Hz ic ornekleme
        self.bus.write_byte_data(self.addr, GYRO_CONFIG, gsel)
        self.bus.write_byte_data(self.addr, ACCEL_CONFIG, asel)
        time.sleep(0.05)

        self.gyro_bias = self.calibrate(int(p("calib_samples")))
        self.get_logger().info(
            "Gyro bias [rad/s]: " + ", ".join(f"{b:+.4f}" for b in self.gyro_bias))

        self.pub_imu = self.create_publisher(Imu, "imu/data_raw", 10)
        self.pub_temp = self.create_publisher(Temperature, "imu/temperature", 10)
        self.create_timer(1.0 / float(p("rate_hz")), self.on_timer)
        self.get_logger().info(f"MPU-6050 hazir (bus {p('bus')}, adres 0x{self.addr:02X}).")

    def read(self):
        raw = self.bus.read_i2c_block_data(self.addr, ACCEL_XOUT_H, 14)
        return parse_block(raw, self.accel_lsb, self.gyro_lsb)

    def calibrate(self, n):
        self.get_logger().info(f"Gyro kalibrasyonu: {n} ornek, robotu HAREKETSIZ tut...")
        s = [0.0, 0.0, 0.0]
        for _ in range(n):
            _, _, _, _, gx, gy, gz = self.read()
            s[0] += gx
            s[1] += gy
            s[2] += gz
            time.sleep(0.01)
        return [v / n for v in s]

    def on_timer(self):
        try:
            ax, ay, az, temp, gx, gy, gz = self.read()
        except OSError as e:
            self.get_logger().warn(f"I2C okuma hatasi: {e}", throttle_duration_sec=2.0)
            return
        now = self.get_clock().now().to_msg()

        msg = Imu()
        msg.header.stamp = now
        msg.header.frame_id = self.frame_id
        msg.orientation_covariance[0] = -1.0            # oryantasyon yok
        msg.angular_velocity.x = gx - self.gyro_bias[0]
        msg.angular_velocity.y = gy - self.gyro_bias[1]
        msg.angular_velocity.z = gz - self.gyro_bias[2]
        msg.linear_acceleration.x = ax
        msg.linear_acceleration.y = ay
        msg.linear_acceleration.z = az
        gv = 0.0003   # (rad/s)^2, kaba deger
        av = 0.02     # (m/s^2)^2, kaba deger
        msg.angular_velocity_covariance = [gv, 0.0, 0.0, 0.0, gv, 0.0, 0.0, 0.0, gv]
        msg.linear_acceleration_covariance = [av, 0.0, 0.0, 0.0, av, 0.0, 0.0, 0.0, av]
        self.pub_imu.publish(msg)

        t = Temperature()
        t.header.stamp = now
        t.header.frame_id = self.frame_id
        t.temperature = temp
        self.pub_temp.publish(t)


def main(args=None):
    rclpy.init(args=args)
    node = Mpu6050Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
