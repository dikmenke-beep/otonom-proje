"""scan_filter: /scan -> /scan_filtered

Robotun kendi parcalarina carpan cok yakin olcumleri ve istenen aci araliklarini 'inf' yapar
(rf2o, SLAM ve Nav2 bunlari engel ya da sabit dunya sanmasin).
Parametreler canli degistirilebilir:  ros2 param set /scan_filter min_range 0.15
"""
import math

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def filter_ranges(ranges, angle_min, angle_increment, min_range, max_range, ignore):
    """ignore: [(bas_derece, son_derece), ...] LiDAR cercevesinde, -180..180 ya da 0..360."""
    out = []
    spans = [((a % 360.0), (b % 360.0)) for a, b in ignore if a != b]
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < min_range or r > max_range:
            out.append(math.inf)
            continue
        deg = math.degrees(angle_min + i * angle_increment) % 360.0
        blocked = False
        for a, b in spans:
            if (a <= b and a <= deg <= b) or (a > b and (deg >= a or deg <= b)):
                blocked = True
                break
        out.append(math.inf if blocked else r)
    return out


class ScanFilter(Node):
    def __init__(self):
        super().__init__('scan_filter')
        self.declare_parameter('min_range', 0.12)
        self.declare_parameter('max_range', 10.0)
        self.declare_parameter('ignore_angles', [0.0, 0.0])
        self.load()
        self.add_on_set_parameters_callback(self.on_params)
        # Reliable yayin: hem 'reliable' (rf2o) hem 'best effort' (SLAM, Nav2) aboneler alabilir
        self.pub = self.create_publisher(LaserScan, 'scan_filtered', 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)

    def load(self, overrides=None):
        get = lambda n: (overrides or {}).get(n, self.get_parameter(n).value)
        self.min_range = float(get('min_range'))
        self.max_range = float(get('max_range'))
        angles = list(get('ignore_angles'))
        self.ignore = list(zip(angles[0::2], angles[1::2]))

    def on_params(self, params):
        values = {p.name: p.value for p in params}
        if 'ignore_angles' in values and len(values['ignore_angles']) % 2:
            return SetParametersResult(successful=False, reason='ignore_angles cift sayida olmali')
        self.load(values)
        self.get_logger().info(f'min_range={self.min_range} max_range={self.max_range} ignore={self.ignore}')
        return SetParametersResult(successful=True)

    def on_scan(self, msg):
        msg.ranges = filter_ranges(msg.ranges, msg.angle_min, msg.angle_increment,
                                   self.min_range, self.max_range, self.ignore)
        if msg.intensities:
            msg.intensities = [0.0 if math.isinf(r) else v for r, v in zip(msg.ranges, msg.intensities)]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ScanFilter()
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
