"""ROS olmayan ortamda (bilgisayar) saf fonksiyon testleri icin sahte moduller."""
import sys
import types

try:
    import rclpy  # noqa: F401
except ImportError:
    for name in ['rclpy', 'rclpy.node', 'rclpy.qos', 'rcl_interfaces', 'rcl_interfaces.msg',
                 'sensor_msgs', 'sensor_msgs.msg']:
        sys.modules[name] = types.ModuleType(name)
    sys.modules['rclpy.node'].Node = object
    sys.modules['rclpy.qos'].qos_profile_sensor_data = None
    sys.modules['rcl_interfaces.msg'].SetParametersResult = object
    sys.modules['sensor_msgs.msg'].LaserScan = object
