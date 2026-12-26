from glob import glob
from setuptools import setup

package_name = "robot_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Kerem Dikmen",
    description="ROS 2 - Arduino motor koprusu",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "motor_bridge = robot_bridge.motor_bridge_node:main",
            "wasd_teleop = robot_bridge.wasd_teleop:main",
            "mpu6050 = robot_bridge.mpu6050_node:main",
        ],
    },
)
