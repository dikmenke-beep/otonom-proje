import json
import time
from pathlib import Path

import rclpy
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
)
from rclpy.serialization import serialize_message

from nav_msgs.msg import Path as NavPath
from nav_msgs.msg import OccupancyGrid
from map_msgs.msg import OccupancyGridUpdate
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage


def main():
    rclpy.init()
    node = rclpy.create_node("phase15j_evidence")

    folder = Path("evidence")
    folder.mkdir(exist_ok=False)

    index = (folder / "index.jsonl").open(
        "x", buffering=262144
    )

    binary = (folder / "messages.cdr").open(
        "xb", buffering=1048576
    )

    topics = {
        "/plan": NavPath,
        "/map": OccupancyGrid,
        "/global_costmap/costmap": OccupancyGrid,
        "/global_costmap/costmap_updates": OccupancyGridUpdate,
        "/scan": LaserScan,
        "/tf": TFMessage,
        "/tf_static": TFMessage,
    }

    counts = {topic: 0 for topic in topics}
    subscriptions = []

    def capture(topic, msg):
        counts[topic] += 1

        name = (
            topic.strip("/").replace("/", "_")
            + f"_{counts[topic]:07d}.cdr"
        )

        now = time.monotonic_ns()
        stamp = None
        frame = None

        if hasattr(msg, "header"):
            h = msg.header
            stamp = (
                h.stamp.sec * 10**9
                + h.stamp.nanosec
            )
            frame = h.frame_id

        payload = serialize_message(msg)
        offset = binary.tell()
        binary.write(payload)

        index.write(json.dumps({
            "topic": topic,
            "monotonic_ns": now,
            "stamp_ns": stamp,
            "frame": frame,
            "file": "messages.cdr",
            "offset": offset,
            "length": len(payload),
        }) + "\n")

    for topic, message in topics.items():
        if topic in (
            "/map",
            "/global_costmap/costmap",
            "/tf_static",
        ):
            qos = QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
        else:
            qos = QoSProfile(
                depth=30,
                reliability=ReliabilityPolicy.BEST_EFFORT,
            )

        subscriptions.append(
            node.create_subscription(
                message,
                topic,
                lambda msg, t=topic: capture(t, msg),
                qos,
            )
        )

    print("Evidence recorder started", flush=True)

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)

            if all(counts[t] > 0 for t in (
                "/map",
                "/global_costmap/costmap",
                "/scan",
                "/tf",
                "/tf_static",
            )):
                ready = Path("evidence.ready")
                if not ready.exists():
                    ready.write_text(
                        json.dumps(counts)
                    )
                    print("Evidence recorder ready",
                          flush=True)

    except (
        KeyboardInterrupt,
        rclpy.executors.ExternalShutdownException,
    ):
        pass

    finally:
        binary.close()
        index.close()

        Path("evidence-counts.json").write_text(
            json.dumps(counts, indent=2)
        )

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
