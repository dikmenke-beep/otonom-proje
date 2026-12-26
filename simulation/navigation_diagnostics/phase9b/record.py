import csv
import json
from pathlib import Path
import time

from nav_msgs.msg import Path as NavPath
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message
from tf2_msgs.msg import TFMessage

PREFIX = '/global_costmap/'


def stamp(t):
    return t.sec*10**9 + t.nanosec


def pose(p):
    return [p.position.x, p.position.y, p.orientation.z, p.orientation.w]


def update_dimensions(msg):
    if hasattr(msg, 'size_x'):
        return msg.size_x, msg.size_y
    return msg.width, msg.height


def main():
    rclpy.init()
    node = rclpy.create_node('phase9b_costmap_recorder')
    deadline = time.monotonic() + 55
    while True:
        topics = dict(node.get_topic_names_and_types())
        grid = next((PREFIX+n for n in ('costmap_raw','costmap') if PREFIX+n in topics), None)
        required = ('/plan','/odom','/tf')
        if grid and all(t in topics for t in required):
            selected = [*required, grid]
            update = grid+'_updates'
            if update in topics:
                selected.append(update)
            graph = {t: node.get_publishers_info_by_topic(t) for t in selected}
            if all(graph.values()):
                break
        if time.monotonic() > deadline:
            raise RuntimeError('Required diagnostic topics unavailable')
        time.sleep(0.25)
    Path('topic_endpoints.json').write_text(json.dumps({
        t: [{'node': e.node_name, 'type': e.topic_type,
             'reliability': e.qos_profile.reliability.name, 'durability': e.qos_profile.durability.name}
            for e in graph[t]]
        for t in selected
    }, indent=2))
    counts = {}
    last = {}
    with open('trace.csv','w',newline='',buffering=65536) as trace, \
         open('events.jsonl','w',buffering=65536) as events, \
         open('cells.bin','wb',buffering=131072) as cells:
        writer = csv.writer(trace)
        writer.writerow(('wall_ns','monotonic_ns','topic','stamp_ns','x','y','qz','qw'))

        def event(kind, msg, now, **data):
            events.write(json.dumps(dict(kind=kind, wall_ns=time.time_ns(), monotonic_ns=now,
                                         stamp_ns=stamp(msg.header.stamp), frame=msg.header.frame_id,
                                         **data), separators=(',',':'))+'\n')
            counts[kind] = counts.get(kind, 0)+1

        def retain(msg, topic):
            now = time.monotonic_ns()
            if topic == '/plan':
                event('plan',msg,now,poses=[pose(p.pose) for p in msg.poses])
            elif topic in (grid,update):
                data = bytes(memoryview(msg.data).cast('B')) if hasattr(msg.data,'typecode') else bytes(x & 255 for x in msg.data)
                offset = cells.tell()
                cells.write(data)
                if topic == grid:
                    info = msg.metadata if hasattr(msg,'metadata') else msg.info
                    width,height = (info.size_x,info.size_y) if hasattr(info,'size_x') else (info.width,info.height)
                    event('grid',msg,now,offset=offset,size=len(data),width=width,height=height,
                          resolution=info.resolution,origin=pose(info.origin),raw=hasattr(msg,'metadata'))
                else:
                    width, height = update_dimensions(msg)
                    event('update',msg,now,offset=offset,size=len(data),
                          x=msg.x,y=msg.y,width=width,height=height)
            elif topic == '/odom':
                if now - last.get(topic,0) >= 200_000_000:
                    writer.writerow((time.time_ns(),now,topic,stamp(msg.header.stamp),*pose(msg.pose.pose)))
                    last[topic] = now
            elif topic == '/tf':
                for tf in msg.transforms:
                    key = tf.header.frame_id+'>'+tf.child_frame_id
                    if key not in ('map>odom','odom>base_footprint') or now-last.get(key,0)<300_000_000:
                        continue
                    t,q = tf.transform.translation,tf.transform.rotation
                    writer.writerow((time.time_ns(),now,key,stamp(tf.header.stamp),t.x,t.y,q.z,q.w))
                    last[key] = now

        for topic in selected:
            msg_type = get_message(topics[topic][0])
            reliable = all(e.qos_profile.reliability == ReliabilityPolicy.RELIABLE for e in graph[topic])
            durable = all(e.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for e in graph[topic])
            qos = QoSProfile(depth=16 if topic.startswith(PREFIX) else 8,
                             reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL if durable else DurabilityPolicy.VOLATILE)
            node.create_subscription(msg_type,topic,lambda msg,t=topic: retain(msg,t),qos)
        ready = False

        def flush():
            nonlocal ready
            trace.flush()
            events.flush()
            cells.flush()
            if not ready and counts.get('grid') and {'/odom','map>odom','odom>base_footprint'} <= last.keys():
                Path('recorder.ready').touch()
                ready = True

        node.create_timer(3,flush)
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
