"""Run one isolated, paused-step Harmonic experiment and record its evidence."""

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from uuid import uuid4
import xml.etree.ElementTree as ET

from google.protobuf.json_format import MessageToJson, MessageToDict
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.laserscan_pb2 import LaserScan
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.scene_pb2 import Scene
from gz.msgs10.world_control_pb2 import WorldControl
from gz.msgs10.world_stats_pb2 import WorldStatistics
from gz.transport13 import Node


HERE = Path(__file__).resolve().parent
PACKAGE = Path('/opt/ros/jazzy/share/turtlebot3_gazebo')


def prepare_world(directory, static):
    root = ET.parse(HERE.parent / 'dynamic_world.sdf')
    config = json.loads((HERE.parent / 'obstacle_config.json').read_text())
    column = config['columns']['3']
    model = root.find(f'./world/model[@name="{column["model"]}"]')
    if not static:
        observer = ET.SubElement(root.find('world'), 'include')
        ET.SubElement(observer, 'uri').text = str(PACKAGE / 'models/turtlebot3_burger')
        ET.SubElement(observer, 'name').text = 'burger'
        ET.SubElement(observer, 'pose').text = '0.5 -1.65 0.01 0 0 0'
        model.find('static').text = 'false'
        ET.SubElement(model.find('link'), 'gravity').text = 'false'
        inertial = ET.SubElement(model.find('link'), 'inertial')
        ET.SubElement(inertial, 'pose').text = '0 0 0.25 0 0 0'
        ET.SubElement(inertial, 'mass').text = '1'
        inertia = ET.SubElement(inertial, 'inertia')
        for axis, value in [('ixx', '0.0264583333'), ('iyy', '0.0264583333'), ('izz', '0.01125')]:
            ET.SubElement(inertia, axis).text = value
    plugin = ET.SubElement(model, 'plugin', filename='libcolumn_motion.so',
                           name='dynamic_demo::ColumnMotion')
    x, y = column['end']
    parameters = dict(target_x=x, target_y=y, speed=config['speed_mps'], start_time=2,
                      pose_log=directory / 'poses.csv', contact_log=directory / 'contacts.csv',
                      bounds_log=directory / 'physics_bounds.csv')
    for tag, value in parameters.items():
        ET.SubElement(plugin, tag).text = str(value)
    path = directory / 'test_world.sdf'
    root.write(path, encoding='utf-8', xml_declaration=True)
    return path


def run(directory, static):
    world = prepare_world(directory, static)
    os.environ['GZ_PARTITION'] = f'column-phase4a-{uuid4().hex}'
    for key, path in [('GZ_SIM_RESOURCE_PATH', PACKAGE / 'models'),
                      ('GZ_SIM_SYSTEM_PLUGIN_PATH', HERE / 'build')]:
        os.environ[key] = os.pathsep.join(filter(None, (str(path), os.getenv(key))))
    os.environ['LIBGL_ALWAYS_SOFTWARE'] = '1'
    os.environ['GALLIUM_DRIVER'] = 'llvmpipe'
    node = Node()
    latest = WorldStatistics()
    latest_pose = Pose_V()
    events = []

    def stats(message):
        nonlocal latest
        latest = message

    def poses(message):
        nonlocal latest_pose
        latest_pose = message

    def request(service, message, response):
        ok, result = node.request('/world/default/' + service, message, type(message), response, 5000)
        if not ok or isinstance(result, Boolean) and not result.data:
            raise RuntimeError(f'Gazebo service failed: {service}')
        return result

    def snapshot(label):
        status = latest
        scene = request('scene/info', Empty(), Scene)
        events.append(dict(label=label, monotonic=time.monotonic(),
                           stats=MessageToDict(status, preserving_proto_field_name=True)))
        (directory / f'{label}.scene.json').write_text(MessageToJson(scene))
        (directory / f'{label}.dynamic_pose.json').write_text(MessageToJson(latest_pose))
        (directory / 'steps.json').write_text(json.dumps(events, indent=2) + '\n')
        print(label, status.iterations, status.sim_time, flush=True)
        return status

    def step(count):
        goal = latest.iterations + count
        request('control', WorldControl(pause=True, multi_step=count), Boolean)
        deadline = time.monotonic() + 50
        while latest.iterations < goal or not latest.paused:
            if server.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError(f'Gazebo failed to stop at iteration {goal}; last: {latest}')
            time.sleep(0.02)
        if latest.iterations != goal:
            raise RuntimeError(f'Gazebo overshot iteration {goal}')
        time.sleep(0.3)  # Allow the asynchronous scene and sensor publishers to drain.

    with (directory / 'server.log').open('w') as log, (directory / 'scan.jsonl').open('w') as scans:
        node.subscribe(WorldStatistics, '/world/default/stats', stats)
        node.subscribe(Pose_V, '/world/default/dynamic_pose/info', poses)

        def scan(message):
            scans.write(MessageToJson(message, indent=None) + '\n')
            scans.flush()

        node.subscribe(LaserScan, '/scan', scan)
        server = subprocess.Popen(['gz', 'sim', '-s', '-v4', str(world)], stdout=log,
                                  stderr=subprocess.STDOUT, start_new_session=True)
        try:
            deadline = time.monotonic() + 20
            while not latest.paused:
                if server.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError('Gazebo failed to start paused')
                time.sleep(0.05)
            step(1700)
            snapshot('initial')
            if static:
                step(1500)
                snapshot('static_after_command')
                return
            step(4300)
            first = snapshot('pause_start')
            time.sleep(3)
            second = snapshot('pause_end')
            if not first.paused or not second.paused or first.sim_time != second.sim_time:
                raise RuntimeError('Simulation advanced during the pause')
            step(9000)
            snapshot('arrived')
            step(2000)
            snapshot('hold')
        finally:
            if server.poll() is None:
                os.killpg(server.pid, signal.SIGINT)
                try:
                    server.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(server.pid, signal.SIGTERM)
                    server.wait(timeout=5)
            node.unsubscribe('/scan')
            (directory / 'shutdown.json').write_text(json.dumps({'exit_code': server.returncode}) + '\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path, help='New evidence directory')
    parser.add_argument('--static', action='store_true', help='Run the original static-body control')
    args = parser.parse_args()
    output = args.directory.resolve()
    output.mkdir(parents=True, exist_ok=False)
    run(output, args.static)
