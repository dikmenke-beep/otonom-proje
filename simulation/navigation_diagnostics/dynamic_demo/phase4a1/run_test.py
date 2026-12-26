"""Run one isolated, paused-step Harmonic experiment and record its evidence."""

import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
from uuid import uuid4
import xml.etree.ElementTree as ET

from google.protobuf.json_format import MessageToJson, MessageToDict
from gz.msgs10.laserscan_pb2 import LaserScan
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.world_stats_pb2 import WorldStatistics
from gz.transport13 import Node


HERE = Path(__file__).resolve().parent
PACKAGE = Path('/opt/ros/jazzy/share/turtlebot3_gazebo')


def prepare_world(directory, negative):
    root = ET.parse(HERE.parent / 'dynamic_world.sdf')
    config = json.loads((HERE.parent / 'obstacle_config.json').read_text())
    column = config['columns']['3']
    model = root.find(f'./world/model[@name="{column["model"]}"]')
    x, y = column['end'] if negative else (0.91, -2.22)
    dx, dy = x - column['start'][0], y - column['start'][1]
    length = math.hypot(dx, dy)
    if not negative:
        observer = ET.SubElement(root.find('world'), 'include')
        ET.SubElement(observer, 'uri').text = str(PACKAGE / 'models/turtlebot3_burger')
        ET.SubElement(observer, 'name').text = 'burger'
        ET.SubElement(observer, 'pose').text = '0.5 -1.65 0.01 0 0 0'
    model.find('static').text = 'false'
    model.find('pose').text = '1.1 -1.1 0.002 0 0 0'
    link = model.find('link')
    collision = link.find('collision')
    collision.set('name', 'three_one_collision')
    inertial = ET.SubElement(link, 'inertial')
    ET.SubElement(inertial, 'pose').text = '0 0 0.25 0 0 0'
    ET.SubElement(inertial, 'mass').text = '1'
    inertia = ET.SubElement(inertial, 'inertia')
    for axis, value in [('ixx', '0.0264583333'), ('iyy', '0.0264583333'), ('izz', '0.01125')]:
        ET.SubElement(inertia, axis).text = value
    joint = ET.SubElement(model, 'joint', name='travel_joint', type='prismatic')
    ET.SubElement(joint, 'parent').text = 'world'
    ET.SubElement(joint, 'child').text = link.get('name')
    axis = ET.SubElement(joint, 'axis')
    ET.SubElement(axis, 'xyz').text = f'{dx / length:.17g} {dy / length:.17g} 0'
    damping = ET.SubElement(axis, 'dynamics')
    ET.SubElement(damping, 'damping').text = '25.0'
    limit = ET.SubElement(axis, 'limit')
    for tag, value in [('lower', '0'), ('upper', str(length + 0.02)), ('effort', '10'), ('velocity', '0.1')]:
        ET.SubElement(limit, tag).text = value
    plugin = ET.SubElement(model, 'plugin', filename='libcolumn_motion.so',
                           name='dynamic_demo::ColumnMotion')
    parameters = dict(target_x=x, target_y=y, speed=config['speed_mps'], start_time=2,
                      pose_log=directory / 'poses.csv', contact_log=directory / 'contacts.csv',
                      bounds_log=directory / 'physics_bounds.csv',
                      tracking_log=directory / 'tracking.csv', event_log=directory / 'events.csv')
    for tag, value in parameters.items():
        ET.SubElement(plugin, tag).text = str(value)
    path = directory / 'test_world.sdf'
    root.write(path, encoding='utf-8', xml_declaration=True)
    return path


def run(directory, negative):
    world = prepare_world(directory, negative)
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

    def snapshot(label):
        status = latest
        events.append(dict(label=label, monotonic=time.monotonic(),
                           stats=MessageToDict(status, preserving_proto_field_name=True)))
        (directory / f'{label}.dynamic_pose.json').write_text(MessageToJson(latest_pose))
        (directory / 'steps.json').write_text(json.dumps(events, indent=2) + '\n')
        print(label, status.iterations, status.sim_time, flush=True)
        return status

    def step(count):
        initial_iteration = latest.iterations
        goal = initial_iteration + count
        # The separate CLI process lets Python receive statistics during the
        # service call and avoids coupling control replies to sensor callbacks.
        reply = subprocess.run(
            ['gz', 'service', '-s', '/world/default/control', '--reqtype',
             'gz.msgs.WorldControl', '--reptype', 'gz.msgs.Boolean',
             '--timeout', '15000', '--req', f'pause: true, multi_step: {count}'],
            capture_output=True, text=True, timeout=20,
        )
        if 'data: true' not in reply.stdout:
            # Confirm an accepted step from observed time; never reissue it.
            deadline = time.monotonic() + 3
            while latest.iterations <= initial_iteration and time.monotonic() < deadline:
                time.sleep(0.05)
            if latest.iterations <= initial_iteration:
                raise RuntimeError(f'Control command did not advance the world: {reply.stdout} {reply.stderr}')
            print(f'Control reply timed out; observed progress toward {goal}', flush=True)
        deadline = time.monotonic() + 90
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
            step(4300)
            first = snapshot('pause_start')
            time.sleep(3)
            second = snapshot('pause_end')
            if not first.paused or not second.paused or first.sim_time != second.sim_time:
                raise RuntimeError('Simulation advanced during the pause')
            step(12000)
            snapshot('after_travel_window')
            step(6000)
            snapshot('end')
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
    parser.add_argument('--negative', action='store_true', help='Run the blocked path without a robot')
    args = parser.parse_args()
    output = args.directory.resolve()
    output.mkdir(parents=True, exist_ok=False)
    run(output, args.negative)
