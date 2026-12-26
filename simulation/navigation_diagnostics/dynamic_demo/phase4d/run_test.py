"""Run one isolated, paused-step Harmonic experiment and record its evidence."""

import argparse
import csv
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


CONFIG = json.loads((HERE / 'experiment.json').read_text())
SEQUENCES = {'4': [(4, 'outbound')], '7': [(7, 'outbound')],
             'combined': [(3, 'outbound'), (4, 'outbound'), (7, 'outbound')],
             'negative': [(3, 'outbound')], 'safety': []}
INITIAL_NAMES = {3: 'three_one', 4: 'two_three', 7: 'one_three'}


def add_column(world, owner, directory, number):
    column = CONFIG['columns'][str(number)]
    model = world.find(f'model[@name="{column["model"]}"]')
    x, y = column['end']
    sx, sy = column['start']
    dx, dy = x-sx, y-sy
    length = math.hypot(dx, dy)
    model.find('static').text = 'false'
    model.find('pose').text = f'{sx} {sy} 0.002 0 0 0'
    link = model.find('link')
    collision = link.find('collision')
    collision.set('name', INITIAL_NAMES[number] + '_collision')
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
    ET.SubElement(ET.SubElement(axis, 'dynamics'), 'damping').text = '25.0'
    limit = ET.SubElement(axis, 'limit')
    # Put column 4's commanded home inside its joint limits, as with its
    # outbound target. A stop at home can be engaged by a later solver step
    # even after the velocity servo has settled.
    lower = '-0.02' if number == 4 else '0'
    for tag, value in [('lower', lower), ('upper', str(length + 0.02)), ('effort', '10'), ('velocity', '0.1')]:
        ET.SubElement(limit, tag).text = value
    item = ET.SubElement(owner, 'column')
    parameters = dict(number=number, model=column['model'], collision=collision.get('name'),
                      target_x=x, target_y=y, speed=column['speed_mps'],
                      pose_log=directory / 'poses.csv', contact_log=directory / 'contacts.csv',
                      bounds_log=directory / f'bounds-{number}.csv',
                      tracking_log=directory / f'tracking-{number}.csv',
                      event_log=directory / f'events-{number}.csv')
    for tag, value in parameters.items():
        ET.SubElement(item, tag).text = str(value)


def prepare_world(directory, mode):
    root = ET.parse(HERE.parent / 'dynamic_world.sdf')
    world = root.find('world')
    if mode == 'negative':
        obstacle = ET.SubElement(world, 'model', name='test_block')
        ET.SubElement(obstacle, 'static').text = 'true'
        ET.SubElement(obstacle, 'pose').text = '1.0 -1.7 0.25 0 0 0'
        link = ET.SubElement(obstacle, 'link', name='link')
        collision = ET.SubElement(link, 'collision', name='box')
        geometry = ET.SubElement(collision, 'geometry')
        ET.SubElement(ET.SubElement(geometry, 'box'), 'size').text = '0.12 0.12 0.40'
    elif mode != 'safety':
        observer = ET.SubElement(world, 'include')
        ET.SubElement(observer, 'uri').text = str(PACKAGE / 'models/turtlebot3_burger')
        ET.SubElement(observer, 'name').text = 'burger'
        ET.SubElement(observer, 'pose').text = '0.5 0.55 0.01 0 0 0'
    owner = ET.SubElement(world, 'plugin', filename='libcolumn_motion.so',
                          name='dynamic_demo::ColumnCoordinator')
    ET.SubElement(owner, 'request_path').text = str(directory / 'request')
    ET.SubElement(owner, 'reply_log').text = str(directory / 'commands.csv')
    ET.SubElement(owner, 'synthetic_observation').text = str(mode in ('negative','safety')).lower()
    ET.SubElement(owner, 'observation_path').text = str(directory / 'observation')
    ET.SubElement(owner, 'safety_log').text = str(directory / 'safety.csv')
    numbers = (3,4,7) if mode in ('combined','negative') else (4,7) if mode=='safety' else (int(mode),)
    for number in numbers:
        add_column(world, owner, directory, number)
    path = directory / 'test_world.sdf'
    root.write(path, encoding='utf-8', xml_declaration=True)
    return path


def run(directory, mode):
    world = prepare_world(directory, mode)
    os.environ['GZ_PARTITION'] = f'column-phase4d-{uuid4().hex}'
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
            def observe(kind, x=3.0, y=0.0):
                pending=directory/'observation.pending'
                pending.write_text(f'{kind} {x} {y}\n')
                pending.replace(directory/'observation')
            if mode=='negative':
                observe('world', -2, -.5)
            step(1700)
            snapshot('initial')
            with (directory / 'poses.csv').open() as file:
                initial = {}
                for row in csv.DictReader(file):
                    if row['kind'] == 'collision':
                        initial[row['entity'].rsplit('/',1)[-1].removesuffix('_collision')] = (
                            float(row['x']), float(row['y']))
            for number, name in INITIAL_NAMES.items():
                if math.dist(initial[name], CONFIG['columns'][str(number)]['start']) > .0005:
                    raise RuntimeError(f'Unexpected initial position for column {number}')
            request_id = 0

            def command(number, action, count, expected='accepted'):
                nonlocal request_id
                request_id += 1
                pending = directory / 'request.pending'
                pending.write_text(f'{request_id} {number} {action}\n')
                pending.replace(directory / 'request')
                step(count)
                with (directory / 'commands.csv').open() as file:
                    reply = list(csv.DictReader(file))[-1]
                if int(reply['id']) != request_id or reply['result'] != expected:
                    raise RuntimeError(f'Unexpected command reply {reply}')

            if mode=='safety':
                command(4,'outbound',1,'safety_not_clear')
                observe('stale')
                command(4,'outbound',1,'safety_not_clear')
                observe('map')
                command(4,'outbound',1,'safety_not_clear')
                observe('world', -2, -.5)
                step(300)
                command(4,'outbound',2000)
                observe('world', .45,.95)
                step(1000)
                command(4,'rearm',1,'safety_not_clear')
                observe('world', -2, -.5)
                step(300)
                command(4,'rearm',15000)
                command(4,'outbound',1,'invalid_state')
                command(7,'outbound',2000)
                observe('stale')
                step(1000)
                observe('map')
                command(7,'rearm',1,'safety_not_clear')
                observe('world', -2, -.5)
                step(300)
                command(7,'rearm',1500)
                observe('map')
                step(1000)
                observe('world', -2, -.5)
                step(300)
                command(7,'rearm',2000,'rearm_limit')
                snapshot('safety-end')
            for index, (number, action) in enumerate(SEQUENCES[mode]):
                command(number, action, 2200)
                first = snapshot(f'pause-{index}-begin')
                time.sleep(1.0)
                second = snapshot(f'pause-{index}-end')
                if not first.paused or not second.paused or first.sim_time != second.sim_time:
                    raise RuntimeError('Simulation advanced during the pause')
                column = CONFIG['columns'][str(number)]
                remaining = math.ceil((math.dist(column['start'],column['end'])/column['speed_mps'] + 6.2)*1000) - 2200
                step(remaining)
                with (directory / f'events-{number}.csv').open() as file:
                    status = list(csv.DictReader(file))[-1]
                if status['state'] != ('FAILURE' if mode=='negative' else 'SUCCESS'):
                    raise RuntimeError(f'Unexpected movement terminal state: {status}')
                snapshot(f'movement-{index}-end')
            if mode == 'combined':
                command(4,'return',500,'invalid_request')
                command(3,'outbound',500,'invalid_state')
                snapshot('permanent-parking')
            if mode == 'negative':
                command(3, 'outbound', 1000, 'failure_latched')
                command(4, 'outbound', 1000, 'failure_latched')
                snapshot('failure-remained-latched')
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
    parser.add_argument('--mode', required=True, choices=SEQUENCES)
    args = parser.parse_args()
    output = args.directory.resolve()
    output.mkdir(parents=True, exist_ok=False)
    run(output, args.mode)
