"""Check a finished column-3 test and write a machine-readable summary."""

import csv
import json
from math import atan2, cos, degrees, dist, hypot, isfinite, pi, sin, sqrt
from pathlib import Path
from statistics import median
import sys
from collections import defaultdict


def read_poses(path):
    series = defaultdict(dict)
    with path.open() as file:
        for row in csv.DictReader(file):
            if '/burger/' in row['entity']:
                continue
            name = row['entity'].rsplit('/', 1)[-1]
            entry = tuple(float(row[key]) for key in ('x', 'y', 'z', 'qw', 'qx', 'qy', 'qz'))
            series[row['kind'], name][int(row['iteration'])] = entry
    return series


def lidar(directory, robot, moving, initial):
    def timestamp_ns(message):
        stamp = message['header']['stamp']
        return 1_000_000_000 * int(stamp.get('sec', 0)) + stamp.get('nsec', 0)

    def observation(message, center):
        tick = round(timestamp_ns(message) / 1_000_000)
        px, py, _, qw, _, _, qz = robot[tick]
        yaw = 2 * atan2(qz, qw)
        sensor = message['worldPose']['position']
        # This Burger stream reports the sensor's model-relative pose.
        assert abs(sensor['x'] + 0.032) < 1e-8 and abs(sensor.get('y', 0)) < 1e-8
        x = center[0] - (px + sensor['x'] * cos(yaw))
        y = center[1] - (py + sensor['x'] * sin(yaw))
        bearing = (atan2(y, x) - yaw) % (2 * pi)
        increment = message['angleStep']
        index = round((bearing - message.get('angleMin', 0)) / increment)
        offset = message.get('angleMin', 0) + index * increment - bearing
        expected = hypot(x, y) * cos(offset) - sqrt(0.15**2 - (hypot(x, y) * sin(offset))**2)
        return float(message['ranges'][index]), expected, index

    with (directory / 'scan.jsonl').open() as file:
        scans = [json.loads(line) for line in file]
    report = {}
    for label, lo, hi in [('before', 1, 1.7), ('after', 15, 17)]:
        frames = [m for m in scans if lo * 1e9 <= timestamp_ns(m) <= hi * 1e9]
        assert len(frames) >= 3
        report[label] = {'scan_count': len(frames)}
        for location in ('initial', 'displaced'):
            # Use the actual center at each late scan's timestamp because the
            # wall contact prevented arrival and the body was still drifting.
            measured, expected, indices = zip(*(
                observation(m, initial if location == 'initial' else (
                    moving[round(timestamp_ns(m) / 1_000_000)][:3] if label == 'after'
                    else moving[max(moving)][:3]))
                for m in frames
            ))
            report[label][location] = dict(measured_m=median(measured), expected_m=median(expected),
                                           beam_indices=sorted(set(indices)))
    assert abs(report['before']['initial']['measured_m'] - report['before']['initial']['expected_m']) < 0.08
    assert abs(report['after']['displaced']['measured_m'] - report['after']['displaced']['expected_m']) < 0.08
    assert report['after']['initial']['measured_m'] > report['before']['initial']['measured_m'] + 0.5
    assert report['before']['displaced']['measured_m'] > report['after']['displaced']['measured_m'] + 0.08
    return report


def check(directory, static_directory):
    stationary = read_poses(static_directory / 'poses.csv')['collision', 'three_one']
    assert len(set(stationary.values())) == 1 and max(stationary) == 3200
    series = read_poses(directory / 'poses.csv')
    collisions = {name for kind, name in series if kind == 'collision'}
    visuals = {name for kind, name in series if kind == 'visual'}
    assert collisions == visuals and len(collisions) == 9
    for name in collisions:
        collision = series['collision', name]
        assert collision == series['visual', name] and set(collision) == set(range(1, 17001))
        if name != 'three_one':
            assert len(set(collision.values())) == 1

    moving = series['collision', 'three_one']
    max_z_drift = max(abs(pose[2] - moving[1][2]) for pose in moving.values())
    orientation_unchanged = len({pose[3:] for pose in moving.values()}) == 1
    first, last = moving[1][:3], moving[17000][:3]
    assert dist(first, (1.1, -1.1, 0.25)) < 1e-10
    target_error = dist(last, (1.395, -2.056, 0.25))
    increments = {i: dist(moving[i-1][:3], moving[i][:3]) for i in range(2, 17001)}
    active = [i for i, delta in increments.items() if delta > 1e-10]
    contiguous_motion = active == list(range(active[0], active[-1] + 1))
    duration = (active[-1] - active[0] + 1) / 1000
    travel = sum(increments.values())
    stationary_hold = active[-1] < 17000 and len(set(moving[i] for i in range(active[-1], 17001))) == 1

    bounds_error = 0.0
    bounds_center_error = 0.0
    count = 0
    with (directory / 'physics_bounds.csv').open() as file:
        for row in csv.DictReader(file):
            x, y, z = moving[int(row['iteration'])][:3]
            expected = (x - .15, y - .15, z - .25, x + .15, y + .15, z + .25)
            actual = tuple(float(row[key]) for key in ('min_x', 'min_y', 'min_z', 'max_x', 'max_y', 'max_z'))
            assert all(isfinite(value) for value in actual)
            bounds_error = max(bounds_error, max(abs(a - b) for a, b in zip(actual, expected)))
            center = tuple((a+b)/2 for a, b in zip(actual[:3], actual[3:]))
            bounds_center_error = max(bounds_center_error, dist(center, (x, y, z)))
            count += 1
    assert count == 17000

    steps = {step['label']: step for step in json.loads((directory / 'steps.json').read_text())}
    pause_start, pause_end = steps['pause_start'], steps['pause_end']
    pause_wall = pause_end['monotonic'] - pause_start['monotonic']
    assert pause_wall >= 3
    assert pause_start['stats']['paused'] and pause_end['stats']['paused']
    assert pause_start['stats']['sim_time'] == pause_end['stats']['sim_time']
    def paused_pose(label):
        snapshot = json.loads((directory / f'{label}.dynamic_pose.json').read_text())
        return next(pose for pose in snapshot['pose'] if pose['name'] == 'dynamic_column_3')
    assert paused_pose('pause_start') == paused_pose('pause_end')

    ground_robot = 0
    column_contacts = defaultdict(list)
    unexpected_robot_contacts = 0
    with (directory / 'contacts.csv').open() as file:
        for row in csv.DictReader(file):
            pair = row['collision'] + '/' + row['other']
            if '/dynamic_column_3/' in pair:
                other = row['other'] if '/dynamic_column_3/' in row['collision'] else row['collision']
                column_contacts[other].append(float(row['sim_s']))
            if '/burger/' in pair:
                if '/ground_plane/' in pair:
                    ground_robot += 1
                else:
                    unexpected_robot_contacts += 1
    assert ground_robot > 0

    robot = series['robot', 'burger']
    robot_drift = max(dist(pose[:2], robot[min(robot)][:2]) for pose in robot.values())
    separation = min(dist(pose[:2], moving[i][:2]) for i, pose in robot.items())
    assert separation > 0.65
    assert json.loads((directory / 'shutdown.json').read_text())['exit_code'] == 0
    assert json.loads((static_directory / 'shutdown.json').read_text())['exit_code'] == 0
    first_contact = min(min(times) for times in column_contacts.values()) if column_contacts else None
    contact_free_end = round(first_contact * 1000) - 1 if first_contact else active[-1]
    before_contact = (contact_free_end - active[0] + 1) / 1000
    tilt = max(degrees(2 * atan2(hypot(*pose[4:]), abs(pose[3]))) for pose in moving.values())
    return dict(ready_for_approval=(target_error < 1e-6 and stationary_hold and not column_contacts),
                initial_xyz_m=first, final_xyz_m=last, travel_m=travel,
                end_to_end_m=dist(first, last), target_error_m=target_error,
                max_z_drift_m=max_z_drift, orientation_unchanged=orientation_unchanged,
                max_orientation_deviation_deg=tilt, contact_free_motion_sim_s=before_contact,
                contact_free_speed_mps=dist(moving[contact_free_end][:3], first)/before_contact,
                speed_at_last_sample_mps=increments[17000]*1000,
                contiguous_motion=contiguous_motion, stationary_hold=stationary_hold,
                duration_sim_s=duration, movement_start_sim_s=(active[0]-1)/1000,
                target_reached=target_error < 1e-6,
                last_moving_sample_sim_s=active[-1]/1000, average_speed_mps=travel/duration,
                max_step_m=max(increments.values()), orientation_wxyz=moving[1][3:],
                stationary_hold_sim_s=(17000-active[-1])/1000, physics_steps=len(moving),
                collision_cylinders=len(collisions), visual_cylinders=len(visuals),
                other_stationary_cylinders=8, max_physics_bounds_error_vs_upright_m=bounds_error,
                max_physics_bounds_center_error_m=bounds_center_error,
                pause_sim_s=6, pause_wall_s=pause_wall,
                robot_max_horizontal_drift_m=robot_drift, robot_min_center_separation_m=separation,
                column_contacts={name: dict(records=len(times), first_sim_s=min(times), last_sim_s=max(times))
                                 for name, times in column_contacts.items()},
                robot_ground_contact_records=ground_robot,
                unexpected_robot_contact_records=unexpected_robot_contacts,
                static_control_collision_samples=len(stationary), lidar=lidar(directory, robot, moving, first))


if __name__ == '__main__':
    evidence, static_evidence = map(Path, sys.argv[1:])
    summary = json.dumps(check(evidence, static_evidence), indent=2, allow_nan=False) + '\n'
    (evidence / 'summary.json').write_text(summary)
    print(summary, end='')
