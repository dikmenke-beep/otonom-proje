"""Verify live Phase 4A.1 acceptance criteria without altering the evidence."""
import csv
import json
from collections import defaultdict
from pathlib import Path
from statistics import median
import sys
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from geometry import PACKAGE, intersects, point_segment


def rows(path):
    with path.open() as file:
        yield from csv.DictReader(file)


def load_poses(directory):
    entries = defaultdict(list)
    for row in rows(directory / 'poses.csv'):
        if row['paused'] != '0':
            continue
        name = row['entity'].rsplit('/', 1)[-1].removesuffix('_collision')
        pose = [float(row[key]) for key in ('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw')]
        entries[row['kind'], name].append([int(row['iteration']), *pose])
    return {key: np.array(value) for key, value in entries.items()}


def verify_scene(directory):
    model = next(m for m in json.loads((directory / 'initial.scene.json').read_text())['model']
                 if m['name'] == 'turtlebot3_world')
    xml = ET.parse(PACKAGE / 'model.sdf')
    evidence = {}
    for link in model['link']:
        for vis in link['visual']:
            if vis['geometry']['type'] != 'MESH':
                continue
            name = vis['name']
            collision = xml.find(f'.//collision[@name="{name}"]')
            mesh = vis['geometry']['mesh']
            scale = [mesh['scale'][axis] for axis in 'xyz']
            x, y, z = [vis['pose']['position'].get(axis, 0) for axis in 'xyz']
            orient = [vis['pose']['orientation'].get(axis, 0) for axis in 'xyzw']
            pose = [x, y, z, *Rotation.from_quat(orient).as_euler('xyz')]
            expected = np.fromstring(collision.findtext('pose'), sep=' ')
            expected_scale = np.fromstring(collision.findtext('geometry/mesh/scale'), sep=' ')
            assert Path(mesh['filename']).name == Path(collision.findtext('geometry/mesh/uri')).name
            assert np.allclose(pose, expected, atol=1e-9) and np.allclose(scale, expected_scale)
            evidence[name] = dict(pose=pose, scale=scale, filename=mesh['filename'])
    assert len(evidence) == 6
    return evidence


def verify_lidar(directory, robot, center, success):
    results = {'initial': [], 'hold': []}
    for line in (directory / 'scan.jsonl').read_text().splitlines():
        scan = json.loads(line)
        stamp = scan['header']['stamp']
        tick = int(stamp.get('sec', 0))*1000 + stamp.get('nsec', 0)//1_000_000
        category = 'initial' if 1000 <= tick <= 1700 else 'hold' if success+.5 <= tick/1000 <= success+5.5 else None
        if category is None:
            continue
        robot_pose = robot[tick-1, 1:]
        rotation = Rotation.from_quat(robot_pose[3:])
        sensor = scan['worldPose']['position']
        offset = np.array([sensor.get(axis, 0) for axis in 'xyz'])
        assert np.allclose(offset, [-.032, 0, .171], atol=1e-8)
        origin = robot_pose[:3] + rotation.apply(offset)
        relative = rotation.inv().apply([*(center[:2]-origin[:2]), 0])
        bearing = np.arctan2(relative[1], relative[0]) % (2*np.pi)
        angle_min = scan.get('angleMin', 0)
        index = round((bearing-angle_min)/scan['angleStep'])
        # Compare a group of beams with the actual upright cylinder's front surface.
        for beam in range(index-2, index+3):
            angle = angle_min + beam * scan['angleStep']
            direction = np.array([np.cos(angle), np.sin(angle), 0.])
            direction = rotation.apply(direction)[:2]
            direction /= np.linalg.norm(direction)
            delta = center[:2]-origin[:2]
            projection = np.dot(delta, direction)
            perpendicular = np.linalg.norm(delta - projection*direction)
            if perpendicular < .15:
                expected = projection - np.sqrt(.15**2-perpendicular**2)
                results[category].append((float(scan['ranges'][beam]), expected))
    held = results['hold']
    before = results['initial']
    report = dict(hold_rays=len(held), before_rays=len(before),
                  measured_m=median(a for a, _ in held), expected_m=median(b for _, b in held),
                  before_m=median(a for a, _ in before),
                  median_absolute_error_m=median(abs(a-b) for a, b in held))
    report['pass'] = (len(held) >= 15 and report['median_absolute_error_m'] <= .08 and
                      report['before_m'] - report['measured_m'] >= .08)
    return report


def verify(directory, path, negative):
    entries = load_poses(directory)
    mover = entries['collision', 'three_one']
    visual = entries['visual', 'three_one']
    times = mover[:, 0] / 1000
    xyz = mover[:, 1:4]
    rpy = Rotation.from_quat(mover[:, 4:]).as_euler('xyz', degrees=True)
    tracking = list(rows(directory / 'tracking.csv'))
    events = list(rows(directory / 'events.csv'))
    last = tracking[-1]
    target = np.array([1.395, -2.056] if negative else [.91, -2.22])
    result = dict(run=directory.name, final_xy_m=xyz[-1,:2].tolist(),
                  final_error_m=float(np.linalg.norm(target-xyz[-1,:2])),
                  terminal_state=last['state'], event_log=events,
                  mesh_scene_validation=verify_scene(directory) if (directory / 'initial.scene.json').exists() else None)
    contacts = defaultdict(list)
    robot_ground = 0
    other_unintended = 0
    for row in rows(directory / 'contacts.csv'):
        pair = [row['collision'], row['other']]
        if any('/dynamic_column_3/' in name for name in pair):
            other = next(name for name in pair if '/dynamic_column_3/' not in name)
            contacts[other].append(float(row['sim_s']))
        elif any('/burger/' in name for name in pair) and any('/ground_plane/' in name for name in pair):
            robot_ground += 1
        else:
            other_unintended += 1
    result['column_contacts'] = {name: {'count': len(t), 'first_sim_s': min(t), 'last_sim_s': max(t)}
                                 for name, t in contacts.items()}
    result['burger_floor_contact_records'] = robot_ground
    result['other_unintended_contact_records'] = other_unintended
    result['clean_shutdown'] = json.loads((directory / 'shutdown.json').read_text())['exit_code'] == 0
    if negative:
        failure = next((event for event in events if event['state'] == 'FAILURE'), None)
        if failure:
            failure_time = float(failure['sim_s'])
            after = [row for row in tracking if float(row['sim_s']) > failure_time + 1e-8]
            result['max_post_failure_command_mps'] = max(abs(float(row['command_mps'])) for row in after)
            result['post_failure_drift_m'] = float(np.max(np.linalg.norm(
                xyz[times >= failure_time] - xyz[np.searchsorted(times, failure_time)-1], axis=1)))
            result['max_post_failure_joint_speed_mps'] = max(abs(float(row['joint_mps'])) for row in after)
            first_contact = min((min(t) for t in contacts.values()), default=float('inf'))
            result['contact_to_failure_sim_s'] = failure_time-first_contact if contacts else None
            result['post_failure_contact_records'] = sum(t > failure_time+.002 for ts in contacts.values() for t in ts)
            result['checks'] = {
                'failure_latched_with_recorded_reason': bool(failure['reason']) and all(row['state']=='FAILURE' for row in after),
                'no_success': not any(event['state']=='SUCCESS' for event in events) and result['final_error_m'] > .01,
                'no_robot': ('robot', 'burger') not in entries,
                'no_command_after_detection': result['max_post_failure_command_mps'] == 0,
                'motor_effort_cut_after_detection': all(row['drive_mode']=='ZERO_EFFORT' for row in after),
                'no_sustained_push': result['post_failure_drift_m'] <= .005 and
                    result['max_post_failure_joint_speed_mps'] <= .001 and
                    result['max_post_failure_command_mps'] == 0,
                'contact_detected_on_reporting_tick': failure['reason'].startswith('contact:') and
                    result['contact_to_failure_sim_s'] is not None and abs(result['contact_to_failure_sim_s']) <= .001,
                'obstruction_measured': bool(contacts),
                'clean_shutdown': result['clean_shutdown'],
            }
        else:
            result['checks'] = {'failure_latched_with_recorded_reason': False}
        return result
    success = next((float(event['sim_s']) for event in events if event['state']=='SUCCESS'), None)
    if success is None:
        result['checks'] = {'target_arrival_and_hold': False}
        return result
    durations = np.diff(times)
    displacement = np.linalg.norm(np.diff(xyz, axis=0), axis=1)
    measured = displacement/durations
    cruise = np.asarray([abs(float(row['command_mps'])-.08) < 1e-8 for row in tracking])
    joint = np.asarray([float(row['joint_mps']) for row in tracking])
    crossing = []
    for a, b in zip(path[:-1], path[1:]):
        crossing.extend(np.flatnonzero(intersects(xyz[:-1,:2], xyz[1:,:2], a, b)).tolist())
    held = xyz[times >= success]
    drift = float(np.max(np.linalg.norm(held-held[0], axis=1)))
    pauses = {row['label']: row for row in json.loads((directory / 'steps.json').read_text())}
    p1,p2 = [json.loads((directory / (key+'.dynamic_pose.json')).read_text()) for key in ('pause_start', 'pause_end')]
    same_pause = p1 == p2 and pauses['pause_start']['stats']['sim_time'] == pauses['pause_end']['stats']['sim_time']
    robot = entries['robot','burger']
    robot_drift = np.max(np.linalg.norm(robot[:,1:3]-robot[0,1:3], axis=1))
    separation = np.min(np.linalg.norm(xyz[:,:2]-robot[:,1:3], axis=1))
    lidar = verify_lidar(directory, robot, xyz[-1], success)
    collisions = {name for kind, name in entries if kind=='collision'}
    visuals = {name for kind, name in entries if kind=='visual'}
    physics = np.loadtxt(directory / 'physics_bounds.csv', delimiter=',', skiprows=1)
    box_center = (physics[:, 2:5]+physics[:, 5:8])/2
    bounds_error = np.max(np.linalg.norm(box_center-xyz, axis=1))
    cruise_min = min(np.min(measured[cruise[1:]]), np.min(joint[cruise]))
    cruise_max = max(np.max(measured[cruise[1:]]), np.max(joint[cruise]))
    max_roll,max_pitch = np.max(abs(rpy[:,:2]), axis=0)
    max_height = max(abs(xyz[:,2]-xyz[0,2]))
    endpoint_clearance = float(np.min(point_segment(xyz[-1,:2], path[:-1], path[1:])))
    result.update(duration_to_success_sim_s=success-2, hold_sim_s=float(times[-1]-success), hold_drift_m=drift,
                  moved_distance_m=float(np.sum(displacement)), max_step_m=float(np.max(displacement)),
                  max_roll_deg=float(max_roll), max_pitch_deg=float(max_pitch), max_height_deviation_m=float(max_height),
                  cruise_min_mps=float(cruise_min), cruise_max_mps=float(cruise_max),
                  crossing_sim_s=[float(times[i+1]) for i in crossing], endpoint_path_clearance_m=endpoint_clearance,
                  robot_min_center_separation_m=float(separation), robot_max_drift_m=float(robot_drift),
                  lidar=lidar, collision_cylinders=len(collisions), visual_cylinders=len(visuals),
                  max_physics_bounds_center_error_m=float(bounds_error),
                  pause_wall_s=pauses['pause_end']['monotonic']-pauses['pause_start']['monotonic'])
    result['checks'] = {
        'recorded_path_crossing_and_endpoint_clearance': bool(crossing) and endpoint_clearance >= .40,
        'zero_obstacle_collisions': not contacts and other_unintended == 0 and robot_ground > 0,
        'target_error_at_most_0.01_m': result['final_error_m'] <= .01,
        'roll_pitch_at_most_1_deg': max(max_roll, max_pitch) <= 1,
        'height_deviation_at_most_0.005_m': max_height <= .005,
        'cruise_within_5_percent': cruise_min >= .076 and cruise_max <= .084,
        'continuous_motion_no_position_jumps': np.allclose(durations, .001) and np.max(displacement) <= .000084,
        'collision_visual_synchronized': np.array_equal(mover, visual) and bounds_error <= .000084,
        'stable_hold_at_least_5_sim_s': times[-1]-success >= 5 and last['state']=='SUCCESS',
        'hold_drift_at_most_0.005_m': drift <= .005,
        'pause_and_resume': same_pause and xyz[5999,1] != xyz[6000,1] and success > 6,
        'lidar_at_final_position': lidar['pass'],
        'eight_other_cylinders_stationary': len(collisions)==9 and all(
            np.max(abs(entries['collision',name][:,1:]-entries['collision',name][0,1:])) <= 1e-10 and
            np.array_equal(entries['collision',name], entries['visual',name])
            for name in collisions - {'three_one'}),
        'exactly_nine_collision_and_visual_cylinders': collisions == visuals and len(collisions)==9,
        'robot_safely_separated': separation >= .35 and robot_drift <= .02,
        'clean_shutdown': result['clean_shutdown'],
    }
    result['checks'] = {key: bool(value) for key, value in result['checks'].items()}
    return result


if __name__ == '__main__':
    data = Path(sys.argv[1])
    path_file = next(candidate for parent in data.resolve().parents
                     if (candidate := parent / 'geometry/g2_g3_first_plan_world.csv').is_file())
    path = np.loadtxt(path_file, delimiter=',', skiprows=1)
    report = verify(data, path, '--negative' in sys.argv[2:])
    report['pass'] = all(report['checks'].values())
    text = json.dumps(report, indent=2, allow_nan=False) + '\n'
    (data / 'summary.json').write_text(text)
    print(text, end='')
    raise SystemExit(0 if report['pass'] else 1)
