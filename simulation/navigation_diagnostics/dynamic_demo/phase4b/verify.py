"""Validate one Phase 4B run from its native Gazebo logs."""
import csv
import json
from collections import defaultdict
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'phase4a1'))
from geometry import intersects, point_segment  # noqa: E402

CONFIG = json.loads((HERE.parent/'obstacle_config.json').read_text())['columns']
REGISTER = {3: 'three_one', 4: 'two_three', 7: 'one_three'}
SEQUENCES = {'4': [(4, 'outbound'), (4, 'return')], '7': [(7, 'outbound')],
             'combined': [(3, 'outbound'), (4, 'outbound'), (4, 'return'), (7, 'outbound')]}


def records(path):
    with path.open() as file:
        return list(csv.DictReader(file))


def poses(directory):
    samples = defaultdict(list)
    with (directory/'poses.csv').open() as file:
        for row in csv.DictReader(file):
            if row['paused'] != '0':
                continue
            name = row['entity'].rsplit('/', 1)[-1].removesuffix('_collision')
            values = [float(row[key]) for key in ('x','y','z','qx','qy','qz','qw')]
            samples[row['kind'],name].append(values)
    return {key: np.asarray(values) for key,values in samples.items()}


def laser(scans, robot, point, begin, end):
    observed, expected = [], []
    for scan in scans:
        stamp = scan['header']['stamp']
        tick = int(stamp.get('sec',0))*1000 + stamp.get('nsec',0)//1000000
        if not max(begin,1) <= tick <= end:
            continue
        position = robot[tick-1]
        rotation = Rotation.from_quat(position[3:])
        offset = scan['worldPose']['position']
        assert np.allclose([offset.get(axis,0) for axis in 'xyz'], [-.032,0,.171])
        origin = position[:3] + rotation.apply([-.032,0,.171])
        delta = point[:2]-origin[:2]
        relative = rotation.inv().apply([*delta,0])
        angle = np.arctan2(relative[1],relative[0]) % (2*np.pi)
        step = scan['angleStep']
        center = round(angle/step)
        for index in range(center-2, center+3):
            ray = rotation.apply([np.cos(index*step), np.sin(index*step),0])[:2]
            ray /= np.linalg.norm(ray)
            along = np.dot(delta,ray)
            normal = np.linalg.norm(delta-along*ray)
            if along > 0 and normal < .15:
                expected.append(along-np.sqrt(.15**2-normal**2))
                observed.append(float(scan['ranges'][index % scan['count']]))
    obs, exp = np.asarray(observed), np.asarray(expected)
    if not len(obs):
        return dict(rays=0, pass_lidar=False)
    close = np.mean(np.abs(obs-exp)<.05)
    median = float(np.median(obs))
    return dict(rays=len(obs), observed_m=median if np.isfinite(median) else None,
                expected_m=float(np.median(exp)), matching_fraction=float(close),
                pass_lidar=bool(len(obs)>=15 and close>=.75))


def verify_negative(directory, sample):
    command = records(directory/'commands.csv')
    safety = records(directory/'events-3.csv')
    contact = records(directory/'contacts.csv')
    failure = next(row for row in safety if row['state']=='FAILURE')
    after = [row for row in records(directory/'tracking-3.csv') if float(row['sim_s'])>float(failure['sim_s'])+1e-8]
    track = sample['collision', REGISTER[3]]
    t = round(float(failure['sim_s'])*1000)-1
    drift = float(np.max(np.linalg.norm(track[t:,:3]-track[t,:3],axis=1)))
    post_speed = max(abs(float(row['joint_mps'])) for row in after)
    checks = {
        'physically_stopped': drift <= .005 and post_speed <= .01,
        'column_7_interlock': [r['result'] for r in command]==[
            'column_4_return_required','accepted','failure_latched','failure_latched'],
        'contact_latched_failure': failure['reason'].startswith('contact:') and
            any('test_block' in r['other']+r['collision'] and float(r['sim_s'])==float(failure['sim_s']) for r in contact),
        'no_success_or_restart': bool(after) and all(r['state']=='FAILURE' for r in after) and
            [r['state'] for r in safety]==['MOVING','FAILURE'],
        'zero_post_failure_motor_effort': all(r['drive_mode']=='ZERO_EFFORT' and float(r['command_mps'])==0 for r in after),
        'no_downstream_motion': all(np.array_equal(sample['collision', REGISTER[n]],
            np.repeat(sample['collision',REGISTER[n]][:1],len(track),axis=0)) for n in (4,7)),
        'no_robot': ('robot','burger') not in sample,
    }
    return dict(checks=checks, commands=command, events=safety, drift_m=drift,
                max_post_failure_joint_speed_mps=post_speed)


def verify_positive(directory, mode, sample):
    checks = {}
    commands = records(directory/'commands.csv')
    scan = [json.loads(line) for line in (directory/'scan.jsonl').read_text().splitlines()]
    steps = {item['label']:item for item in json.loads((directory/'steps.json').read_text())}
    path_data = json.loads((directory.parent/'recorded_paths.json').read_text())
    collision = {n for k,n in sample if k=='collision'}
    visual = {n for k,n in sample if k=='visual'}
    checks['nine_collision_and_visual_cylinders'] = collision==visual and len(collision)==9
    checks['collision_visual_synchronization'] = all(np.array_equal(sample['collision',n],sample['visual',n]) for n in collision)
    contacts = [row for row in records(directory/'contacts.csv') if not (
        'ground_plane' in row['collision']+row['other'] and '/burger/' in row['collision']+row['other'])]
    checks['zero_unintended_contacts'] = not contacts
    robot = sample['robot','burger']
    count = len(robot)
    sequence = SEQUENCES[mode]
    active = {n for n,_ in sequence}
    tracking = {n:records(directory/f'tracking-{n}.csv') for n in active}
    transitions = {n:records(directory/f'events-{n}.csv') for n in active}
    live_columns = {n:sample['collision',REGISTER[n]][:,:3] for n in REGISTER}
    checks['all_original_initial_xy'] = all(np.linalg.norm(live_columns[n][0,:2]-CONFIG[str(n)]['start'])<1e-8 for n in REGISTER)
    mins = [float(np.min(np.linalg.norm(live_columns[n][:,:2]-robot[:,:2],axis=1))) for n in active]
    checks['safe_observer'] = min(mins)>.40 and np.max(np.linalg.norm(robot[:,:2]-robot[0,:2],axis=1))<.025
    moving_count = np.sum([[row['state']=='MOVING' for row in tracking[n]] for n in active],axis=0)
    checks['no_simultaneous_or_cross_talk'] = bool(np.max(moving_count)==1) and len(commands)==len(sequence)
    allowed = {n: np.zeros(count-1,dtype=bool) for n in collision}
    movements = []
    for index,(n,action) in enumerate(sequence):
        record = commands[index]
        assert record['result']=='accepted' and int(record['column'])==n and record['action']==action
        start = round(float(record['sim_s'])*1000)
        stop = int(steps[f'movement-{index}-end']['stats']['iterations'])
        successes = [float(r['sim_s']) for r in transitions[n] if r['state']=='SUCCESS' and start/1000 < float(r['sim_s']) <= stop/1000]
        assert len(successes)==1
        success = round(successes[0]*1000)
        name = REGISTER[n]
        allowed[name][start-1:success-1] = True
        positions = live_columns[n]
        target = CONFIG[str(n)]['end' if action=='outbound' else 'start']
        segment = positions[start-1:stop]
        differences = np.linalg.norm(np.diff(segment,axis=0),axis=1)
        held = positions[success-1:stop]
        cruise = [abs(float(r['joint_mps'])) for r in tracking[n][start:success]
                  if abs(abs(float(r['command_mps']))-.08)<1e-8]
        assert cruise
        rpy = np.max(np.abs(Rotation.from_quat(sample['collision',name][start-1:stop,3:]).as_euler('xyz',degrees=True)),axis=0)
        error = float(np.linalg.norm(held[-1,:2]-target))
        drift = float(np.max(np.linalg.norm(held-held[0],axis=1)))
        height = float(np.max(np.abs(segment[:,2]-segment[0,2])))
        bounds = np.loadtxt(directory/f'bounds-{n}.csv',delimiter=',',skiprows=1)[start-1:stop]
        bound_error = float(np.max(np.linalg.norm((bounds[:,2:5]+bounds[:,5:8])/2-segment,axis=1)))
        first, second = [json.loads((directory/f'pause-{index}-{suffix}.dynamic_pose.json').read_text()) for suffix in ('begin','end')]
        pause = int(steps[f'pause-{index}-end']['stats']['iterations'])
        lidar = laser(scan,robot,held[-1],success+300,stop)
        before = laser(scan,robot,held[-1],max(500,start-1000),start)
        point_path = np.asarray(path_data[str(n)][0]['xy'])
        crosses = any(np.any(intersects(segment[:-1,:2],segment[1:,:2],a,b))
                      for a,b in zip(point_path[:-1],point_path[1:]))
        path_gap = float(np.min(point_segment(held[-1,:2],point_path[:-1],point_path[1:])))
        motion_checks = dict(
            path_intersection=bool(crosses),
            arrival_error=error<=.01,
            roll_and_pitch=bool(max(rpy[:2])<=1),
            height=height<=.005,
            cruise=.076<=min(cruise)<=max(cruise)<=.084,
            continuous=bool(max(differences)<=.000084),
            physics_bounds_synchronization=bound_error<=.000084,
            hold=(stop-success)>=5000 and tracking[n][stop-1]['state']=='SUCCESS',
            hold_drift=drift<=.005,
            pause_resume=first==second and pause<success and bool(np.linalg.norm(positions[pause]-positions[pause-1])>1e-8),
            lidar_actual_target=lidar['pass_lidar'] and not before['pass_lidar'],
        )
        if n==3:
            motion_checks['column_3_beyond_path'] = path_gap>=.40
        movements.append(dict(column=n, action=action, start_tick=start, success_tick=success,
            duration_sim_s=(success-start)/1000, hold_sim_s=(stop-success)/1000,
            final_xyz=held[-1].tolist(), target_error_m=error, hold_drift_m=drift,
            roll_deg=float(rpy[0]), pitch_deg=float(rpy[1]), height_deviation_m=height,
            cruise_min_mps=min(cruise), cruise_max_mps=max(cruise), max_step_m=float(max(differences)),
            physics_bounds_error_m=bound_error, lidar=lidar, lidar_before_at_target=before, path_gap_m=path_gap,
            checks=motion_checks))
    inactive_drift = {}
    for n in collision:
        coordinates = sample['collision',n][:,:3]
        ticks = np.flatnonzero(~allowed[n])
        intervals = np.split(ticks, np.flatnonzero(np.diff(ticks)>1)+1)
        inactive_drift[n] = max((
            float(np.max(np.linalg.norm(coordinates[part[0]:part[-1]+2]-coordinates[part[0]],axis=1)))
            for part in intervals if len(part)), default=0.)
    checks['inactive_columns_fixed'] = max(inactive_drift.values()) < 1e-8
    checks['final_poses_and_controller_states'] = all(tracking[n][-1]['state']=='SUCCESS' and
        np.linalg.norm(live_columns[n][-1,:2]-np.asarray(CONFIG[str(n)]['start' if n==4 else 'end']))<=.01
        for n in active)
    gap = float(np.linalg.norm(live_columns[4][-1,:2]-live_columns[7][-1,:2])-.30)
    if 7 in active:
        checks['physical_passage_closed'] = 0<gap<.30
        checks['column_4_home_before_column_7'] = bool(np.linalg.norm(live_columns[4][movements[-1]['start_tick']-1,:2]-
            CONFIG['4']['start'])<=.01) and (mode!='combined' or movements[-2]['success_tick']<movements[-1]['start_tick'])
    return dict(checks=checks, movements=movements, final_passage_m=gap, contacts=contacts, inactive_drift_m=inactive_drift,
                final_xyz={str(n):live_columns[n][-1].tolist() for n in REGISTER},
                robot_min_center_separation_m=min(mins))


if __name__ == '__main__':
    source = Path(sys.argv[1])
    mode = sys.argv[2]
    sample = poses(source)
    report = verify_negative(source,sample) if mode=='negative' else verify_positive(source,mode,sample)
    report['checks']['clean_shutdown'] = json.loads((source/'shutdown.json').read_text())['exit_code']==0
    report['pass'] = all(report['checks'].values()) and all(all(m['checks'].values()) for m in report.get('movements',[]))
    (source/'summary.json').write_text(json.dumps(report,indent=2,allow_nan=False,default=lambda value: value.item())+'\n')
    print(source.name, report['pass'], report['checks'])
    for move in report.get('movements',[]):
        print(move['column'],move['action'],move['checks'],move['lidar'],move['lidar_before_at_target'])
    raise SystemExit(not report['pass'])
