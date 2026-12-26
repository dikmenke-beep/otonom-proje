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

CONFIG = json.loads((HERE/'experiment.json').read_text())['columns']
REGISTER = {3: 'three_one', 4: 'two_three', 7: 'one_three'}
SEQUENCES = {'4': [(4, 'outbound')], '7': [(7, 'outbound')],
             'combined': [(3, 'outbound'), (4, 'outbound'), (7, 'outbound')]}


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
        'failed_commands_rejected': [r['result'] for r in command]==[
            'accepted','failure_latched','failure_latched'],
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


def verify_safety(directory, sample):
    replies=records(directory/'commands.csv')
    safety=records(directory/'safety.csv')
    expected=['safety_not_clear','safety_not_clear','safety_not_clear','accepted',
              'safety_not_clear','accepted','invalid_state','accepted',
              'safety_not_clear','accepted','rearm_limit']
    subjects=[(4,'robot_proximity',3,2.0),(7,'stale_pose',7,2.0),(7,'invalid_transform',9,1.5)]
    measured=[]
    for n,reason,command,delay in subjects:
        events=records(directory/f'events-{n}.csv')
        stop=next(row for row in events if row['state']=='BRAKING' and row['reason']==reason)
        detect=float(stop['sim_s'])
        cause=next(row for row in safety if int(row['column'])==n and row['reason']==reason
                   and abs(float(row['sim_s'])-detect)<1e-8)
        hold=next(row for row in events if row['state']=='HELD' and float(row['sim_s'])>detect)
        hold_t=float(hold['sim_s'])
        trace=records(directory/f'tracking-{n}.csv')
        tick=round(detect*1000)
        h=round(hold_t*1000)
        command_time=float(replies[command]['sim_s'])
        injected=command_time+delay
        start_speed=float(trace[tick-1]['joint_mps'])
        assert start_speed>0.075
        onset=next(row for row in trace[tick:h] if float(row['command_mps'])<start_speed-0.00005)
        sample_latency=float(onset['sim_s'])-injected
        center=sample['collision',REGISTER[n]][:,:3]
        distance=float(np.linalg.norm(center[h-1]-center[tick-1]))
        motion=trace[tick-1:h]
        brake=max(1000*(float(a['joint_mps'])-float(b['joint_mps'])) for a,b in zip(motion,motion[1:]))
        expected_distance=start_speed**2/.4
        after=next((float(r['sim_s']) for r in events if r['state']=='MOVING' and float(r['sim_s'])>hold_t),
                   len(center)/1000)
        hold_cap=min(round(after*1000),len(center))
        drift=float(np.max(np.linalg.norm(center[h-1:hold_cap]-center[h-1],axis=1)))
        measured.append(dict(column=n,reason=reason,injection_sim_s=injected,diagnostic= cause,
                             first_brake_sample_sim_s=float(onset['sim_s']),
                             latency_sim_s=sample_latency,brake_to_hold_sim_s=hold_t-detect,
                             distance_m=distance,peak_brake_mps2=brake,initial_speed_mps=start_speed,
                             held_drift_m=drift,hold_s=after-hold_t,
                             pass_stop=bool(-1e-8<=sample_latency<=.10 and hold_t-detect<=start_speed/.2+.003 and
                                distance<=expected_distance+.0002 and abs(brake-.20)<=.005 and drift<=.005)))
    last4=records(directory/'events-4.csv')
    last7=records(directory/'events-7.csv')
    checks=dict(command_gates=[r['result'] for r in replies]==expected,
                stable_temporary_holds=all(x['held_drift_m']<=.005 and x['hold_s']>=.25 for x in measured),
                braking_fits_budget=all(x['pass_stop'] for x in measured),
                safe_rearm_settles_at_target=last4[-1]['state']=='SUCCESS',
                repeated_rearm_prevented=last7[-1]['state']=='HELD',
                complete_fault_coverage={x['reason'] for x in measured}=={'robot_proximity','stale_pose','invalid_transform'},
                no_contacts=not records(directory/'contacts.csv'),
                no_robot=('robot','burger') not in sample)
    return dict(checks=checks,stops=measured,commands=replies)



def verify_positive(directory, mode, sample):
    checks = {}
    commands = records(directory/'commands.csv')
    scan = [json.loads(line) for line in (directory/'scan.jsonl').read_text().splitlines()]
    steps = {item['label']:item for item in json.loads((directory/'steps.json').read_text())}
    path_data = json.loads((HERE.parent/'phase4b_evidence/recorded_paths.json').read_text())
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
    checks['no_simultaneous_or_cross_talk'] = bool(np.max(moving_count)==1) and len(commands)==len(sequence)+(2 if mode=='combined' else 0)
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
        configured = CONFIG[str(n)]['speed_mps']
        cruise = [abs(float(r['joint_mps'])) for r in tracking[n][start:success]
                  if abs(abs(float(r['command_mps']))-configured)<1e-8]
        velocity = np.asarray([float(r['joint_mps']) for r in tracking[n][start-1:success]])
        rates = np.diff(velocity)*1000
        accel = float(max(rates))
        brake = float(max(-rates))
        # Near zero remaining distance the last sub-millimeter endpoint
        # clamp can exceed the cruise deceleration for one physics tick.
        ramp = rates[abs(velocity[:-1])>configured*.2]
        end_brake = float(max(-ramp))
        limit = configured*.001 + .000004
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
            path_intersection=bool(crosses) if n!=7 else path_gap<=.15,
            arrival_error=error<=.01,
            roll_and_pitch=bool(max(rpy[:2])<=1),
            height=height<=.005,
            cruise=.95*configured<=min(cruise)<=max(cruise)<=1.05*configured,
            acceleration_and_braking=.195<=accel<=.205 and .19<=end_brake<=.22,
            continuous=bool(max(differences)<=limit),
            physics_bounds_synchronization=bound_error<=limit,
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
            peak_accel_mps2=accel, peak_brake_mps2=brake, peak_brake_above_20pct_cruise_mps2=end_brake,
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
        np.linalg.norm(live_columns[n][-1,:2]-np.asarray(CONFIG[str(n)]['end']))<=.01
        for n in active)
    gap = float(np.linalg.norm(sample['collision','one_two'][-1,:2]-live_columns[7][-1,:2])-.30)
    if 7 in active:
        checks['physical_passage_closed'] = abs(gap-.25)<=.005
    if mode=='combined':
        checks['column_7_moves_with_column_4_parked'] = bool(np.linalg.norm(
            live_columns[4][movements[-1]['start_tick']-1,:2]-CONFIG['4']['end'])<=.01)
        checks['return_and_restart_rejected'] = [c['result'] for c in commands[-2:]]==['invalid_request','invalid_state']
    return dict(checks=checks, movements=movements, final_passage_m=gap, contacts=contacts, inactive_drift_m=inactive_drift,
                final_xyz={str(n):live_columns[n][-1].tolist() for n in REGISTER},
                robot_min_center_separation_m=min(mins))


if __name__ == '__main__':
    source = Path(sys.argv[1])
    mode = sys.argv[2]
    sample = poses(source)
    report = verify_negative(source,sample) if mode=='negative' else verify_safety(source,sample) if mode=='safety' else verify_positive(source,mode,sample)
    report['checks']['clean_shutdown'] = json.loads((source/'shutdown.json').read_text())['exit_code']==0
    report['pass'] = all(report['checks'].values()) and all(all(m['checks'].values()) for m in report.get('movements',[]))
    (source/'summary.json').write_text(json.dumps(report,indent=2,allow_nan=False,default=lambda value: value.item())+'\n')
    print(source.name, report['pass'], report['checks'])
    for move in report.get('movements',[]):
        print(move['column'],move['action'],move['checks'],move['lidar'],move['lidar_before_at_target'])
    raise SystemExit(not report['pass'])
