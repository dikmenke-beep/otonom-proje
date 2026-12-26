"""Read-only Phase 15J / Phase 4B timing and swept-volume feasibility."""
import csv
import json
import math
import re
import sys
from pathlib import Path

import numpy as np
from tf2_msgs.msg import TFMessage
from rclpy.serialization import deserialize_message

HERE = Path(__file__).resolve().parent
BASE = HERE.parents[1] / 'phase15j'
DEMO = HERE.parent
sys.path.insert(0, str(DEMO / 'phase4a1'))
from geometry import cross, intersects, point_segment

CENTER_MARGIN = .50
VARIATIONS = (.8, 1., 1.2)


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.z*q.z+q.y*q.y))


def transform_paths(plans):
    wanted = sorted((p['record']['monotonic_ns'], n, p) for n, rows in plans.items() for p in rows)
    last_tf = None
    result = {n: [] for n in plans}
    i = 0
    with (BASE/'evidence/index.jsonl').open() as index, (BASE/'evidence/messages.cdr').open('rb') as binary:
        for line in index:
            row = json.loads(line)
            if row['topic'] == '/tf':
                binary.seek(row['offset'])
                msg = deserialize_message(binary.read(row['length']), TFMessage)
                for tf in msg.transforms:
                    if tf.header.frame_id == 'map' and tf.child_frame_id == 'odom':
                        last_tf = tf
            while i < len(wanted) and wanted[i][0] <= row['monotonic_ns']:
                _, n, p = wanted[i]
                assert last_tf is not None
                transform = last_tf.transform
                theta = yaw(transform.rotation)
                rotation = np.array([[math.cos(theta), -math.sin(theta)],[math.sin(theta), math.cos(theta)]])
                shift = np.array([transform.translation.x, transform.translation.y])
                raw_map = np.array(p['xy']) - (-2., -.5)
                world_estimate = (raw_map - shift) @ rotation + (-2., -.5)
                result[n].append(dict(sim_s=p['record']['stamp_ns']/1e9, path=world_estimate,
                                      map_odom=[*shift, theta], recording_offset=p['record']['offset']))
                i += 1
            if i == len(wanted):
                break
    assert i == len(wanted)
    return result


def baseline():
    windows = [json.loads(line) for line in (BASE/'goal-windows.jsonl').read_text().splitlines()]
    outcomes = {goal: (int(status), int(error)) for goal,status,error in re.findall(
        r'^Goal (\w+) result: status (\d+), error (\d+)', (BASE/'mission.log').read_text(), re.M)}
    with (BASE/'gazebo-stats.csv').open() as file:
        stats = list(csv.DictReader(file))
    clocks = np.array([(int(r['monotonic_ns']), int(r['simulation_ns'])) for r in stats])
    with (BASE/'commands-odom.csv').open() as file:
        odom = sorted({int(r['stamp_ns']): (float(r['x'])-2,float(r['y'])-.5,float(r['linear_x']))
                       for r in csv.DictReader(file) if r['topic']=='/odom'}.items())
    stamp = np.array([key for key,_ in odom])/1e9
    values = np.array([r for _,r in odom])
    stage = {(r['goal'],r['phase']): float(np.interp(r['monotonic_ns'],clocks[:,0],clocks[:,1])/1e9)
             for r in windows}
    return stamp, values, stage, outcomes


def profiles():
    folder = DEMO/'phase4b_evidence/combined-final-1'
    moves = json.loads((folder/'summary.json').read_text())['movements']
    by_column = {}
    for row in moves:
        n = str(row['column'])
        bounds = by_column.setdefault(n, {})
        numeric = np.loadtxt(folder/f'bounds-{n}.csv',delimiter=',',skiprows=1)
        start, stop = row['start_tick'], row['success_tick']
        data = numeric[start-1:stop]
        bounds[row['action']] = (data[:,1]-start/1000, (data[:,2:4]+data[:,5:7])/2)
    return by_column


def first_intersection(path, profile):
    times, positions = profile
    a,b = positions[0],positions[-1]
    c,d = path[:-1],path[1:]
    hit = intersects(a,b,c,d)
    if not np.any(hit):
        return None
    segment = int(np.flatnonzero(hit)[0])
    axis = b-a
    vector = d[segment]-c[segment]
    u = cross(c[segment]-a,vector)/cross(axis,vector)
    distance = (positions-a) @ axis / np.dot(axis,axis)
    on_path = a + u*axis
    return float(np.interp(u,distance,times)),on_path,segment


def interpolate(t, samples, values):
    return np.stack([np.interp(t,samples,values[:,i]) for i in range(2)],axis=-1)


def warp(t, samples, values, speed_factor, begin):
    # Preserve the recorded polyline and enforce the configured 0.10 m/s
    # cap even when accelerating the replay clock.
    local = (samples>=begin) & (samples<=t)
    s, p = samples[local],values[local,:2]
    if speed_factor == 1:
        return s,p
    dt = np.maximum(np.diff(s)/speed_factor,np.linalg.norm(np.diff(p,axis=0),axis=1)/.10)
    return np.r_[s[0],s[0]+np.cumsum(dt)], p


def window_rows(candidates, eligible):
    ticks = candidates[eligible]
    if not len(ticks):
        return []
    return [[round(float(part[0]),3),round(float(part[-1]),3)]
            for part in np.split(ticks,np.flatnonzero(np.diff(ticks)>.051)+1)]


def analyze():
    refs = json.loads((DEMO/'phase4b_evidence/recorded_paths.json').read_text())
    plans = transform_paths(refs)
    source_t, robot, stages, outcomes = baseline()
    measured = profiles()
    results = {}
    for n, goal in [('3','3'),('4','5'),('7','7')]:
        plan = plans[n][0]
        ref = plan['path']
        time_grid, positions = measured[n]['outbound']
        crossing = first_intersection(ref, (time_grid,positions))
        # Path interaction is defined by the full cylinder disk, including
        # an endpoint that reaches the path without a centerline crossing.
        gaps = np.full(len(positions), np.inf)
        for a,b in zip(ref[:-1],ref[1:]):
            gaps = np.minimum(gaps,point_segment(positions,a,b))
        on_route = np.flatnonzero(gaps <= .15)
        if not len(on_route):
            results[n] = {'passes':False,'reason':'measured sweep misses transformed reference path',
                          'minimum_plan_gap':float(gaps.min()), 'map_odom':plan['map_odom']}
            continue
        touch = int(on_route[0])
        point = crossing[1] if crossing else positions[touch]
        phase_start, phase_end = stages[goal,'begin'],stages[goal,'end']
        shifts = np.arange(max(phase_start,plan['sim_s']),phase_end,.05)
        elapsed = time_grid[::20]
        cylinder = positions[::20]
        delay = crossing[0] if crossing else float(time_grid[touch])
        profiles_by_speed = {}
        shared = np.ones(len(shifts),dtype=bool)
        for speed in VARIATIONS:
            sim, route = warp(phase_end+.5,source_t,robot,speed,phase_start)
            point_dist = np.linalg.norm(route-point,axis=1)
            nearest = int(np.argmin(point_dist))
            passed = sim[nearest]
            # Record first physical footprint/monitor approach separately.
            entry = np.flatnonzero(point_dist <= CENTER_MARGIN)
            first_entry = sim[entry[0]] if len(entry) else None
            coords = interpolate(shifts[:,None]+elapsed,sim,route)
            distance = np.linalg.norm(coords-cylinder,axis=2).min(axis=1)
            start_sweep = point_segment(interpolate(shifts,sim,route),positions[0],positions[-1])
            relevant_time = delay if n=='3' else time_grid[-1]
            orig = source_t[(source_t>=phase_start)&(source_t<=phase_end+.5)]
            effective_end = np.interp(phase_end,orig,sim)
            timely = (shifts+relevant_time <= passed) & (shifts+time_grid[-1]<=effective_end)
            valid = timely & (distance>=CENTER_MARGIN) & (start_sweep>=CENTER_MARGIN)
            profiles_by_speed[str(speed)] = dict(window_abs_sim_s=window_rows(shifts,valid),
                best_timely_min_center_clearance_m=float(np.max(distance[timely])) if np.any(timely) else None,
                earliest_trigger_sim_s=float(shifts[0]), latest_timely_trigger_sim_s=float(shifts[timely][-1]) if np.any(timely) else None,
                nearest_pass_sim_s=float(passed), nearest_pass_distance_m=float(point_dist[nearest]),
                approach_enters_margin_sim_s=float(first_entry) if first_entry is not None else None,
                geometric_latest_before_pass_sim_s=float(passed-relevant_time),
                first_plan_trigger_min_center_clearance_m=float(distance[0]),
                robot_at_first_plan_crossing_xy=interpolate(shifts[0]+delay,sim,route).tolist())
            shared &= valid
        results[n] = dict(passes=bool(np.any(shared)),robust_window_abs_sim_s=window_rows(shifts,shared),
            stage_begin_sim_s=phase_start,stage_end_sim_s=phase_end,first_plan_sim_s=plan['sim_s'],
            map_odom=plan['map_odom'], first_plan_offset=plan['recording_offset'],
            cylinder_first_disk_contact_delay_s=float(time_grid[touch]),center_crossing_delay_s=crossing[0] if crossing else None,
            intersection_xy=point.tolist(), duration_s=float(time_grid[-1]),
            per_speed=profiles_by_speed)
    t5,t7 = stages['5','end'],stages['7','begin']
    times, positions = measured['4']['return']
    elapsed,cylinder=times[::20],positions[::20]
    for speed in VARIATIONS:
        sim, route = warp(stages['7','end'],source_t,robot,speed,t5)
        # The G6 segment is the time available for the return before G7.
        deadline = float(stages['7','begin'] if speed==1 else np.interp(t7,source_t[(source_t>=t5)&(source_t<=stages['7','end'])],sim))
        starts=np.arange(t5,max(t5,deadline-times[-1]+.001),.05)
        dist=np.linalg.norm(interpolate(starts[:,None]+elapsed,sim,route)-cylinder,axis=2).min(axis=1)
        swept=point_segment(interpolate(starts,sim,route),positions[0],positions[-1])
        safe=(dist>=CENTER_MARGIN)&(swept>=CENTER_MARGIN)
        draft = np.arange(t5, max(t5, sim[-1]-times[-1]), .05)
        safe_late=(point_segment(interpolate(draft,sim,route),positions[0],positions[-1])>=CENTER_MARGIN) & (
            np.linalg.norm(interpolate(draft[:,None]+elapsed,sim,route)-cylinder,axis=2).min(axis=1)>=CENTER_MARGIN)
        results.setdefault('4_return',{})[str(speed)]=dict(g5_success_proxy_sim_s=t5,g7_begin_sim_s=deadline,
            duration_s=float(times[-1]),window_abs_sim_s=window_rows(starts,safe),
            latest_start_if_ignoring_clearance_sim_s=deadline-float(times[-1]),
            first_safe_start_through_g7_sim_s=float(draft[safe_late][0]) if np.any(safe_late) else None,
            first_safe_settled_through_g7_sim_s=float(draft[safe_late][0]+times[-1]) if np.any(safe_late) else None,
            best_before_g7_min_center_clearance_m=float(np.max(dist)) if len(dist) else None,
            min_clearance_if_immediate_m=float(dist[0]) if len(dist) else None,
            initial_distance_to_sweep_m=float(swept[0]) if len(swept) else None)
    return dict(center_safety_margin_m=CENTER_MARGIN, results=results, baseline_outcomes=outcomes,
                note='Offline forecast. The baseline world pose is odometry anchored at spawn, not Gazebo ground truth.')


if __name__=='__main__':
    output = analyze()
    Path(sys.argv[1]).write_text(json.dumps(output,indent=2)+'\n')
