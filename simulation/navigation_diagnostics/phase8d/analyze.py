import csv
import json
import math
import os
import re
from bisect import bisect_left, bisect_right
from collections import Counter
from pathlib import Path
from statistics import median

root = Path.cwd()
mission = (root / 'mission.log').read_text()
nav = (root / 'nav.log').read_text()
with (root / 'trace.csv').open() as trace:
    rows = list(csv.DictReader(trace))
with (root / 'cpu.csv').open() as cpu_file:
    cpu = list(csv.DictReader(cpu_file))

targets = dict((int(goal), (float(x), float(y), int(cost)))
               for goal, x, y, cost in re.findall(r'Goal (\d+): map \(([^,]+), ([^)]+)\), cost (\d+)', mission))
results = {}
for goal, status, code, wall, sim, x, y, yaw in re.findall(
    r'Goal (\d+) result: status (\d+), error (\d+), ([\d.]+) wall s, ([\d.]+) simulation s, pose \(([^,]+), ([^,]+), ([^)]+)\)',
    mission
):
    target = targets[int(goal)]
    xy_error = math.hypot(float(x) - target[0], float(y) - target[1])
    results[int(goal)] = dict(status=int(status), error_code=int(code), xy_error_m=xy_error,
                              pose=[float(x), float(y), float(yaw)], wall_s=float(wall),
                              sim_s=float(sim), target=target)

starts = list(re.finditer(r'\[(\d+\.\d+)\] \[bt_navigator\]: Begin navigating from current location \(([^,]+), ([^)]+)\) to', nav))
ends = list(re.finditer(r'\[(\d+\.\d+)\] \[bt_navigator\]: Goal (succeeded|failed)', nav))
for i, begin in enumerate(starts, 1):
    if i in results:
        results[i]['nav_start_map_xy'] = [float(begin[2]), float(begin[3])]
        results[i]['nav_start_wall_s'] = float(begin[1])
        if len(ends) >= i:
            results[i]['nav_end_wall_s'] = float(ends[i - 1][1])


def report_clock(samples):
    a, b = samples[0], samples[-1]
    return (int(b['stamp_ns']) - int(a['stamp_ns'])) / (int(b['monotonic_ns']) - int(a['monotonic_ns']))


def bounds(samples):
    return [min(samples), max(samples)]


def gap(samples):
    return max((int(b['monotonic_ns']) - int(a['monotonic_ns'])) / 1e9
               for a, b in zip(samples, samples[1:])) if len(samples) > 1 else None


def command_samples(samples):
    return Counter((int(r['stamp_ns']), float(r['vx']), float(r['wz'])) for r in samples)


def command_summary(samples):
    return dict(count=len(samples), vx_range=bounds([float(r['vx']) for r in samples]) if samples else None,
                wz_range=bounds([float(r['wz']) for r in samples]) if samples else None,
                forward=sum(float(r['vx']) > 0.001 for r in samples),
                turning=sum(abs(float(r['wz'])) > 0.001 for r in samples),
                gap_s=gap(samples))


def odom_summary(samples):
    if not samples:
        return {}
    x, y, yaw = ([float(r[k]) for r in samples] for k in ('x', 'y', 'yaw'))
    angle = [0.0]
    for a,b in zip(yaw, yaw[1:]):
        angle.append(angle[-1] + math.remainder(b-a, 2*math.pi))
    progress = [math.hypot(a-x[0], b-y[0]) for a,b in zip(x,y)]
    start = int(samples[0]['stamp_ns'])
    threshold = next((int(r['stamp_ns']) for r, d in zip(samples, progress) if d >= 0.08), None)
    output = dict(samples=len(samples), start=[x[0], y[0], yaw[0]], end=[x[-1], y[-1], yaw[-1]],
                  net_displacement_m=progress[-1], max_displacement_m=max(progress),
                  yaw_change_rad=angle[-1], max_abs_yaw_change_rad=max(map(abs,angle)), gap_s=gap(samples),
                  first_0p08_m_sim_s=(threshold-start)/1e9 if threshold is not None else None)
    if samples[0]['vx']:
        output.update(vx_range=bounds([float(r['vx']) for r in samples]),
                      wz_range=bounds([float(r['wz']) for r in samples]))
    return output


report = {'goals': results, 'sample_counts': Counter(r['topic'] for r in rows)}
if cpu:
    a, b = cpu[0], cpu[-1]
    elapsed = (int(b['monotonic_ns']) - int(a['monotonic_ns'])) / 1e9
    report['recorder_cpu_pct_one_cpu'] = 100 * (int(b['recorder_ticks']) - int(a['recorder_ticks'])) / (os.sysconf('SC_CLK_TCK') * elapsed)
    keys = ('user', 'nice', 'system', 'idle', 'iowait', 'irq', 'softirq', 'steal')
    delta = {k: int(b[k]) - int(a[k]) for k in keys}
    report['guest_cpu_busy_pct'] = 100 * sum(delta[k] for k in ('user', 'nice', 'system', 'irq', 'softirq')) / sum(delta.values())
clock = [r for r in rows if r['topic'] == '/clock']
if len(clock) > 1:
    report['rtf_full_trace'] = report_clock(clock)
if starts and ends:
    in_mission = [r for r in clock if float(starts[0][1]) <= int(r['wall_ns'])/1e9 <= float(ends[-1][1])]
    if len(in_mission) > 1:
        report['rtf_navigation'] = report_clock(in_mission)
if len(starts) >= 4:
    begin = float(starts[3][1])
    end = float(ends[3][1]) if len(ends) >= 4 else float('inf')
    window = [r for r in rows if begin <= int(r['wall_ns'])/1e9 <= end]
    streams = {t: [r for r in window if r['topic'] == t]
               for t in ('/cmd_vel_nav','/cmd_vel','/odom','/tf','/clock')}
    up, down = streams['/cmd_vel_nav'], streams['/cmd_vel']
    inputs, outputs = command_samples(up), command_samples(down)
    up_stamps, down_stamps = (Counter({}) for _ in range(2))
    for r in up:
        up_stamps[int(r['stamp_ns'])] += 1
    for r in down:
        down_stamps[int(r['stamp_ns'])] += 1
    full_odom = [r for r in rows if r['topic'] == '/odom']
    wall = [int(r['wall_ns']) / 1e9 for r in full_odom]
    transition = full_odom[max(0,bisect_left(wall, float(ends[2][1]))-2):bisect_right(wall, begin)+2]
    report['goal4'] = {
        'commands_in': command_summary(up),
        'commands_out': command_summary(down),
        'exact_match_count': sum((inputs & outputs).values()),
        'same_stamp_count': sum((up_stamps & down_stamps).values()),
        'unmatched_input': sum((inputs-outputs).values()),
        'unmatched_output': sum((outputs-inputs).values()),
        'odom': odom_summary(streams['/odom']),
        'map_to_odom': odom_summary(streams['/tf']),
        'transition_odom': [{k: r[k] for k in ('wall_ns','stamp_ns','x','y','yaw')} for r in transition],
    }
    if up:
        early_end = int(up[0]['stamp_ns'])+15_000_000_000
        report['goal4']['first_15_sim_s'] = {
            'commands_in': command_summary([r for r in up if int(r['stamp_ns']) <= early_end]),
            'commands_out': command_summary([r for r in down if int(r['stamp_ns']) <= early_end]),
            'odom': odom_summary([r for r in streams['/odom'] if int(r['stamp_ns']) <= early_end]),
        }
print(json.dumps(report, indent=2))
