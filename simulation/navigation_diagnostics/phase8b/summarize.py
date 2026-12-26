import csv
import math
import os
import re
import statistics
from collections import Counter
from pathlib import Path

mission = Path('mission.log').read_text()
nav = Path('nav.log').read_text()
rows = list(csv.DictReader(Path('trace.csv').open()))
cpu = list(csv.DictReader(Path('cpu.csv').open()))
goal = re.search(r'Goal 1: map \(([^,]+), ([^)]+)\)', mission)
result = re.search(r'Goal 1 result: status (\d+), error (\d+), ([\d.]+) wall s, ([\d.]+) simulation s, pose \(([^,]+), ([^,]+), ([^)]+)\)', mission)
if result:
    status, error, wall, sim, x, y, _ = result.groups()
    print('Action status/error:', status, error, 'XY error (m):',
          math.hypot(float(x)-float(goal[1]), float(y)-float(goal[2])))
    print('Goal RTF:', float(sim)/float(wall))
print('All sample counts:', Counter(r['topic'] for r in rows))
begin = re.search(r'\[(\d+\.\d+)\] \[bt_navigator\]: Begin navigating', nav)
end = re.search(r'\[(\d+\.\d+)\] \[bt_navigator\]: Goal (?:succeeded|failed)', nav)
if begin and end:
    bounds = (int(float(begin[1])*1e9), int(float(end[1])*1e9))
    active = [r for r in rows if bounds[0] <= int(r['wall_ns']) <= bounds[1]]
else:
    active = rows


def values(row):
    return float(row['vx']), float(row['wz'])


def seconds_between(a, b, key='monotonic_ns'):
    return (int(b[key]) - int(a[key]))/1e9


by_topic = {t: [r for r in active if r['topic'] == t] for t in ('/cmd_vel_nav', '/cmd_vel', '/odom', '/clock', '/tf')}
for topic, samples in by_topic.items():
    gaps = [seconds_between(a, b) for a,b in zip(samples, samples[1:])]
    print(topic, 'samples', len(samples), 'median/max wall gap', (statistics.median(gaps), max(gaps)) if gaps else None)
    if topic in ('/cmd_vel_nav', '/cmd_vel', '/odom') and samples:
        v = [values(r) for r in samples]
        for axis in (0,1):
            print(' axis', axis, 'nonzero', sum(abs(p[axis]) > 1e-9 for p in v),
                  'range', min(p[axis] for p in v), max(p[axis] for p in v))
    if topic == '/odom' and samples:
        a,b = samples[0], samples[-1]
        print(' odom xy displacement', math.hypot(float(b['x'])-float(a['x']), float(b['y'])-float(a['y'])))
        print(' odom start/end', [(r['x'],r['y'],r['yaw']) for r in (a,b)])
    if topic == '/clock' and len(samples) > 1:
        a,b = samples[0], samples[-1]
        print(' clock RTF', seconds_between(a,b,'stamp_ns')/seconds_between(a,b))
up, down = by_topic['/cmd_vel_nav'], by_topic['/cmd_vel']
up_counts = Counter((r['stamp_ns'], *values(r)) for r in up)
down_counts = Counter((r['stamp_ns'], *values(r)) for r in down)
print('Exact stamp/value matches in active interval:', sum((up_counts & down_counts).values()))
print('Unmatched input:', list((up_counts-down_counts).items())[:12])
print('Unmatched output:', list((down_counts-up_counts).items())[:12])
if up and down:
    print('First input/output:', up[0], down[0])
    print('Last input/output:', up[-1], down[-1])
    all_up = [r for r in rows if r['topic']=='/cmd_vel_nav']
    all_down = [r for r in rows if r['topic']=='/cmd_vel']
    lookup = {(r['stamp_ns'],*values(r)):r for r in all_up}
    lag = [seconds_between(lookup[key],r) for r in all_down if (key:=(r['stamp_ns'],*values(r))) in lookup]
    if lag:
        print('Typical/max paired recorder receive difference, seconds:', statistics.median(lag), max(lag))
    print('Complete command totals including tail:',len(all_up),len(all_down))
if len(cpu) > 1:
    keys = ['user','nice','system','idle','iowait','irq','softirq','steal']
    def utilization(a,b):
        delta = {k:int(b[k])-int(a[k]) for k in keys}
        busy = sum(delta[k] for k in ('user','nice','system','irq','softirq'))
        return 100 * busy/sum(delta.values())
    a,b = cpu[0],cpu[-1]
    print('CPU guest busy mean and sampled peak percent:', utilization(a,b),
          max(utilization(a,b) for a,b in zip(cpu,cpu[1:])))
    print('Recorder CPU percent of one core:',
          100*(int(b['recorder_ticks'])-int(a['recorder_ticks']))/os.sysconf('SC_CLK_TCK')/seconds_between(a,b))

from bisect import bisect_right

all_up = [r for r in rows if r['topic']=='/cmd_vel_nav']
all_down = [r for r in rows if r['topic']=='/cmd_vel']
in_by_stamp = {r['stamp_ns']: values(r) for r in all_up}
out_by_stamp = {r['stamp_ns']: values(r) for r in all_down}
shared = in_by_stamp.keys() & out_by_stamp.keys()
print('Full trace same-stamp matches/modified:',
      sum(in_by_stamp[s] == out_by_stamp[s] for s in shared),
      sum(in_by_stamp[s] != out_by_stamp[s] for s in shared))
print('Full trace input/output-only stamps:',
      len(in_by_stamp.keys()-out_by_stamp.keys()), len(out_by_stamp.keys()-in_by_stamp.keys()))
if all_down:
    sent = sorted((int(r['stamp_ns']), *values(r)) for r in all_down)
    stamps = [r[0] for r in sent]
    pairs = []
    for row in by_topic['/odom']:
        index = bisect_right(stamps, int(row['stamp_ns'])) - 1
        if index >= 0:
            pairs.append((sent[index][1:], values(row)))
    for axis in (0, 1):
        nonzero = [(c[axis], o[axis]) for c,o in pairs if abs(c[axis]) > 0.001]
        if nonzero:
            print('Odometry samples with preceding nonzero output, axis', axis,
                  'matching direction:', sum(c*o > 0.000001 for c,o in nonzero), '/',
                  len(nonzero))
