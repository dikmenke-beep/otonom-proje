import csv
import json
import math
from pathlib import Path
import re
from statistics import median

def read(path):
    return list(csv.DictReader(Path(path).open()))

trace = read('trace.csv')
scans = [int(row['monotonic_ns']) for row in read('scan.csv')]
stats = [(int(row['monotonic_ns']), int(row['simulation_ns'])) for row in read('gazebo-stats.csv')]
offset = int(median(int(row['wall_ns'])-int(row['monotonic_ns']) for row in trace))
nav = Path('nav.log').read_text()
mission = Path('mission.log').read_text()
starts = list(re.finditer(r'\[(\d+\.\d+)\] \[bt_navigator\]: Begin navigating', nav))
ends = list(re.finditer(r'\[(\d+\.\d+)\] \[bt_navigator\]: Goal (succeeded|failed|canceled)', nav))
targets = list(re.finditer(r'Goal (\d+): map \(([^,]+), ([^)]+)\)', mission))
result = {}
for index, begin in enumerate(starts):
    if index >= len(targets):
        break
    goal = int(targets[index][1])
    a = int(float(begin[1])*1e9) - offset
    b = int(float(ends[index][1])*1e9) - offset if index < len(ends) else None
    if b is None:
        continue
    sample_window = [(t,s) for t,s in stats if a <= t <= b]
    scan_gaps = [(right-left)/1e9 for left,right in zip(scans, scans[1:])
                 if left < b and a < right]
    warnings = []
    for line in nav.splitlines():
        event = re.search(r'\[(?:WARN|ERROR)\] \[(\d+\.\d+)\]', line)
        if event and a <= int(float(event[1])*1e9) - offset <= b:
            warnings.append(line)
    match = re.search(rf'Goal {goal} result: status (\d+), error (\d+), ([\d.]+) wall s, ([\d.]+) simulation s, pose \(([^,]+), ([^,]+), ([^)]+)\)', mission)
    data = dict(navigator_outcome=ends[index][2], max_scan_wall_gap_s=max(scan_gaps, default=None),
                warnings=warnings, navigator_wall_s=(b-a)/1e9)
    if len(sample_window) >= 2:
        (t0,s0),(t1,s1) = sample_window[0],sample_window[-1]
        data['native_rtf'] = (s1-s0)/(t1-t0)
        data['native_sampled_duration_sim_s'] = (s1-s0)/1e9
    if match:
        data.update(status=int(match[1]), error=int(match[2]), wall_s=float(match[3]),
                    sim_s=float(match[4]), xy_error_m=math.hypot(float(match[5])-float(targets[index][2]),
                                                               float(match[6])-float(targets[index][3])))
    result[goal] = data
print(json.dumps(result, indent=2))
