import csv
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import re

def rows(path):
    with open(path) as source:
        return list(csv.DictReader(source))

def utc(timestamp):
    return datetime.fromtimestamp(timestamp,timezone.utc).isoformat()

nav = Path('nav.log').read_text()
mission = Path('mission.log').read_text()
offset = json.loads(Path('startup.ready').read_text())['wall_minus_monotonic_ns']
start = re.search(r'\[(\d+\.\d+)\] \[bt_navigator\]: Begin navigating',nav)
end = re.search(r'\[(\d+\.\d+)\] \[bt_navigator\]: Goal (?:succeeded|failed|canceled)',nav)
target = re.search(r'Goal 1: map \(([^,]+), ([^)]+)\)',mission)
result = re.search(r'Goal 1 result: status (\d+), error (\d+), ([\d.]+) wall s, ([\d.]+) simulation s, pose \(([^,]+), ([^,]+), ([^)]+)\)',mission)
if start and end:
    a,b = [int(float(m[1])*1e9)-offset for m in (start,end)]
    scan = [int(r['monotonic_ns']) for r in rows('scan.csv')]
    stats = [r for r in rows('gazebo-stats.csv') if a<=int(r['monotonic_ns'])<=b]
    print('Nav2 window UTC:',utc(float(start[1])),utc(float(end[1])))
    gaps=[(y-x)/1e9 for x,y in zip(scan,scan[1:]) if x<b and y>a]
    print('Maximum scan gap s:',max(gaps,default=None))
    if len(stats)>1:
        print('RTF:',(int(stats[-1]['simulation_ns'])-int(stats[0]['simulation_ns']))/
              (int(stats[-1]['monotonic_ns'])-int(stats[0]['monotonic_ns'])))
if result:
    print('Status, error, wall and simulation seconds:',*result.groups()[:4])
    print('Final pose:',result.groups()[4:])
    print('XY error m:',math.hypot(float(result[5])-float(target[1]),float(result[6])-float(target[2])))
fail=re.search(r'\[(\d+\.\d+)\] \[planner_server\]: Failed to create a plan from potential',nav)
focus=float(fail[1]) if fail else float(end[1]) if end else float('inf')
past=[float(t) for t in re.findall(r'\[(\d+\.\d+)\] \[controller_server\]: Passing new path to controller',nav) if float(t)<=focus]
if past:
    print('Last path passed to controller:',past[-1],utc(past[-1]))
if fail:
    print('Planner extraction failure:',fail[1],utc(focus))
    print('Path handoff to failure s:',focus-past[-1] if past else None)
    tail = [line for line in nav.splitlines() if '[PathCalc]' in line and
            abs(float(re.search(r'\[(\d+\.\d+)\]',line)[1])-focus)<0.1]
    print('PathCalc messages around failure:',*[x for x in tail[-12:]],sep='\n')
else:
    print('Terminal PathCalc failures:',sum(bool(re.search(r'\[PathCalc\] (?:Out of bounds|Zero gradient|No path found)',line)) for line in nav.splitlines()))
print('NavFn propagation diagnostics:',len(re.findall(r'\[NavFn\] Used',nav)))
print('PathCalc oscillation fallback diagnostics:',len(re.findall(r'\[PathCalc\] oscillation detected',nav)))
if Path('cpu.csv').exists():
    cpu=rows('cpu.csv')
    def utilization(a,b):
        d={k:int(b[k])-int(a[k]) for k in ('user','nice','system','idle','iowait','irq','softirq','steal')}
        return 100*sum(d[k] for k in ('user','nice','system','irq','softirq'))/sum(d.values())
    print('Guest CPU average/peak:',utilization(cpu[0],cpu[-1]),max(utilization(a,b) for a,b in zip(cpu,cpu[1:])))
