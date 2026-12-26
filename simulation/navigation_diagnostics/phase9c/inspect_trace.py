from collections import Counter
import csv
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import re

nav = Path('nav.log').read_text()
mission = Path('mission.log').read_text()
plans = [json.loads(line) for line in Path('plans.jsonl').read_text().splitlines()]
fail = re.search(r'\[(\d+\.\d+)\] \[planner_server\]: Failed to create a plan from potential',nav)
status = re.search(r'Goal 1 result: status (\d+), error (\d+)',mission)
stop = re.search(r'\[(\d+\.\d+)\] \[bt_navigator\]: Goal (?:succeeded|failed|canceled)',nav)
if not status or not stop:
    raise SystemExit('No completed Goal 1')
focus = float((fail or stop)[1])
debug = []
for line in nav.splitlines():
    if '[PathCalc]' in line:
        time_match = re.search(r'\[(\d+\.\d+)\]',line)
        label = line.split('[PathCalc] ',1)[-1]
        debug.append((float(time_match[1]),label))
print('PathCalc messages:',dict(Counter(label for _,label in debug)))
print('Focus UTC:',datetime.fromtimestamp(focus,timezone.utc).isoformat())
if fail:
    print('Debug notices at failed replan:',[event for event in debug if abs(event[0]-focus)<0.1][-25:])
preceding = [p for p in plans if p['wall_ns']/1e9<=focus and p['poses']]
if preceding:
    p = preceding[-1]
    geometry = [[a[0],a[1]] for a in p['poses']]
    print('Last successful plan:',dict(stamp_ns=p['stamp_ns'],received_utc=datetime.fromtimestamp(p['wall_ns']/1e9,timezone.utc).isoformat(),
        wall_s_before_focus=focus-p['wall_ns']/1e9,start=geometry[0],target=geometry[-1],
        points=len(geometry),length=sum(math.dist(a,b) for a,b in zip(geometry,geometry[1:]))))
    near = min(preceding,key=lambda p:math.dist(p['poses'][0][:2],[1.48,-0.13]))
    print('Successful plan closest to 8G start:',near['poses'][0][:2],len(near['poses']))
print('Published plans captured:',len(plans))
trace=list(csv.DictReader(open('trace.csv')))
for topic in ('map>odom','odom>base_footprint'):
    close=[r for r in trace if r['topic']==topic and abs(int(r['wall_ns'])/1e9-focus)<=1.1]
    print(topic,[(round(int(r['wall_ns'])/1e9-focus,3),r['stamp_ns'],r['x'],r['y'],r['qz'],r['qw']) for r in close])
