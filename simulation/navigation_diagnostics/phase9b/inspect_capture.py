from collections import Counter, deque
import csv
import json
import math
from pathlib import Path
import re

with open('events.jsonl') as file:
    events = [json.loads(line) for line in file]
with open('trace.csv') as file:
    tf = list(csv.DictReader(file))
with open('cells.bin','rb') as file:
    cells = file.read()
mission = Path('mission.log').read_text()
nav = Path('nav.log').read_text()
target = re.search(r'Goal 1: map \(([^,]+), ([^)]+)\), cost (\d+)', mission)
begin = re.search(r'\[(\d+\.\d+)\] \[bt_navigator\]: Begin navigating', nav)
end = re.search(r'\[(\d+\.\d+)\] \[bt_navigator\]: Goal (?:succeeded|failed|canceled)', nav)
planner_error = re.search(r'\[(\d+\.\d+)\] \[planner_server\]: Failed to create a plan from potential', nav)
print('Event counts including startup:', dict(Counter(event['kind'] for event in events)))
if not target or not begin or not end:
    raise SystemExit('No completed goal window')
start_ns, end_ns = [int(float(x[1])*1e9) for x in (begin,end)]
focus_ns = int(float(planner_error[1])*1e9) if planner_error else end_ns
goal = [float(target[1]),float(target[2])]
plans = [e for e in events if e['kind']=='plan' and start_ns <= e['wall_ns'] <= focus_ns]
print('Published plans in goal window:',len(plans))
if plans:
    last = plans[-1]
    pts = last['poses']
    print('Last plan:', dict(wall_ns=last['wall_ns'], stamp_ns=last['stamp_ns'], frame=last['frame'],
                            count=len(pts), start=pts[0][:2], end=pts[-1][:2],
                            length_m=sum(math.dist(a[:2],b[:2]) for a,b in zip(pts,pts[1:])),
                            waypoints=[pts[i][:2] for i in sorted(set([0,len(pts)//4,len(pts)//2,3*len(pts)//4,len(pts)-1]))]))
print('Initial target cost:',target[3])
grids = [e for e in events if e['kind']=='grid' and e['wall_ns'] <= focus_ns]
updates = [e for e in events if e['kind']=='update' and e['wall_ns'] <= focus_ns]

def closest(t, when):
    return min((r for r in tf if r['topic']==t),key=lambda r:abs(int(r['wall_ns'])-when))

def map_pose(when):
    a = closest('map>odom',when)
    b = closest('odom>base_footprint',when)
    theta = 2*math.atan2(float(a['qz']),float(a['qw']))
    x,y = float(b['x']),float(b['y'])
    return [float(a['x'])+math.cos(theta)*x-math.sin(theta)*y,
            float(a['y'])+math.sin(theta)*x+math.cos(theta)*y]

def show_grid(e, patches=()):
    raw = bytearray(cells[e['offset']:e['offset']+e['size']])
    w,h = e['width'],e['height']
    sample = patches[-1] if patches else e
    for patch in patches:
        px,py,pw,ph = (patch[k] for k in ('x','y','width','height'))
        data = cells[patch['offset']:patch['offset']+patch['size']]
        if px+pw > w or py+ph > h:
            raise ValueError('Patch exceeds grid')
        for row in range(ph):
            i = (py+row)*w+px
            raw[i:i+pw] = data[row*pw:(row+1)*pw]
    robot = map_pose(sample['wall_ns'])
    print('Grid:',dict(age_to_focus_s=(focus_ns-sample['wall_ns'])/1e9, stamp_ns=sample['stamp_ns'],
                      base_origin=e['origin'][:2], size=[w,h], resolution=e['resolution'],
                      patches_applied=len(patches)))
    def indices(xy, rounding=math.floor):
        return tuple(rounding((p-o)/e['resolution']) for p,o in zip(xy,e['origin'][:2]))

    def value_at(x,y):
        return raw[y*w+x] if 0<=x<w and 0<=y<h else None

    for name,xy in [('robot',robot),('goal',goal)]:
        x,y=indices(xy)
        value=raw[y*w+x] if 0<=x<w and 0<=y<h else None
        neighbors=Counter(raw[i*w+j] for i in range(max(0,y-2),min(h,y+3))
                          for j in range(max(0,x-2),min(w,x+3)))
        navfn_cell = indices(xy,lambda value:math.floor(value+0.5))
        print(name,dict(xy=xy,cell=[x,y],cost=value,neighborhood=dict(sorted(neighbors.items())),
                        navfn_rounded_cell=navfn_cell,navfn_rounded_cost=value_at(*navfn_cell)))
    robot_cell, goal_cell = [indices(xy,lambda v:math.floor(v+0.5)) for xy in (robot,goal)]
    def connected(allow_unknown):
        pending = deque([robot_cell])
        seen = {robot_cell}
        while pending:
            x,y = pending.popleft()
            if (x,y)==goal_cell:
                return True
            for p in ((x-1,y),(x+1,y),(x,y-1),(x,y+1)):
                v=value_at(*p)
                if v is None or v in (253,254) or (v==255 and not allow_unknown) or p in seen:
                    continue
                seen.add(p)
                pending.append(p)
        return False
    print('Published-grid four-neighbor connectivity (unknown allowed / disallowed):',
          connected(True),connected(False))
    if plans:
        last_before = [p for p in plans if p['wall_ns']<=sample['wall_ns']]
        selected = last_before[-1] if last_before else plans[0]
        costs = Counter(value_at(*indices(p[:2],lambda v:math.floor(v+0.5))) for p in selected['poses'])
        print('Path waypoint sampled costs at grid time:',dict(costs))

for e in grids[-3:]:
    show_grid(e)
if grids:
    later = [e for e in updates if e['wall_ns'] > grids[-1]['wall_ns']]
    print('Updates after last full grid, before focus:',len(later))
    if later:
        show_grid(grids[-1],later)
focus_tf=[r for r in tf if r['topic']=='map>odom' and abs(int(r['wall_ns'])-focus_ns)<=2e9]
print('map>odom distinct values within two wall seconds of focus:',len(set(tuple(r[k] for k in ('x','y','qz','qw')) for r in focus_tf)))
if plans and not planner_error:
    prior = [1.48,-0.13]
    comparable = min(plans,key=lambda p:math.dist(p['poses'][0][:2],prior))
    print('Closest successful replan to Phase 8G failure position:',
          dict(wall_ns=comparable['wall_ns'],stamp_ns=comparable['stamp_ns'],
               start=comparable['poses'][0][:2],distance_m=math.dist(comparable['poses'][0][:2],prior),
               path_points=len(comparable['poses'])))
    available = [e for e in grids if e['wall_ns'] <= comparable['wall_ns']]
    if available:
        base = available[-1]
        patches = [e for e in updates if base['wall_ns'] < e['wall_ns'] <= comparable['wall_ns']]
        print('Closest published grid for comparable replan:')
        show_grid(base,patches)
