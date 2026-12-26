from bisect import bisect_right
from collections import Counter
import csv
import json
import math
from pathlib import Path
import re

nav = Path('nav.log').read_text()
starts = [int(float(t)*1e9) for t in re.findall(r'\[(\d+\.\d+)\] \[bt_navigator\]: Begin navigating',nav)]
ends = [int(float(t)*1e9) for t in re.findall(r'\[(\d+\.\d+)\] \[bt_navigator\]: Goal (?:succeeded|failed|canceled)',nav)]
if len(starts)<4 or len(ends)<4:
    raise SystemExit('No completed Goal 4')
start,end = starts[3],ends[3]
events=[json.loads(line) for line in open('local-grid.jsonl')]
cells=Path('local-cells.bin').read_bytes()
trace=list(csv.DictReader(open('trace.csv')))
plans=[p for line in open('plans.jsonl') if start<=(p:=json.loads(line))['wall_ns']<=end]

def nearest(topic,wall):
    return min((r for r in trace if r['topic']==topic),key=lambda r:abs(int(r['wall_ns'])-wall))

def cost(grid,data,x,y):
    res=grid['resolution']
    i=math.floor((x-grid['origin'][0])/res)
    j=math.floor((y-grid['origin'][1])/res)
    if 0<=i<grid['width'] and 0<=j<grid['height']:
        return data[j*grid['width']+i]

def summarize(grid,data,wall):
    if grid['frame']!='odom':
        raise ValueError(f'Unexpected local grid frame {grid["frame"]}')
    odom=nearest('/odom',wall)
    x,y,yaw=(float(odom[k]) for k in ('x','y','yaw'))
    transform=nearest('map>odom',wall)
    tx,ty,theta=(float(transform[k]) for k in ('x','y','yaw'))
    world_x=tx+math.cos(theta)*x-math.sin(theta)*y
    world_y=ty+math.sin(theta)*x+math.cos(theta)*y
    plan_idx=bisect_right([p['wall_ns'] for p in plans],wall)-1
    plan=plans[plan_idx] if plan_idx>=0 else None
    near_path=[]
    if plan:
        for px,py in plan['poses']:
            separation=math.hypot(px-world_x,py-world_y)
            if separation>0.6:
                break
            ox=math.cos(theta)*(px-tx)+math.sin(theta)*(py-ty)
            oy=-math.sin(theta)*(px-tx)+math.cos(theta)*(py-ty)
            near_path.append(cost(grid,data,ox,oy))
    blockers=[]
    nearest_hard=math.inf
    nearest_lethal=math.inf
    for idx,value in enumerate(data):
        if value not in (253,254):
            continue
        yy,xx=divmod(idx,grid['width'])
        px=grid['origin'][0]+(xx+0.5)*grid['resolution']
        py=grid['origin'][1]+(yy+0.5)*grid['resolution']
        dist=math.hypot(px-x,py-y)
        nearest_hard=min(dist,nearest_hard)
        if value==254:
            nearest_lethal=min(dist,nearest_lethal)
        ang=math.remainder(math.atan2(py-y,px-x)-yaw,2*math.pi)
        if abs(ang)<math.pi/6:
            blockers.append(dist)
    return dict(relative_wall_s=round((wall-start)/1e9,3), robot_cost=cost(grid,data,x,y),
                nearest_hard_cell_m=round(nearest_hard,3),nearest_lethal_m=round(nearest_lethal,3),
                hard_cell_forward_cone_m=round(min(blockers,default=math.inf),3),
                straight_samples=[cost(grid,data,x+math.cos(yaw)*d,y+math.sin(yaw)*d) for d in (0.05,0.1,0.15,0.2,0.3,0.4,0.5)],
                first_0p6m_path_costs=dict(Counter(near_path)))

grid=data=None
samples=[]
for e in events:
    if e['wall_ns']>end:
        break
    payload=cells[e['offset']:e['offset']+e['size']]
    assert len(payload)==e['width']*e['height']
    if e['kind']=='full':
        grid=e
        data=bytearray(payload)
    elif grid:
        x,y,w,h=[e[k] for k in ('x','y','width','height')]
        assert x+w<=grid['width'] and y+h<=grid['height']
        for row in range(h):
            i=(y+row)*grid['width']+x
            data[i:i+w]=payload[row*w:(row+1)*w]
    if data and e['wall_ns']>=start:
        samples.append(summarize(grid,data,e['wall_ns']))
print('Local published snapshots analyzed:',len(samples))
if samples:
    print('Robot center cell costs:',dict(Counter(s['robot_cost'] for s in samples)))
    print('Closest lethal or inscribed-inflation cell center over leg:',min(s['nearest_hard_cell_m'] for s in samples),'m')
    print('Closest lethal cell center over leg:',min(s['nearest_lethal_m'] for s in samples),'m')
    path_cells=Counter()
    for sample in samples: path_cells.update(sample['first_0p6m_path_costs'])
    print('Local raw costs on approximately first 0.6 m of published global paths:',dict(path_cells))
    for sample in (samples[0],samples[len(samples)//2],samples[-1]):
        print(sample)
