import json
import math
from pathlib import Path
import re
from collections import Counter

nav = Path('nav.log').read_text()
events = [json.loads(line) for line in Path('events.jsonl').read_text().splitlines()]
cells = Path('cells.bin').read_bytes()
plans = [event for event in events if event['kind']=='plan' and len(event['poses'])>=2]
windows = [float(t) for t in re.findall(r'\[(\d+\.\d+)\] \[bt_navigator\]: Begin navigating',nav)]
ends = [float(t) for t in re.findall(r'\[(\d+\.\d+)\] \[bt_navigator\]: Goal (?:succeeded|failed|canceled)',nav)]
print('Captured event counts:',dict(Counter(e['kind'] for e in events)))
if not plans:
    raise SystemExit(0)

# Each full publish establishes the origin and base cells for subsequent updates.
def grid_snapshots():
    snapshots = []
    grid = data = None
    for event in events:
        if event['kind'] not in {'grid','update'}:
            continue
        data_bytes = cells[event['offset']:event['offset']+event['size']]
        assert len(data_bytes) == event['width']*event['height']
        if event['kind']=='grid':
            grid = event
            data = bytearray(data_bytes)
        elif grid:
            x,y,w,h = (event[k] for k in ('x','y','width','height'))
            stride = grid['width']
            assert x+w <= stride and y+h <= grid['height']
            for i in range(h):
                j = (y+i)*stride+x
                data[j:j+w] = data_bytes[i*w:(i+1)*w]
        if grid:
            snapshots.append((event['wall_ns'],grid,bytes(data)))
    return snapshots


def cost(snapshot, pose):
    _, grid, data = snapshot
    x,y = (math.floor((v-o)/grid['resolution']) for v,o in zip(pose[:2],grid['origin'][:2]))
    if 0<=x<grid['width'] and 0<=y<grid['height']:
        return data[y*grid['width']+x]


def point_on_path(p,path,threshold):
    return any(math.dist(p[:2],q[:2]) <= threshold for q in path)


def facing_path(previous, new):
    start = new[0][:2]
    nearby = min(range(len(previous)),key=lambda j: math.dist(previous[j][:2],start))
    if math.dist(previous[nearby][:2],start)>0.25:
        return ()
    return previous[nearby:]


snapshots = grid_snapshots()
from bisect import bisect_right
times = [e[0] for e in snapshots]
for i,start in enumerate(windows,1):
    end = ends[i-1] if i<=len(ends) else float('inf')
    leg = [p for p in plans if start <= p['wall_ns']/1e9 <= end]
    print('Goal',i,'multi-point plans',len(leg))
    if not leg:
        continue
    first,last = leg[0],leg[-1]
    for label,p in [('first',first),('last',last)]:
        pts = p['poses']
        print(label,'plan',p['stamp_ns'],len(pts),'points',pts[0][:2],'to',pts[-1][:2],
              'length m',round(sum(math.dist(a[:2],b[:2]) for a,b in zip(pts,pts[1:])),3))
    candidates=[]
    for a,b in zip(leg,leg[1:]):
        ia,ib = [bisect_right(times,p['wall_ns'])-1 for p in (a,b)]
        if not 0 <= ia < ib:
            continue
        before,after = snapshots[ia],snapshots[ib]
        old = facing_path(a['poses'],b['poses'])
        fresh_blockages = []
        for p in old:
            old_cost,new_cost=cost(before,p),cost(after,p)
            if (old_cost is not None and new_cost in (253,254)
                    and old_cost not in (253,254)
                    and not point_on_path(p,b['poses'],0.12)):
                fresh_blockages.append((p[:2],old_cost,new_cost))
        if len(fresh_blockages)>=3:
            candidates.append((a['stamp_ns'],b['stamp_ns'],len(fresh_blockages),fresh_blockages[:4]))
    print('Published-grid/path circumstantial blockage candidates:',len(candidates))
    for candidate in candidates[:5]:
        print(candidate)
