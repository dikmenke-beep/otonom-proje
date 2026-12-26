from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
import csv
import json
import math
from pathlib import Path
import re
from statistics import mean, median

EPS = 1e-5
def read(file):
    with open(file) as source:
        return list(csv.DictReader(source))

nav = Path('nav.log').read_text()
starts = [int(float(value)*1e9) for value in re.findall(r'\[(\d+\.\d+)\] \[bt_navigator\]: Begin navigating',nav)]
ends = [int(float(value)*1e9) for value in re.findall(r'\[(\d+\.\d+)\] \[bt_navigator\]: Goal (?:succeeded|failed|canceled)',nav)]
if len(starts)<4 or len(ends)<4:
    raise SystemExit('No completed Goal 4')
begin,end = starts[3],ends[3]
trace = read('trace.csv')
offset = int(median(int(r['wall_ns'])-int(r['monotonic_ns']) for r in trace))
native = read('gazebo-stats.csv')
native_wall = [int(r['monotonic_ns'])+offset for r in native]

def sim_at(wall):
    i = bisect_right(native_wall,wall)
    a,b = native[i-1],native[i]
    u,v = int(a['simulation_ns']),int(b['simulation_ns'])
    return round(u+(v-u)*(wall-native_wall[i-1])/(native_wall[i]-native_wall[i-1]))

sim_start,sim_end = sim_at(begin),sim_at(end)
active = [r for r in trace if begin <= int(r['wall_ns']) <= end]

def series(topic):
    return [dict(stamp=int(r['stamp_ns']),wall=int(r['monotonic_ns']),vx=float(r['vx']),wz=float(r['wz']))
            for r in active if r['topic']==topic]

up,down,odom = map(series,('/cmd_vel_nav','/cmd_vel','/odom'))

def interval_summary(samples,low,high):
    window = [r for r in samples if low <= r['stamp'] < high]
    if not window:
        return {}
    vx,wz = ([r[key] for r in window] for key in ('vx','wz'))
    return dict(samples=len(window),linear_mean=mean(vx),linear_max=max(vx),linear_min=min(vx),
                angular_mean=mean(wz),angular_min=min(wz),angular_max=max(wz),
                nonzero_linear=sum(abs(x)>EPS for x in vx),nonzero_angular=sum(abs(x)>EPS for x in wz))

def zero_episodes(samples, angular):
    zones = []
    run = None
    last = None
    last_wall = None
    for r in samples:
        t = r['stamp']
        zero = abs(r['vx'])<=EPS and (not angular or abs(r['wz'])<=EPS)
        if run is not None and (not zero or r['wall']-last_wall>350_000_000):
            stop = t if r['wall']-last_wall<=350_000_000 else last
            zones.append([(run-sim_start)/1e9,max(0,(stop-run)/1e9)])
            run = None
        if zero and run is None:
            run = t
        last = t
        last_wall = r['wall']
    if run is not None:
        zones.append([(run-sim_start)/1e9,(last-run)/1e9])
    return zones

def gaps(samples):
    return sorted(((b['wall']-a['wall'])/1e9,(a['stamp']-sim_start)/1e9)
                  for a,b in zip(samples,samples[1:]))

def pairs(a,b):
    key = lambda r: (r['stamp'],round(r['vx'],8),round(r['wz'],8))
    x,y = (Counter(map(key,s)) for s in (a,b))
    exact = x&y
    dx,dy = x-exact,y-exact
    left = defaultdict(list)
    right = defaultdict(list)
    for (t,v,w),n in dx.items():
        left[t].extend([(v,w)]*n)
    for (t,v,w),n in dy.items():
        right[t].extend([(v,w)]*n)
    mismatch = sum(min(len(left[t]),len(right[t])) for t in left.keys()&right.keys())
    return dict(exact=sum(exact.values()),same_stamp_value_mismatch=mismatch,
                upstream_only=sum(dx.values())-mismatch,downstream_only=sum(dy.values())-mismatch,
                mismatch_examples=[(t,left[t],right[t]) for t in sorted(left.keys()&right.keys())[:5]])

details = {'goal4_sim_start_s':sim_start/1e9,'goal4_sim_end_s':sim_end/1e9,'windows':[]}
for start in range(sim_start,sim_end,5_000_000_000):
    if start >= sim_start+15_000_000_000 and sim_end-start<150_000_000:
        break
    stop=min(start+5_000_000_000,sim_end)
    details['windows'].append(dict(interval_s=[(start-sim_start)/1e9,(stop-sim_start)/1e9],
        upstream=interval_summary(up,start,stop),downstream=interval_summary(down,start,stop),
        odometry=interval_summary(odom,start,stop),
        pairing=pairs([r for r in up if start<=r['stamp']<stop],[r for r in down if start<=r['stamp']<stop])))
details['pairing_entire_window']=pairs(up,down)
for name,s in [('upstream',up),('downstream',down)]:
    g=gaps(s)
    full_zero=zero_episodes(s,True)
    linear_zero=zero_episodes(s,False)
    details[name+'_timing']=dict(sample_count=len(s),max_gap_wall_s=g[-1][0] if g else None,
                                 gaps_over_0p35_s=sum(gap>0.35 for gap,_ in g),
                                 first_command_after_goal_wall_s=((s[0]['wall']+offset-begin)/1e9 if s else None),
                                 last_command_before_result_wall_s=((end-offset-s[-1]['wall'])/1e9 if s else None),
                                 full_zero_intervals_start_and_duration_sim_s=full_zero,
                                 linear_zero_intervals_start_and_duration_sim_s=linear_zero,
                                 full_zero_total_sim_s=sum(v for _,v in full_zero),
                                 linear_zero_total_sim_s=sum(v for _,v in linear_zero))

positions=[r for r in active if r['topic']=='/odom']
if positions:
    x,y,yaw0=[float(positions[0][k]) for k in ('x','y','yaw')]
    ds=[math.hypot(float(r['x'])-x,float(r['y'])-y) for r in positions]
    dyaw=[math.remainder(float(r['yaw'])-yaw0,2*math.pi) for r in positions]
    details['odom_pose_change']=dict(net_xy_m=ds[-1],max_xy_m=max(ds),net_yaw_rad=dyaw[-1],max_abs_yaw_rad=max(map(abs,dyaw)))

plans=[json.loads(line) for line in open('plans.jsonl')]
leg=[p for p in plans if begin <= p['wall_ns'] <= end]
details['plans']=dict(count=len(leg),distinct_geometries=len({tuple(map(tuple,p['poses'])) for p in leg}),
                      first_start=leg[0]['poses'][0] if leg else None,
                      first_target=leg[0]['poses'][-1] if leg else None)
if leg and positions:
    tf_trace=[r for r in active if r['topic']=='map>odom']
    if tf_trace:
        tf=tf_trace[0]
        a=float(tf['yaw'])
        rx=float(tf['x'])+math.cos(a)*x-math.sin(a)*y
        ry=float(tf['y'])+math.sin(a)*x+math.cos(a)*y
        point=next((p for p in leg[0]['poses'] if math.dist(p,[rx,ry])>=0.3),None)
        heading=math.remainder(a+yaw0,2*math.pi)
        if point:
            details['initial_path_heading_error_rad']=math.remainder(math.atan2(point[1]-ry,point[0]-rx)-heading,2*math.pi)
        details['map_to_odom_distinct']=len({tuple(r[k] for k in ('x','y','yaw')) for r in tf_trace})

print(json.dumps(details,indent=2))
