"""Measure each cylinder's dynamic interaction from the native physics archive."""
import csv
from itertools import groupby
import json
from math import dist
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent.parent
sys.path.append(str(ROOT/'phase4e2'))
from summarize import main as summarize

MODELS = {n:f'/model/dynamic_column_{n}/' for n in (3,4,7)}


def audit(folder):
    summarize(folder)
    summary=json.loads((folder/'mission-summary.json').read_text())
    motion={n:{} for n in MODELS}
    events={int(n):record['events'] for n,record in summary['obstacles'].items()}
    start={}
    finish={}
    stop={}
    for n,history in events.items():
        for item in history:
            t=float(item['sim_s'])
            if item['state']=='MOVING':
                start[n]=t
            if item['state']=='SUCCESS':
                finish[n]=t
            if item['state'] in ('SUCCESS','HELD','FAILURE'):
                stop[n]=t
        motion[n]['physical_start_sim_s']=start.get(n)
        motion[n]['target_settled_sim_s']=finish.get(n)
        motion[n]['stop_sim_s']=stop.get(n)
        motion[n]['duration_until_stop_sim_s']=stop[n]-start[n] if n in stop and n in start else None
        motion[n]['cruise_mps']=None
        motion[n]['peak_actual_speed_mps']=None
        with (folder/f'tracking-{n}.csv').open() as stream:
            peak=0.
            for row in csv.DictReader(stream):
                speed=abs(float(row['joint_mps']))
                peak=max(speed,peak)
            motion[n]['peak_actual_speed_mps']=peak
            cap=.10 if n==4 else .08
            motion[n]['cruise_mps']=peak if abs(peak-cap)<=.05*cap else None

    separation={n:{} for n in MODELS}
    start_positions={}
    end_positions={}
    during={}
    max_visual_error={n:0. for n in MODELS}
    min_gap=None
    with (folder/'poses.csv').open() as stream:
        for _,tick in groupby(csv.DictReader(stream),key=lambda r:r['iteration']):
            robot=None
            geometry={}
            other=None
            for row in tick:
                entity=row['entity']
                kind=row['kind']
                position=tuple(float(row[axis]) for axis in ('x','y','z'))
                stamp=float(row['sim_s'])
                if kind=='robot':
                    robot=position[:2]
                if kind=='collision' and entity.endswith('/one_two'):
                    other=position[:2]
                for n in MODELS:
                    if MODELS[n] in entity:
                        geometry[n,kind]=position
            for n in MODELS:
                collision=geometry.get((n,'collision'))
                visual=geometry.get((n,'visual'))
                if collision is None or visual is None or robot is None:
                    continue
                max_visual_error[n]=max(max_visual_error[n],dist(collision,visual))
                xy=collision[:2]
                start_positions.setdefault(n,xy)
                end_positions[n]=xy
                distance=dist(xy,robot)
                statuses=['all']
                if n in start and start[n]<=stamp<=stop.get(n,float('inf')):
                    statuses.append('motion')
                    during[n]=max(during.get(n,0.),dist(start_positions[n],xy))
                if n in finish and stamp>=finish[n]:
                    statuses.append('parked')
                for key in statuses:
                    separation[n][key]=min(separation[n].get(key,float('inf')),distance)
                if n==7 and other is not None:
                    min_gap=dist(other,xy)-.30
    for n in MODELS:
        motion[n].update(start_xy=start_positions.get(n),end_xy=end_positions.get(n),
                         max_travel_during_motion_m=during.get(n,0.),
                         center_separation_m=separation[n],
                         nominal_surface_clearance_m={k:v-.30 for k,v in separation[n].items()},
                         max_collision_visual_center_error_m=max_visual_error[n])
    result=dict(motion=motion, final_7_8_surface_gap_m=min_gap)
    (folder/'physical-interactions.json').write_text(json.dumps(result,indent=2)+'\n')


if __name__=='__main__':
    audit(Path(sys.argv[1]))
