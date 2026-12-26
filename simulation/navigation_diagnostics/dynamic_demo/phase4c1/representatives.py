"""Detailed replay trajectories for named schedule candidates."""
import csv
import json
import sys
from pathlib import Path

import numpy as np

from search import (DEMO, MARGIN, RATES, DT, STATIC, BODY_DIAMETER, RADIUS, PLAN, MAP, SENSOR,
                    baseline, profiles, transform_paths, interpolate, warp, reconstruct,
                    visible, point_segment, polyline, model)


def main(output):
    table=list(csv.DictReader((output/'candidate-schedules.csv').open()))
    times,robot,stages,_=baseline()
    P=profiles()
    ref=json.loads((DEMO/'phase4b_evidence/recorded_paths.json').read_text())
    plans={n:items[0] for n,items in transform_paths(ref).items()}
    _,walls=reconstruct()
    config=json.loads((DEMO/'obstacle_config.json').read_text())['columns']
    B=lambda goal:stages[(str(goal),'begin')]
    E=lambda goal:stages[(str(goal),'end')]
    named=[
        ('3_early_G2_leg','3',63.5),('3_G2_approach','3',E(2)-2),
        ('3_G2_success','3',E(2)),('3_first_G3_plan','3',max(B(3),plans['3']['sim_s'])),
        ('4_first_G5_plan','4',max(B(5),plans['4']['sim_s'])),
        ('4_outbound_delayed','4',128.40),('4_G5_success','4_return',E(5)),
        ('4_return_after_sweep_clears','4_return',163.80),
        ('4_return_late_G6','4_return',168.70),
        ('7_earliest_G6_leg','7',B(6)),('7_safe_G6_approach','7',168.40),
        ('7_G6_success','7',E(6)),('7_first_G7_plan','7',max(B(7),plans['7']['sim_s'])),
        ('7_after_earliest_nominal_return','7',174.55),('7_late_after_robot_passes','7',192.0)]
    report={}
    with (output/'representative-traces.csv').open('w') as f:
        writer=csv.writer(f)
        writer.writerow(['candidate','rate','latency_s','sim_s','robot_x','robot_y','column_x','column_y','center_m',
                         'plan_available','disk_overlaps_remaining_path','footprint_obstruction_ahead','geometric_lidar_visible'])
        for label,key,wanted in named:
            n=key[0]
            returning=key.endswith('return')
            path=plans[n]['path']
            source=[r for r in table if r['action']==key]
            nominal=min({float(r['nominal_request_sim_s']) for r in source},key=lambda t:abs(t-wanted))
            scenarios=[r for r in source if float(r['nominal_request_sim_s'])==nominal]
            blockers=list(STATIC)+[data['end'] if other=='3' and n!='3' else data['start']
                                   for other,data in config.items() if other!=n]
            start_bound={'3':B(2),'4':B(5),'4_return':E(5),'7':B(6)}[key]
            end_bound={'3':E(3),'4':E(5),'4_return':E(7),'7':E(7)}[key]
            motion=P[n]['return' if returning else 'outbound']
            rows=[]
            for row in scenarios:
                rate=float(row['rate'])
                start=float(row['start_s'])
                plan=float(row['plan_s'])
                settle=float(row['settle_s'])
                stamps=np.unique(np.r_[np.arange(start,settle+.0001,DT),settle])
                t,r=warp(end_bound+.5,times,robot,rate,start_bound-.5)
                xy=interpolate(stamps,t,r)
                obs=interpolate(stamps-start,*motion)
                sep=np.linalg.norm(xy-obs,axis=1)
                vis=visible(xy,obs,walls,blockers)
                progress,arc=polyline(xy,path)
                seg=point_segment(obs[:,None,:],path[:-1],path[1:])
                stay_ahead=arc[1:]>progress[:,None]+.025
                disk=np.any((seg<=RADIUS)&stay_ahead,axis=1) if not returning else np.zeros(len(sep),bool)
                body=np.any((seg<=BODY_DIAMETER)&stay_ahead,axis=1) if not returning else np.zeros(len(sep),bool)
                closure=np.linalg.norm(obs-np.asarray(config['4']['start']),axis=1)-.30 < .30
                if n=='7':
                    body &= closure
                for j in range(len(sep)):
                    writer.writerow([label,rate,row['lag_s'],stamps[j],*xy[j],*obs[j],sep[j],int(stamps[j]>=plan),
                                     int(disk[j]),int(body[j]),int(vis[j])])
                def first(mask):
                    return float(stamps[np.flatnonzero(mask)[0]]) if np.any(mask) else None
                raw_span=np.any(seg<=BODY_DIAMETER,axis=1)
                obs_start=first(body)
                closest_pos=obs[np.flatnonzero(body)[0]] if np.any(body) else obs[-1]
                valid=t>=plan
                nearest=valid & (np.linalg.norm(r-closest_pos,axis=1)<=MARGIN)
                arrival=float(t[np.flatnonzero(nearest)[0]]) if np.any(nearest) else None
                rows.append(dict(raw=row, first_geometric_visibility=first(vis),
                                 first_raw_footprint=first(raw_span) if not returning else None,
                                 first_route_disk_overlap=first(disk), first_route_footprint=obs_start,
                                 first_closure=first(closure) if n=='7' else None,
                                 first_visible_while_ahead=first(vis&body&(stamps>=plan)),
                                 robot_enters_affected_region=arrival,
                                 minimum_held_center_before_goal_m=float(np.min(
                                     np.linalg.norm(r[t>=settle]-obs[-1],axis=1))) if np.any(t>=settle) else None))
            report[label]=dict(nominal_request_sim_s=nominal,
                stage='G'+str(2 if n=='3' and nominal<B(3) else 3 if n=='3' else
                    5 if key=='4' else 6 if nominal<B(7) else 7),
                cases=rows)
    (output/'representatives.json').write_text(json.dumps(report,indent=2)+'\n')


if __name__=='__main__':
    main(Path(sys.argv[1]))
