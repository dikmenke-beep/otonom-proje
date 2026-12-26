"""Recheck the selected complete schedule without assuming a navigation response."""
import csv
import json
from pathlib import Path
import sys

import numpy as np

from redesign import (DEMO, CONFIG, INIT7, COL8, PARK3, PARK4, RATES, RADIUS, braking,
                      baseline, profiles, transform_paths, point_segment,
                      polyline, profile)
from optimize import interpolate, warp, reconstruct, STATIC
from geometry import movement


def main(folder):
    d=json.loads((folder/'redesign.json').read_text())
    choice=d['selected']
    if choice is None:
        raise RuntimeError('No candidate passed')
    c=d['timing'][choice]
    raw=json.loads((DEMO/'phase4b_evidence/recorded_paths.json').read_text())
    paths=transform_paths(raw)
    ts,values,stages,_=baseline()
    reference=profiles()['3']['outbound']
    a4=np.array(CONFIG['4']['start'])
    target7=np.array(c['geometry']['end'])
    mov4=profile(np.linalg.norm(PARK4-a4),.10)
    p4=a4+(mov4[:,1]/np.linalg.norm(PARK4-a4))[:,None]*(PARK4-a4)
    mov7=profile(np.linalg.norm(target7-INIT7),.08)
    p7=INIT7+(mov7[:,1]/np.linalg.norm(target7-INIT7))[:,None]*(target7-INIT7)
    selected={
        '3':d['earlier_movements'][str(('3',.08,62.58203))],
        '4':d['earlier_movements'][str(('4',.10,128.356))],
        '7':c['selected_times']['cases'],
    }
    assert all(row['behavior_pass'] for n in ('3','4') for row in selected[n].values())
    assert all(row['dynamic_pass'] for row in selected['7'].values())
    earliest={}
    for before,after in [('3','4'),('4','7')]:
        earliest[f'{before}_to_{after}']=min(
           min(row['actual_start_s'] for k,row in selected[after].items() if float(k.split('/')[0])==rate)
           - max(row['settle_s'] for k,row in selected[before].items() if float(k.split('/')[0])==rate)
           for rate in RATES)
    assert min(earliest.values())>0
    first_stage={'3':'2','4':'5','7':'6'}
    target_stage={'3':'3','4':'5','7':'7'}
    motion={'3':reference,'4':(mov4[:,0],p4),'7':(mov7[:,0],p7)}
    dense={}
    active={}
    with (folder/'schedule-traces.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow(['column','case','sim_s','robot_x','robot_y','column_x','column_y','center_separation_m'])
        for n,cases in selected.items():
            first=stages[first_stage[n],'begin']
            if n=='7':
                first=min(first,stages['5','end'])
            left=first-.6
            right=stages[target_stage[n],'end']+.6
            originals=ts[(ts>=left)&(ts<=right)]
            steps,xy=motion[n]
            for key,row in cases.items():
                rate,lag=map(float,key.split('/'))
                clock,route=warp(right,ts,values,rate,left)
                time=row['actual_start_s']+steps
                robot=interpolate(time,clock,route)
                separation=np.linalg.norm(robot-xy,axis=1)
                envelope=braking(.10 if n=='4' else .08,lag)['no_robot_brake_stop_envelope_m']
                dense[f'{n}/{key}']=dict(min_center_m=float(separation.min()),
                    min_surface_m=float(separation.min()-.30),envelope_m=envelope,margin_m=float(separation.min()-envelope))
                for i in range(0,len(time),50):
                    w.writerow([n,key,time[i],*robot[i],*xy[i],separation[i]])
                if n=='3':
                    continue
                # Recompute overlap against the latest received baseline plan
                # at each sample, with a 100 ms simulated receipt allowance.
                plan_times=np.interp([p['sim_s'] for p in paths[n]],originals,clock)+.10
                samples=np.arange(time[0],min(time[-1]+4,clock[-1]),.05)
                obstacles=interpolate(samples,time,xy)
                robots=interpolate(samples,clock,route)
                first_footprint=None
                first_disk=None
                refs=set()
                closed_refs=set()
                first_closed=None
                for i,t in enumerate(samples):
                    p=np.searchsorted(plan_times,t,side='right')-1
                    if p<0:
                        continue
                    path=paths[n][p]['path']
                    progress,arc=polyline(robots[i:i+1],path)
                    gap=point_segment(obstacles[i],path[:-1],path[1:])
                    ahead=(arc[1:]>progress[0]+.025)
                    if (ahead&(gap<=.30)).any():
                        refs.add(p)
                        if n=='7' and np.linalg.norm(obstacles[i]-COL8)<.60:
                            closed_refs.add(p)
                            if first_closed is None:
                                first_closed=float(t)
                        if first_footprint is None:
                            first_footprint=float(t)
                    if first_disk is None and (ahead&(gap<=RADIUS)).any():
                        first_disk=float(t)
                active[f'{n}/{key}']=dict(first_footprint_s=first_footprint,first_disk_s=first_disk,
                                         distinct_overlapped_baseline_plans=len(refs),
                                         first_closed_passage_footprint_s=first_closed,
                                         distinct_closed_passage_overlaps=len(closed_refs))
    assert min(d['margin_m'] for d in dense.values())>=0
    # Separately report post-settlement exposure on the unreactive baseline.
    parked={}
    for label,center in [('3',PARK3),('4',PARK4),('7',target7)]:
        start=selected[label]['1.0/0.0']['settle_s']
        parked[label]={}
        for goal in ('3','4','5','6','7','START'):
            lo=max(start,stages[goal,'begin'])
            hi=stages[goal,'end']
            selection=(ts>=lo)&(ts<=hi)
            if np.any(selection):
                sep=np.linalg.norm(values[selection,:2]-center,axis=1)
                closest=int(np.argmin(sep))
                parked[label][goal]=dict(center_m=float(sep[closest]),
                    surface_m=float(sep[closest]-.30),stamp_s=float(ts[selection][closest]))
    occupied=[]
    for n,points in [('3',PARK3),('4',PARK4),('7',target7)]:
        for name,point in [('3',PARK3),('4',PARK4),('7',target7)]:
            if n<name:
                occupied.append(dict(pair=n+'-'+name,surface_m=float(np.linalg.norm(points-point)-.30)))
    _,walls=reconstruct()
    stage_geometry={}
    for n,other in [('3',[CONFIG['4']['start'],INIT7]),('4',[PARK3,INIT7]),('7',[PARK3,PARK4])]:
        start=np.asarray(CONFIG[n]['start'])
        end=np.asarray(CONFIG[n]['end']) if n!='7' else target7
        fixed={str(i):position for i,position in enumerate(np.vstack((STATIC,other)))}
        stage_geometry[n]=movement(f'column {n}',start,end,walls,fixed)
    assert min(item['minimum_clearance_m'] for item in stage_geometry.values())>0
    output=dict(swept_geometry=stage_geometry,no_simultaneous_min_gap_s=earliest,motion_dense=dense,active_path=active,
                parked_unreactive_baseline=parked,final_dynamic_pair_gaps=occupied)
    (folder/'combined-check.json').write_text(json.dumps(output,indent=2)+'\n')


if __name__=='__main__':
    main(Path(sys.argv[1]))
