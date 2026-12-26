"""Offline screen of an independent column 7 to column 8 closure."""
import csv
import gzip
import json
from pathlib import Path
import sys

import numpy as np
from scipy.ndimage import label

HERE=Path(__file__).resolve().parent
DEMO=HERE.parent
sys.path.insert(0,str(DEMO/'phase4c2'))
from optimize import (RATES,LAGS,STATIC, RADIUS, REQUEST_DT, braking, profiles, baseline,
                      transform_paths, reconstruct, clearance, point_segment, polyline,
                      context, evaluate, profile, list_windows, scalar)
from geometry import intersects, movement

CONFIG=json.loads((DEMO/'obstacle_config.json').read_text())['columns']
INIT7=np.array(CONFIG['7']['start'])
PARK3=np.array(CONFIG['3']['end'])
PARK4=np.array(CONFIG['4']['end'])
COL8=np.array([-1.1,0.])
WANTED=np.array([-1.1,.55])


def xy_key(x):
    return (round(float(x[0]),5),round(float(x[1]),5))


def geometry_candidates(walls, paths):
    xs,ys=np.meshgrid(np.arange(-1.40,-.799,.01),np.arange(.43,.601,.01))
    grid=np.vstack((WANTED,np.round(np.column_stack((xs.ravel(),ys.ravel())),2)))
    blockers=np.vstack((STATIC,PARK3,PARK4))
    wall=np.minimum.reduce([clearance(INIT7,grid,p)-RADIUS for p in walls.values()])
    column=np.minimum.reduce([point_segment(c,INIT7,grid)-.30 for c in blockers])
    gap=np.linalg.norm(grid-COL8,axis=1)-.30
    first=paths[0]['path']
    crosses=np.any(intersects(COL8,grid[:,None],first[:-1],first[1:]),axis=1)
    first_path_gap=np.min(point_segment(grid[:,None],first[:-1],first[1:]),axis=1)
    ok=(gap>0)&(gap<.30)&(wall>=.05)&(column>=.05)&crosses&(first_path_gap<=.15)
    return grid,wall,column,gap,crosses,first_path_gap,ok


def connectivity(walls, goals, candidate):
    step=.025
    size=.175
    xs=np.arange(-3.2,3.201,step)
    ys=np.arange(-2.55,2.551,step)
    x,y=np.meshgrid(xs,ys)
    points=np.stack((x,y),axis=-1)
    wall=np.minimum.reduce([clearance(points,points,p) for p in walls.values()])
    def examine(three, four, seven):
        free=wall>=size
        for center in STATIC:
            free &= np.linalg.norm(points-center,axis=-1)>=size+RADIUS
        for item in (three,four,seven):
            p=np.asarray(item)
            a,b=(p,p) if p.ndim==1 else p
            free &= point_segment(points,a,b)>=size+RADIUS
        regions,_=label(free)
        cells={k:(round((v[1]-ys[0])/step),round((v[0]-xs[0])/step)) for k,v in goals.items()}
        main=regions[cells['SPAWN']]
        unreachable=[k for k,c in cells.items() if main==0 or regions[c]!=main]
        return dict(unreachable=unreachable, connected_cells=int(np.sum(regions==main)) if main else 0)
    return dict(grid_m=step,robot_clearance_radius_m=size,scenarios={
        'initial':examine(CONFIG['3']['start'],CONFIG['4']['start'],INIT7),
        'column3_full_sweep':examine([CONFIG['3']['start'],PARK3],CONFIG['4']['start'],INIT7),
        'column4_full_sweep':examine(PARK3,[CONFIG['4']['start'],PARK4],INIT7),
        'column4_parked':examine(PARK3,PARK4,INIT7),
        'column7_full_sweep':examine(PARK3,PARK4,[INIT7,candidate]),
        'all_parked':examine(PARK3,PARK4,candidate)})


def screen7(candidate,source,robot,stages,path,walls,raw_plans):
    duration_profile=profile(np.linalg.norm(candidate-INIT7),.08)
    e=stages['7','end']
    b=stages['6','begin']
    ready=max(path['sim_s'],stages['7','begin'])+.10
    request=np.unique(np.r_[np.round(np.arange(b,e-duration_profile[-1,0],REQUEST_DT),5),
                           stages['6','end'],ready,ready+.10])
    cases={}
    blockers=np.vstack((STATIC,PARK3,PARK4))
    axis=(candidate-INIT7)
    geometrical=movement('column7',INIT7,candidate,walls,
         {f'fixed_{i}': p for i,p in enumerate(blockers)})
    for rate in RATES:
        ctx=context('7',stages,source,robot,path,walls,blockers,INIT7,candidate,rate)
        # G6-to-G7 connector crossing (initial relevant plan location).
        actual_path=path['path']
        hit=intersects(COL8,candidate,actual_path[:-1],actual_path[1:])
        pidx=int(np.flatnonzero(hit)[0]) if np.any(hit) else None
        # Use both the corridor proxy from the inherited evaluator and the
        # recorded crossing of the connector as the before-passage condition.
        if pidx is not None:
            from geometry import cross
            ab=candidate-COL8
            c,d=actual_path[pidx:pidx+2]
            u=cross(c-COL8,d-c)/cross(ab,d-c)
            crossing=COL8+ab*u
            along=polyline(crossing[None,:],actual_path)[0][0]
            tick=np.flatnonzero((ctx['regular']>=ctx['ready'])&(ctx['progress']>=along))
            crossing_s=float(ctx['regular'][tick[0]]) if len(tick) else np.inf
        else:
            crossing=None
            crossing_s=np.inf
        for lag in LAGS:
            data=evaluate('7',.08,lag,request,ctx,duration_profile,INIT7,candidate,COL8,None)
            timely=np.isfinite(data['closure_s'])&(data['closure_s']<crossing_s)
            after=data['actual_start_s']>=ctx['ready']-1e-8
            data['full_pass']=data['behavior_pass']&timely
            data['dynamic_pass']=data['full_pass']&data['dynamic_after_plan']&after
            data['connector_pass_s']=np.full(len(request),crossing_s)
            cases[(rate,lag)]=data
    plan_count=sum(bool(np.any(intersects(COL8,candidate,p['path'][:-1],p['path'][1:]))) for p in raw_plans)
    return request,cases,dict(geometry=geometrical,duration_s=float(duration_profile[-1,0]),
        first_connector_cross_xy=crossing.tolist() if crossing is not None else None,
        plan_connector_cross_count=plan_count,total_plans=len(raw_plans))


def serialize_candidate(request,cases,idx):
    return dict(request_nominal_sim_s=float(request[idx]),
        cases={f'{rate}/{lag}':{key:scalar(value[idx]) for key,value in rows.items()}
               for (rate,lag),rows in cases.items()},
        min_center_m=float(min(rows['min_center_m'][idx] for rows in cases.values())),
        min_surface_m=float(min(rows['min_surface_m'][idx] for rows in cases.values())),
        min_margin_m=float(min(rows['planning_margin_m'][idx] for rows in cases.values())))


def previous_candidates(stages):
    # Reuse already screened Phase 4C.2 records, retaining the distinct
    # latency variants. These motions precede the new column 7 movement.
    groups={}
    with gzip.open(DEMO/'phase4c2_evidence/candidates.csv.gz','rt') as file:
        for row in csv.DictReader(file):
            k=(row['action'],float(row['speed_mps']),float(row['request_nominal_s']))
            if k not in {('3',.08,62.58203),('4',.10,128.356),('4',.08,128.356)}:
                continue
            out=groups.setdefault(k,{})
            scenario=(float(row['rate']),float(row['latency_s']))
            out[scenario]={col:(row[col]=='True' if row[col] in ('True','False') else float(row[col]) if row[col] else None)
                           for col in ('actual_start_s','settle_s','min_center_m','planning_margin_m','plan_s',
                                       'first_visible_s','footprint_overlap_s','marking_s','arrival_s',
                                       'reaction_s','settled_later_min_center_m','behavior_pass')}
    assert all(len(r)==12 for r in groups.values())
    return groups


def main(folder):
    folder.mkdir(exist_ok=True)
    _,walls=reconstruct()
    source,robot,stages,_=baseline()
    previous=previous_candidates(stages)
    raw=json.loads((DEMO/'phase4b_evidence/recorded_paths.json').read_text())
    paths=transform_paths({'7':raw['7']})['7']
    goals=json.loads((DEMO/'phase4a1_evidence/geometry/geometry.json').read_text())['connectivity']['goals']
    grid,wall,column,gap,crosses,path_gap,ok=geometry_candidates(walls,paths)
    with (folder/'endpoint-geometry.csv').open('w') as file:
        writer=csv.writer(file)
        writer.writerow(['x','y','wall_clearance_m','cylinder_clearance_m','surface_gap_7_8_m',
                         'connector_crossed_by_initial_plan','endpoint_path_distance_m','eligible'])
        writer.writerows([*xy_key(p),w,c,g,int(h),d,int(o)] for p,w,c,g,h,d,o in zip(grid,wall,column,gap,crosses,path_gap,ok))
    # Keep the original proposal if it passes. On failure, sample alternatives
    # including best-ranked endpoints and directional diversity around column 8.
    records={}
    choices=[WANTED]
    for i in np.argsort(-(np.minimum(wall,column)-.50*path_gap)):
        p=grid[i]
        if ok[i] and all(np.linalg.norm(p-q)>=.045 for q in choices):
            choices.append(p)
        if len(choices)>=14:
            break
    with (folder/'column7-timing.csv').open('w') as f:
        writer=None
        for candidate in choices:
            key=str(xy_key(candidate))
            i=int(np.argmin(np.linalg.norm(grid-candidate,axis=1)))
            conn=connectivity(walls,goals,candidate)
            if not ok[i] or any(x['unreachable'] for x in conn['scenarios'].values()):
                records[key]=dict(passes=False,connectivity=conn,geometry_eligible=bool(ok[i]))
                continue
            request,cases,info=screen7(candidate,source,robot,stages,paths[0],walls,paths)
            safe=np.logical_and.reduce([r['full_pass'] for r in cases.values()])
            dynamic=np.logical_and.reduce([r['dynamic_pass'] for r in cases.values()])
            combined_sep=np.ones(len(request),dtype=bool)
            col4=previous[('4',.10,128.356)]
            for (rate,lag),row in cases.items():
                latest_4=max(value['settle_s'] for (r,_),value in col4.items() if r==rate)
                combined_sep &= row['actual_start_s']>=latest_4+.05
            safe &= combined_sep
            dynamic &= combined_sep
            eligible=np.flatnonzero(dynamic if np.any(dynamic) else safe)
            best=None
            if len(eligible):
                reserves=np.min(np.asarray([case['planning_margin_m'] for case in cases.values()]),axis=0)
                best=serialize_candidate(request,cases,int(eligible[np.argmax(reserves[eligible])]))
            records[key]=dict(passes=bool(np.any(safe)),connectivity=conn,geometry_eligible=True,
                              independent_windows=list_windows(request,safe),post_plan_windows=list_windows(request,dynamic),
                              selected_times=best,**info)
            for (rate,lag),case in cases.items():
                for j,nominal in enumerate(request):
                    row=dict(x=float(candidate[0]),y=float(candidate[1]),speed_mps=.08,
                             nominal_request_sim_s=nominal,rate=rate,lag_s=lag,
                             **{name:scalar(value[j]) for name,value in case.items()})
                    if writer is None:
                        writer=csv.DictWriter(f,fieldnames=list(row))
                        writer.writeheader()
                    writer.writerow(row)
            print(key,records[key]['independent_windows'],records[key]['post_plan_windows'],flush=True)
            if key==str(xy_key(WANTED)) and np.any(dynamic):
                break
    choice=next((key for key,value in records.items() if value['passes'] and value['post_plan_windows']),None)
    if choice is None:
        choice=next((key for key,value in records.items() if value['passes']),None)
    summary=dict(candidate_count=int(len(grid)),eligible_endpoint_count=int(sum(ok)),selected=choice,
                 preferred_endpoint=str(xy_key(WANTED)), timing=records,
                 earlier_movements={str(key):{f'{rate}/{lag}':v for (rate,lag),v in values.items()}
                                   for key,values in previous.items()})
    (folder/'redesign.json').write_text(json.dumps(summary,indent=2)+'\n')


if __name__=='__main__':
    main(Path(sys.argv[1]))
