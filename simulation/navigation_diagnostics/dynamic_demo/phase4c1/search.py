"""Offline schedule screen with unchanged approved motion profiles."""
import csv
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
DEMO = HERE.parent
sys.path.insert(0, str(DEMO/'phase4c'))
from timing import baseline, profiles, transform_paths, interpolate, warp, window_rows
from geometry import reconstruct, clearance, point_segment

MARGIN = .50
BODY_DIAMETER = .30
RADIUS = .15
DT = .05
LAGS = (0., .10, .25, .50)
RATES = (.8, 1., 1.2)
SENSOR = .20
MAP = .50
PLAN = 1.00
STATIC = np.array([(-1.1,-1.1),(-1.1,0),(0,-1.1),(0,0),(1.1,0),(1.1,1.1)])


def polyline(robot, path):
    a, b = path[:-1], path[1:]
    d = b-a
    length = np.linalg.norm(d,axis=1)
    arc = np.r_[0,np.cumsum(length)]
    fraction = np.clip(np.sum((robot[:,None,:]-a)*d,axis=-1)/np.maximum(length**2,1e-20),0,1)
    projected = a+fraction[...,None]*d
    nearest = np.argmin(np.linalg.norm(projected-robot[:,None,:],axis=-1),axis=1)
    return arc[nearest]+fraction[np.arange(len(robot)),nearest]*length[nearest], arc


def visible(robot, obstacle, walls, blockers):
    gap = np.linalg.norm(robot-obstacle,axis=-1)
    result = (gap-RADIUS<=3.40) & (gap>=.12+RADIUS)
    for geometry in walls.values():
        result &= clearance(robot,obstacle,geometry)>.035
    for center in blockers:
        result &= point_segment(center,robot,obstacle)>.185
    return result


def model(start, times, route, profile, path, plan_stamp, walls, blockers, n, home=None):
    duration=profile[0][-1]
    # Include settling plus 1.7 s, allowing a final held obstacle to be observed.
    e=np.unique(np.r_[np.arange(0,duration+1.75,DT),duration])
    o=interpolate(e,*profile)
    t=start[:,None]+e
    r=interpolate(t,times,route)
    sep=np.linalg.norm(r-o,axis=2)
    sweep=point_segment(r[:,0],o[0],o[-1])
    safe=(sep[:,e<=duration].min(axis=1)>=MARGIN)&(sweep>=MARGIN)
    info=dict(safe=safe, min_sep=sep[:,e<=duration].min(axis=1), swept_start=sweep, duration=duration)
    if path is None:
        return info
    a,b=path[:-1],path[1:]
    per_segment=point_segment(o[:,None,:],a,b)
    progress,arc=polyline(r.reshape(-1,2),path)
    progress=progress.reshape(t.shape)
    # Require some of the blocked segment to be ahead of the projected robot.
    remaining=arc[1:]>progress[...,None]+.025
    body=np.any((per_segment<=BODY_DIAMETER)[None,:,:]&remaining,axis=2)
    disk=np.any((per_segment<=RADIUS)[None,:,:]&remaining,axis=2)
    if n=='7':
        body &= (np.linalg.norm(o-home,axis=1)-2*RADIUS<.30)[None,:]
    # A pre-existing footprint obstruction at plan availability is excluded.
    raw_footprint=np.any(per_segment<=BODY_DIAMETER,axis=1)
    at_plan=np.clip(np.searchsorted(e,plan_stamp-start,side='left'),0,len(e)-1)
    preblocked=(start<=plan_stamp)&raw_footprint[at_plan]
    future=t>=plan_stamp
    affects=body&future
    potential=np.flatnonzero(np.any(affects,axis=1)&safe&~preblocked)
    detected=np.zeros(len(start),bool)
    marked=np.full(len(start),np.nan)
    first=np.full(len(start),np.nan)
    disk_first=np.full(len(start),np.nan)
    onset=np.full((len(start),2),np.nan)
    detected_pos=np.full((len(start),2),np.nan)
    for i in np.flatnonzero(np.any(disk&future,axis=1)):
        disk_first[i]=t[i,np.flatnonzero(disk[i]&future[i])[0]]
    for i in np.flatnonzero(np.any(affects,axis=1)):
        j=np.flatnonzero(affects[i])[0]
        first[i]=t[i,j]
        onset[i]=o[j]
    for i in potential:
        eligible=np.flatnonzero(affects[i])
        sight=visible(r[i,eligible],o[eligible],walls,blockers)
        for j in eligible[sight]:
            # Require sustained obstruction and distance from approach through
            # one sensor, one global-costmap and one BT replanning period.
            stop=np.searchsorted(e,e[j]+SENSOR+MAP+PLAN)
            if stop>=len(e) or not np.all(affects[i,j:stop+1]) or np.min(sep[i,j:stop+1])<MARGIN:
                continue
            marked[i]=t[i,j]+SENSOR+MAP
            detected_pos[i]=r[i,j]
            detected[i]=True
            break
    # For column 3 the actual disk must also cross after the plan is available.
    # For 4 and 7 the held cylinder must retain physical footprint obstruction.
    if n=='3':
        detected &= np.isfinite(disk_first)&(disk_first<=start+duration)
    else:
        detected &= np.any(per_segment[-1]<=BODY_DIAMETER)
    info.update(opportunity=detected, preblocked=preblocked, first=first, disk=disk_first,
                marked=marked, onset=onset, observer=detected_pos)
    return info


def starts(lo,hi):
    return np.round(np.arange(lo,hi+.0001,DT),5)


def choose(grid,mask):
    idx=np.flatnonzero(mask)
    return int(idx[len(idx)//2]) if len(idx) else None


def main(output):
    ts,robot,stage,outcomes=baseline()
    assert outcomes['5']==(4,0) and outcomes['6']==(4,0) and outcomes['2']==(4,0)
    refs=json.loads((DEMO/'phase4b_evidence/recorded_paths.json').read_text())
    paths=transform_paths(refs)
    plans={n:values[0] for n,values in paths.items()}
    motion=profiles()
    _,walls=reconstruct()
    config=json.loads((DEMO/'obstacle_config.json').read_text())['columns']
    B=lambda goal:stage[(str(goal),'begin')]
    E=lambda goal:stage[(str(goal),'end')]
    grids={'3':np.unique(np.r_[starts(B(2), E(3)-motion['3']['outbound'][0][-1]), E(2), max(E(2),plans['3']['sim_s'])]),
           '4':np.unique(np.r_[starts(max(B(5),plans['4']['sim_s']),E(5)-motion['4']['outbound'][0][-1])]),
           '4_return':starts(E(5),E(7)-motion['4']['return'][0][-1]),
           '7':np.unique(np.r_[starts(B(6),E(7)-motion['7']['outbound'][0][-1]),E(6),max(E(6),plans['7']['sim_s'])])}
    out={}
    rows=[]
    all_cases={}
    for key,grid in grids.items():
        n=key[0]
        is_return=key.endswith('return')
        profile=motion[n]['return' if is_return else 'outbound']
        earliest={ '3':B(2), '4':B(5), '4_return':E(5), '7':B(6)}[key]
        latest={ '3':E(3), '4':E(5), '4_return':E(7), '7':E(7)}[key]
        others=list(STATIC)
        for other,data in config.items():
            if other!=n:
                others.append(data['end'] if other=='3' and n!='3' else data['start'])
        per=[]
        for rate in RATES:
            original=ts[(ts>=earliest-.5)&(ts<=latest+.5)]
            time,route=warp(latest+.5,ts,robot,rate,earliest-.5)
            align=lambda x:np.interp(x,original,time)
            # First plan receipt follows stage dispatch. Approximate the
            # receipt in simulation time by the later stage/header estimate.
            availability=align(max(plans[n]['sim_s'],B({'3':3,'4':5,'7':7}[n])))
            for lag in LAGS:
                start=align(grid)+lag
                result=model(start,time,route,profile,None if is_return else plans[n]['path'],
                             availability,walls,others,n,np.asarray(config['4']['start']))
                complete_in_stage = start+result['duration'] <= align(latest)
                result['safe'] &= complete_in_stage
                if not is_return:
                    result['opportunity'] &= complete_in_stage
                result['starts']=start
                result['available']=availability
                result['result']=result['safe'] if is_return else result['opportunity']
                per.append((rate,lag,result))
                for i,request in enumerate(grid):
                    fields={k: float(result[k][i]) if k in result and np.isfinite(result[k][i]) else None
                            for k in ('first','disk','marked')}
                    rows.append(dict(action=key,nominal_request_sim_s=request,rate=rate,lag_s=lag,
                        start_s=start[i],plan_s=availability,settle_s=start[i]+profile[0][-1],
                        center_m=result['min_sep'][i],surface_m=result['min_sep'][i]-.30,
                        swept_start_m=result['swept_start'][i],safe=bool(result['safe'][i]),
                        opportunity=bool(result['result'][i]),already_blocked=bool(result.get('preblocked',np.zeros(len(grid)))[i]),
                        first_obstruction_x=float(result['onset'][i,0]) if 'onset' in result and np.isfinite(result['onset'][i,0]) else None,
                        first_obstruction_y=float(result['onset'][i,1]) if 'onset' in result and np.isfinite(result['onset'][i,1]) else None,
                        **fields))
        all_cases[key]=per
        safe=np.logical_and.reduce([r['safe'] for _,_,r in per])
        good=np.logical_and.reduce([r['result'] for _,_,r in per])
        short=[r for _,lag,r in per if lag<=.25]
        out[key]=dict(candidate_count=len(grid),safe_all=window_rows(grid,safe),opportunity_all=window_rows(grid,good),
                      safe_up_to_250ms=window_rows(grid,np.logical_and.reduce([r['safe'] for r in short])),
                      opportunity_up_to_250ms=window_rows(grid,np.logical_and.reduce([r['result'] for r in short])),
                      cases={f'{rate}/{lag}':dict(safe=window_rows(grid,res['safe']),opportunity=window_rows(grid,res['result']))
                             for rate,lag,res in per})
    ret,seven=grids['4_return'],grids['7']
    out['interlock']={}
    for bound in (.25,.50):
        feasible=np.ones((len(ret),len(seven)),bool)
        safe_pairs=feasible.copy()
        for rate,rlag,r in all_cases['4_return']:
            for srate,slag,s in all_cases['7']:
                if rate!=srate or max(rlag,slag)>bound:
                    continue
                order=r['starts'][:,None]+r['duration']+DT<=s['starts'][None,:]
                safe_pairs &= order&r['safe'][:,None]&s['safe'][None,:]
                feasible &= order&r['safe'][:,None]&s['result'][None,:]
        out['interlock'][str(bound)]=dict(safe_pair_count=int(safe_pairs.sum()),credible_pair_count=int(feasible.sum()),
            return_eligible=window_rows(ret,np.any(feasible,axis=1)),seven_eligible=window_rows(seven,np.any(feasible,axis=0)),
            safe_return_eligible=window_rows(ret,np.any(safe_pairs,axis=1)),safe_seven_eligible=window_rows(seven,np.any(safe_pairs,axis=0)))
    output.mkdir(exist_ok=True)
    with (output/'candidate-schedules.csv').open('w') as file:
        writer=csv.DictWriter(file,fieldnames=list(rows[0]))
        writer.writeheader()
        for row in rows: writer.writerow(row)
    (output/'windows.json').write_text(json.dumps(out,indent=2)+'\n')
    for k,v in out.items(): print(k, {key:value for key,value in v.items() if key!='cases'})


if __name__=='__main__':
    main(Path(sys.argv[1]))
