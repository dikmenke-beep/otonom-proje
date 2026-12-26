"""Offline velocity and schedule optimization. No simulator or command interface."""
import csv
import gzip
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
DEMO = HERE.parent
sys.path.insert(0, str(DEMO / 'phase4c1'))
from search import (SENSOR, MAP, PLAN, STATIC, RADIUS, baseline, profiles, warp, interpolate,
                    transform_paths, reconstruct, clearance, point_segment, polyline, visible,
                    window_rows)

SPEEDS = np.arange(5,26)/100
RATES = (.8,1.,1.2)
LAGS = (0.,.10,.25,.50)
REQUEST_DT = .10
TRACE_DT = .05
ACCEL = .20
ROBOT_CAP = .10
ROBOT_BRAKE = .50
REFERENCE = .08
PLANNER = SENSOR+MAP+PLAN
ACTIONS = ('3','4','4_return','7')


def braking(v, lag):
    # Charge at least the original 100 ms supervisory allowance. The same
    # delay used for trigger latency is also stress-tested as stop latency.
    delay=max(.10,lag)
    brake=v*v/(2*ACCEL)
    robot_brake=ROBOT_CAP**2/(2*ROBOT_BRAKE)
    floor=.25+RADIUS+.05+.006
    return dict(cruise_mps=float(v), command_delay_s=lag, stopping_latency_s=delay,
                acceleration_distance_m=brake, braking_distance_m=brake, braking_time_s=v/ACCEL,
                obstacle_stop_m=v*delay+brake, robot_approach_during_latency_m=ROBOT_CAP*delay,
                robot_approach_until_obstacle_stops_m=ROBOT_CAP*(delay+v/ACCEL),
                robot_stop_with_validated_brake_assumption_m=ROBOT_CAP*delay+robot_brake,
                threshold_m=max(.50,floor+(v+ROBOT_CAP)*delay+brake+robot_brake),
                no_robot_brake_stop_envelope_m=max(.50,floor+(v+ROBOT_CAP)*delay+brake+ROBOT_CAP*v/ACCEL))


def profile(distance, cruise):
    dt=.001
    x=0.
    u=0.
    settle=None
    output=[(0.,0.,0.)]
    for index in range(1,100000):
        remaining=max(0.,distance-x)
        u=min(cruise,u+ACCEL*dt,np.sqrt(2*ACCEL*remaining),remaining/dt)
        x+=u*dt
        output.append((index*dt,x,u))
        if distance-x<=.0005 and u<=.001:
            if settle is None:
                settle=index
            if index-settle>=150:
                return np.asarray(output)
        else:
            settle=None
    raise RuntimeError('Profile did not settle')


def first_true(matrix, t):
    found=np.any(matrix,axis=1)
    return np.where(found,t[np.arange(len(t)),np.argmax(matrix,axis=1)],np.nan)


def list_windows(grid, mask):
    selected=grid[mask]
    if not len(selected):
        return []
    return [[float(part[0]),float(part[-1])]
            for part in np.split(selected,np.flatnonzero(np.diff(selected)>REQUEST_DT+.001)+1)]


def visible_lut(robot, positions, walls, blockers):
    return visible(robot[:,None,:]+np.zeros_like(positions)[None,:,:],
                   positions[None,:,:]+np.zeros_like(robot)[:,None,:],walls,blockers)


def context(action, stages, stamps, values, plan, walls, blockers, initial, target, rate):
    begin_goal={'3':'2','4':'5','4_return':'6','7':'6'}[action]
    end_goal={'3':'3','4':'5','4_return':'7','7':'7'}[action]
    # Anchor return and closure variations at the same stage boundary.
    start=min(stages[begin_goal,'begin'],stages['5','end']) if action in ('4_return','7') else stages[begin_goal,'begin']
    end=stages[end_goal,'end']
    a=stamps[(stamps>=start-.6)&(stamps<=end+.6)]
    sim,route=warp(end+.6,stamps,values,rate,start-.6)
    frame_time=lambda t: np.interp(t,a,sim)
    path=plan['path']
    stage_plan=stages[{'3':'3','4':'5','4_return':'5','7':'7'}[action],'begin']
    # 100 ms receipt allowance supplements source timestamps.
    ready=float(frame_time(max(stage_plan,plan['sim_s']))+.10)
    regular=np.arange(sim[0],sim[-1]+TRACE_DT,TRACE_DT)
    robot=interpolate(regular,sim,route)
    progress,arc=polyline(robot,path)
    progress=np.maximum.accumulate(np.where(regular>=ready,progress,0))
    looks=np.linspace(initial,target,151)
    matrix=visible_lut(robot,looks,walls,blockers) if action!='4_return' else None
    return dict(frame_time=frame_time, sim=sim, route=route,ready=ready, end=frame_time(end),
                regular=regular,progress=progress,arc=arc,visible=matrix, path=path)


def evaluate(action, v, lag, requests, ctx, trajectory, initial, target, home, mode):
    started=ctx['frame_time'](requests)+lag
    duration=trajectory[-1,0]
    horizon=duration+PLANNER+.15
    elapsed=np.unique(np.r_[np.arange(0,horizon,TRACE_DT),duration])
    fraction=np.interp(elapsed,trajectory[:,0],trajectory[:,1])/trajectory[-1,1]
    obstacle=initial+fraction[:,None]*(target-initial)
    time=started[:,None]+elapsed
    robot=interpolate(time,ctx['sim'],ctx['route'])
    separation=np.linalg.norm(robot-obstacle,axis=-1)
    min_distance=separation[:,elapsed<=duration].min(axis=1)
    start_sweep=point_segment(robot[:,0],initial,target)
    stop_budget=braking(v,lag)
    threshold=stop_budget['no_robot_brake_stop_envelope_m']
    safe=(np.minimum(start_sweep,min_distance)>=threshold)&(started+duration<=ctx['end'])
    n=len(requests)
    empty=np.full(n,np.nan)
    data=dict(actual_start_s=started, settle_s=started+duration, min_center_m=min_distance,
              min_surface_m=min_distance-.30,start_sweep_m=start_sweep,
              motion_safety_pass=safe, required_center_m=np.full(n,threshold),
              planning_margin_m=np.minimum(start_sweep,min_distance)-threshold,
              brake_assumption_pass=(np.minimum(start_sweep,min_distance)>=stop_budget['threshold_m'])&(started+duration<=ctx['end']),
              plan_s=np.full(n,ctx['ready']),
              first_visible_s=empty, footprint_overlap_s=empty, disk_overlap_s=empty, marking_s=empty,
              replan_opportunity_s=empty, arrival_s=empty, passage_s=empty, reaction_s=empty, closure_s=empty,
              dynamic_after_plan=np.zeros(n,bool), behavior_pass=safe.copy(), settled_later_min_center_m=empty)
    if action=='4_return':
        return data
    path=ctx['path']
    gap=point_segment(obstacle[:,None,:],path[:-1],path[1:])
    arc=ctx['arc'][1:]
    disk_front=np.max(np.where(gap<=RADIUS,arc,-np.inf),axis=1)
    body_front=np.max(np.where(gap<=.30,arc,-np.inf),axis=1)
    closure=np.linalg.norm(obstacle-home,axis=1)-.30<.30 if action=='7' else np.ones(len(elapsed),bool)
    active_cross= np.flatnonzero((disk_front>-np.inf)&(elapsed<=duration))
    regular=ctx['regular']
    indices=np.clip(np.rint((time-regular[0])/TRACE_DT).astype(int),0,len(regular)-1)
    sight=ctx['visible'][indices,np.rint(fraction*150).astype(int).clip(0,150)]
    progress=ctx['progress'][indices]
    after_plan=time>=ctx['ready']
    ahead=body_front>progress+.025
    obstruct=ahead&after_plan
    if action=='7':
        obstruct &= closure[None,:]
    disk=(disk_front>progress+.025)&after_plan
    raw_body=body_front>-np.inf
    avail_idx=np.clip(np.searchsorted(elapsed,ctx['ready']-started,side='left'),0,len(elapsed)-1)
    newly_blocked=~((started<=ctx['ready'])&raw_body[avail_idx])
    lead_ok=np.zeros(n,bool)
    first_obstruction=first_true(obstruct,time)
    disk_time=first_true(disk,time)
    first_visible=first_true(sight,time)
    first_mark=empty.copy()
    first_replan=empty.copy()
    arrival=empty.copy()
    later=empty.copy()
    q_time=first_true(np.broadcast_to(closure,time.shape),time) if action=='7' else empty.copy()
    region_idx=int(active_cross[len(active_cross)//2]) if action=='3' and len(active_cross) else int(
        np.flatnonzero(closure)[0]) if action=='7' and np.any(closure) else len(obstacle)-1
    region=obstacle[region_idx]
    around=np.linalg.norm(ctx['route']-region,axis=1)<=threshold
    hit=np.flatnonzero(around&(ctx['sim']>=ctx['ready']))
    if len(hit):
        arrival[:]=ctx['sim'][hit[0]]
    region_arc=polyline(region[None,:],path)[0][0]
    passed=np.flatnonzero((regular>=ctx['ready'])&(ctx['progress']>=region_arc))
    passage=np.full(n,regular[passed[0]] if len(passed) else np.nan)
    around_target=np.linalg.norm(ctx['route']-target,axis=1)
    suffix=np.minimum.accumulate(around_target[::-1])[::-1]
    later=suffix[np.searchsorted(ctx['sim'],started+duration).clip(0,len(suffix)-1)]
    # Visibility plus clearance and continuous occupation over a full
    # observation, costmap and planning cycle, before baseline passage.
    for j in range(len(elapsed)):
        end=np.searchsorted(elapsed,elapsed[j]+PLANNER-1e-9)
        if end>=len(elapsed):
            break
        ok=(~lead_ok)&(separation[:,j:end+1].min(axis=1)>=threshold)&sight[:,j]&np.all(obstruct[:,j:end+1],axis=1)
        first_mark[ok]=time[ok,j]+SENSOR+MAP
        first_replan[ok]=time[ok,j]+PLANNER
        lead_ok |= ok
    dynamic=np.isfinite(first_replan)&newly_blocked
    if action=='3':
        # Geometry already validates a complete crossing of the recorded route.
        # Earlier crossing is allowed as a distinct, visible interaction,
        # without attributing a replan to it. Require observation around crossing.
        seen_cross=np.any(sight[:,active_cross],axis=1) if len(active_cross) else np.zeros(n,bool)
        first_cross_time=started+(elapsed[active_cross[0]] if len(active_cross) else np.inf)
        before=np.isnan(arrival)|(first_cross_time+SENSOR<arrival)
        behavior=safe&seen_cross&before
        dynamic &= np.isfinite(disk_time)&(disk_time<=started+duration)
    elif action=='4':
        behavior=safe&dynamic&(body_front[-1]>-np.inf)
    else:
        # Passage closure before baseline entry into the affected region is
        # mandatory, even when the earliest plan already reflects closure.
        before=np.isfinite(passage)&(q_time<passage)
        sees_closure=np.any(sight&closure[None,:],axis=1)
        behavior=safe&before&sees_closure
    if action=='4':
        behavior &= started>=ctx['ready']-1e-7
    data.update(first_visible_s=first_visible,footprint_overlap_s=first_obstruction,disk_overlap_s=disk_time,
                marking_s=first_mark,replan_opportunity_s=first_replan,arrival_s=arrival,passage_s=passage,
                reaction_s=arrival-first_mark,closure_s=q_time,dynamic_after_plan=dynamic,
                behavior_pass=behavior,settled_later_min_center_m=later)
    return data


def scenarios(output):
    stamps,values,stages,results=baseline()
    for goal in ('2','5','6'):
        assert results[goal]==(4,0)
    evidence=json.loads((DEMO/'phase4b_evidence/recorded_paths.json').read_text())
    plans={n:paths[0] for n,paths in transform_paths(evidence).items()}
    config=json.loads((DEMO/'obstacle_config.json').read_text())['columns']
    accepted=profiles()
    _,walls=reconstruct()
    endpoints={}
    bounds={}
    B=lambda n:stages[(str(n),'begin')]
    E=lambda n:stages[(str(n),'end')]
    requests={'3':(B(2),E(3)),'4':(max(B(5),plans['4']['sim_s'])+.10,E(5)),
              '4_return':(E(5),E(7)),'7':(B(6),E(7))}
    allrows={}
    details={}
    for action in ACTIONS:
        n=action[0]
        returning=action=='4_return'
        first,last=requests[action]
        requests_grid=np.unique(np.r_[np.round(np.arange(first,last,REQUEST_DT),5),
                                     E(2) if action=='3' else E(6) if action=='7' else first])
        initial,target=map(np.asarray,(config[n]['start'],config[n]['end']))
        if returning:
            initial,target=target,initial
        endpoints[action]=(initial,target)
        distance=np.linalg.norm(target-initial)
        others=list(STATIC)+[config[other]['end'] if other=='3' and n!='3' else config[other]['start']
                             for other in config if other!=n]
        wall={name:float(clearance(initial,target,shape)-RADIUS) for name,shape in walls.items()}
        cylinder=float(min(point_segment(np.asarray(others),initial,target))-2*RADIUS)
        bounds[action]={'walls_m':wall,'other_cylinders_minimum_m':cylinder}
        contexts={rate:context(action,stages,stamps,values,plans[n],walls,others,initial,target,rate) for rate in RATES}
        allrows[action]={}
        details[action]={}
        for speed in SPEEDS:
            model=profile(distance,speed)
            # The reference uses the measured bounds/profile. All alternative
            # speeds are discrete model predictions, including servo settling.
            if round(float(speed),2)==REFERENCE:
                measured=accepted[n]['return' if returning else 'outbound']
                fraction=(measured[1]-initial)@(target-initial)/distance
                modeled=np.asarray([measured[0],np.clip(fraction,0,distance),np.zeros(len(fraction))]).T
            else:
                modeled=model
            cases={(rate,lag):evaluate(action,speed,lag,requests_grid,ctx,modeled,initial,target,
                                        np.asarray(config['4']['start']),None)
                   for rate,ctx in contexts.items() for lag in LAGS}
            speed=round(float(speed),2)
            allrows[action][speed]=(requests_grid,cases)
            details[action][speed]={'distance_m':float(distance),'settle_s':float(modeled[-1,0]),
                                    'modeled_settle_s':float(model[-1,0]),
                                    'peak_modeled_speed_mps':float(max(model[:,2])),
                                    'accel_and_brake':{str(lag):braking(speed,lag) for lag in LAGS},
                                    'requires_test_sdf_speed_limit_change':speed>.10}
        print(action,'evaluated',len(requests_grid),'request times at all 21 speeds',flush=True)
    return allrows,details,bounds


def summarize(rows):
    windows={}
    for action, variants in rows.items():
        windows[action]={}
        for v,(grid,cases) in variants.items():
            entry={}
            for maximum in (0.,.10,.25,.50):
                samples=[r for (rate,lag),r in cases.items() if lag<=maximum]
                safe=np.logical_and.reduce([r['motion_safety_pass'] for r in samples])
                behavior=np.logical_and.reduce([r['behavior_pass'] for r in samples])
                dynamic=behavior&np.logical_and.reduce([r['dynamic_after_plan'] for r in samples])
                entry[str(maximum)]=dict(safe=list_windows(grid,safe),behavior=list_windows(grid,behavior),
                                         dynamic=list_windows(grid,dynamic),
                                         safe_count=int(safe.sum()),behavior_count=int(behavior.sum()))
            windows[action][v]=entry
    return windows


def complete(rows):
    tiers={}
    for scope,rates,maximum in [('nominal',(1.,),0.),('varied_0ms',RATES,0.),
                                ('varied_100ms',RATES,.1),('varied_250ms',RATES,.25),
                                ('varied_500ms',RATES,.5)]:
        keys=[(rate,lag) for rate in rates for lag in LAGS if lag<=maximum]
        options={}
        for action, variants in rows.items():
            options[action]=[]
            for v,(grid,cases) in variants.items():
                sample=[cases[key] for key in keys]
                ok=np.logical_and.reduce([r['behavior_pass'] for r in sample])
                for i in np.flatnonzero(ok):
                    options[action].append(dict(v=v,i=int(i),request=float(grid[i]),cases=cases,
                        margin=float(min(r['planning_margin_m'][i] for r in sample)),
                        dynamic=bool(all(r['dynamic_after_plan'][i] for r in sample))))
        # The windows of the first two outbound movements are separated by
        # mission stages. Still check completion before the next dispatch,
        # including independent command delays at each shared timing variant.
        def allows(a,b):
            for rate in rates:
                ends=[a['cases'][key]['settle_s'][a['i']] for key in keys if key[0]==rate]
                starts=[b['cases'][key]['actual_start_s'][b['i']] for key in keys if key[0]==rate]
                if max(ends)+TRACE_DT>min(starts):
                    return False
            return True
        def rank(x):
            return (x['margin'], x['dynamic'], -abs(x['v']-.08), -x['v'])
        # Enumerate admissible pairs and use their non-dominated margins to
        # pick a complete chain, without expanding the Cartesian product.
        early_count=0
        front=[]
        for o in options['4']:
            threes=[x for x in options['3'] if allows(x,o)]
            if threes:
                early_count+=len(threes)
                leader=max(threes,key=rank)
                front.append((leader,o,len(threes)))
        paired_count=0
        back=[]
        for r in options['4_return']:
            sevens=[x for x in options['7'] if allows(r,x)]
            if sevens:
                paired_count+=len(sevens)
                leader=max(sevens,key=rank)
                back.append((r,leader,len(sevens)))
        count=0
        best=None
        score=None
        balanced=None
        balanced_score=None
        for x,o,early_choices in front:
            for r,s,late_choices in back:
                if not allows(o,r):
                    continue
                four=(x,o,r,s)
                count+=early_choices*late_choices
                metric=(min(k['margin'] for k in four),x['dynamic']+s['dynamic'],
                        -sum(abs(k['v']-.08) for k in four))
                if score is None or metric>score:
                    score,best=metric,four
                alternative=(-sum(abs(k['v']-.08)>1e-9 for k in four),
                             -sum(abs(k['v']-.08) for k in four), metric[0])
                if balanced_score is None or alternative>balanced_score:
                    balanced_score,balanced=alternative,four
        def report(chain):
            if chain is None:
                return None
            return {action:dict(speed_mps=x['v'],request_nominal_s=x['request'],
                worst_clearance_above_envelope_m=x['margin'],dynamic_after_plan_all=x['dynamic'],
                cases={f'{k[0]}/{k[1]}':{name:scalar(value[x['i']]) for name,value in x['cases'][k].items()}
                       for k in keys}) for action,x in zip(ACTIONS,chain)}
        tiers[scope]=dict(options={k:len(v) for k,v in options.items()},
            earliest_pair_count=early_count,return_seven_pair_count=paired_count,
            complete_count=count,best_safety=report(best),lower_deviation_witness=report(balanced))
        print(scope, tiers[scope]['options'], 'return/seven pairs',paired_count,'complete',count,flush=True)
    return tiers


def scalar(x):
    if np.issubdtype(type(x),np.bool_):
        return bool(x)
    return float(x) if np.isfinite(x) else None


def main(directory):
    directory.mkdir(exist_ok=True)
    rows,detail,geometry=scenarios(directory)
    (directory/'profiles.json').write_text(json.dumps({'profiles':detail,'geometry':geometry},indent=2)+'\n')
    summary=summarize(rows)
    (directory/'velocity-windows.json').write_text(json.dumps(summary,indent=2)+'\n')
    with gzip.open(directory/'candidates.csv.gz','wt') as f:
        writer=None
        for action,speeds in rows.items():
            for speed,(grid,cases) in speeds.items():
                for (rate,lag),measure in cases.items():
                    for i,request in enumerate(grid):
                        row=dict(action=action,speed_mps=speed,request_nominal_s=request,rate=rate,latency_s=lag,
                                 **{key:scalar(value[i]) for key,value in measure.items()})
                        if writer is None:
                            writer=csv.DictWriter(f,fieldnames=list(row))
                            writer.writeheader()
                        writer.writerow(row)
    (directory/'combined.json').write_text(json.dumps(complete(rows),indent=2)+'\n')


if __name__=='__main__':
    main(Path(sys.argv[1]))
