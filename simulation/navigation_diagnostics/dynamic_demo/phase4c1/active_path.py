"""Check column 4 against the causal sequence of baseline replans."""
import csv
import json
import sys
from pathlib import Path
import numpy as np
from search import DEMO, RATES, DT, BODY_DIAMETER, RADIUS, MARGIN, baseline, profiles, transform_paths, interpolate, warp, polyline, point_segment


def check(directory):
    ts,robot,stages,_=baseline()
    lo=stages['5','begin']-.5
    hi=stages['5','end']+.5
    native=ts[(ts>=lo)&(ts<=hi)]
    refs=json.loads((DEMO/'phase4b_evidence/recorded_paths.json').read_text())
    plans=transform_paths({'4':refs['4']})['4']
    motion=profiles()['4']['outbound']
    events=[]
    for rate in RATES:
        ticks,positions=warp(hi,ts,robot,rate,lo)
        # Use a conservative additional receipt allowance rather than make
        # each recorded path available at its source timestamp.
        available=np.interp([p['sim_s'] for p in plans],native,ticks)+.10
        for latency in (0.,.25,.50):
            start=available[0]+latency
            stamps=np.arange(start, min(ticks[-1],start+16),DT)
            robot_at=interpolate(stamps,ticks,positions)
            obstacle=interpolate(stamps-start,*motion)
            reached=obstacle[-1]
            indices=np.searchsorted(available,stamps,side='right')-1
            body=[]
            disk=[]
            for j,i in enumerate(indices):
                path=plans[i]['path']
                progress,arc=polyline(robot_at[j:j+1],path)
                distance=point_segment(obstacle[j],path[:-1],path[1:])
                ahead=arc[1:]>progress[0]+.025
                body.append(bool(np.any(ahead&(distance<=BODY_DIAMETER))))
                disk.append(bool(np.any(ahead&(distance<=RADIUS))))
            sep=np.linalg.norm(robot_at-obstacle,axis=1)
            def first(mask):
                return float(stamps[np.flatnonzero(mask)[0]]) if np.any(mask) else None
            dt_end=start+motion[0][-1]
            footprint=first(body)
            row=dict(rate=rate,command_lag_s=latency,plan_receipt_allowance_s=.10,initial_plan_s=available[0],
                     trigger_s=start,settle_s=dt_end,min_center_m=float(np.min(sep[stamps<=dt_end])),
                     motion_safe=bool(np.min(sep[stamps<=dt_end])>=MARGIN),
                     first_remaining_path_footprint_s=footprint,first_remaining_path_disk_s=first(disk),
                     distinct_baseline_plans_overlapped=len(set(indices[np.asarray(body)])),
                     no_initial_footprint_overlap=not body[0])
            events.append(row)
    (directory/'column4-active-plans.json').write_text(json.dumps(events,indent=2)+'\n')


if __name__=='__main__':
    check(Path(sys.argv[1]))
