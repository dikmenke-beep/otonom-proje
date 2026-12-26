"""Recheck closest rejected schedules with 1 ms clearance and successive G5 replans."""
import csv
import json
from pathlib import Path
import sys

import numpy as np
from optimize import DEMO, ACTIONS, RATES, LAGS, baseline, profiles, context, profile, braking
from search import transform_paths, warp, interpolate, point_segment, polyline, RADIUS, MARGIN


def main(folder):
    diagnostic=json.loads((folder/'interlock-diagnostic.json').read_text())
    archived=json.loads((DEMO/'phase4b_evidence/recorded_paths.json').read_text())
    recorded=transform_paths(archived)
    config=json.loads((DEMO/'obstacle_config.json').read_text())['columns']
    source_t,robot,stages,_=baseline()
    measured=profiles()
    native=lambda rate,lo,hi:warp(hi,source_t,robot,rate,lo)
    summaries={}
    with (folder/'witness-traces.csv').open('w') as trace:
        writer=csv.writer(trace)
        writer.writerow(['scope','action','rate','command_lag_s','sim_s',
                         'robot_x','robot_y','column_x','column_y','center_m'])
        for scope, variants in diagnostic.items():
            tier=variants['full_envelope']
            if tier['closest'] is None:
                continue
            witness={'3':tier['column_3_individual'],'4':tier['column_4_outbound_individual'],
                     '4_return':tier['closest']['column_4_return'],'7':tier['closest']['column_7']}
            summaries[scope]={}
            for key,move in witness.items():
                n=key[0]
                returning=key=='4_return'
                a,b=map(np.asarray,(config[n]['start'],config[n]['end']))
                if returning:
                    a,b=b,a
                speed=move['speed_mps']
                generated=profile(np.linalg.norm(b-a),speed)
                if speed==.08:
                    elapsed,xy=measured[n]['return' if returning else 'outbound']
                else:
                    elapsed=generated[:,0]
                    xy=a+(generated[:,1]/generated[-1,1])[:,None]*(b-a)
                first={'3':'2','4':'5','4_return':'6','7':'6'}[key]
                last={'3':'3','4':'5','4_return':'7','7':'7'}[key]
                lo=stages[(first,'begin')]
                if key in ('4_return','7'):
                    lo=min(lo,stages['5','end'])
                hi=stages[(last,'end')]+.6
                lo-=.6
                data=[]
                for scenario,row in move['cases'].items():
                    rate,lag=map(float,scenario.split('/'))
                    time,route=native(rate,lo,hi)
                    stamps=row['start']+elapsed
                    center=interpolate(stamps,time,route)
                    sep=np.linalg.norm(center-xy,axis=1)
                    limit=row['need']
                    resolution_bound=max(0.,(speed+.10)*.025-.006)
                    for j in range(0,len(stamps),50):
                        writer.writerow([scope,key,rate,lag,stamps[j],*center[j],*xy[j],sep[j]])
                    summary=dict(rate=rate,lag_s=lag,min_center_m=float(min(sep)),
                                 min_surface_m=float(min(sep)-.30),required_center_m=limit,
                                 dense_margin_m=float(min(min(sep),row['sweep'])-limit-resolution_bound))
                    if key=='4':
                        unwarped=source_t[(source_t>=lo)&(source_t<=hi)]
                        available=np.interp([p['sim_s'] for p in recorded[n]],unwarped,time)+.10
                        obs_times=np.arange(row['start'], min(row['start']+16.,time[-1]),.05)
                        obstacles=interpolate(obs_times-row['start'],elapsed,xy)
                        centers=interpolate(obs_times,time,route)
                        indices=np.searchsorted(available,obs_times,side='right')-1
                        ahead=[]
                        for i,(k,t) in enumerate(zip(indices,obs_times)):
                            if k<0:
                                ahead.append(False)
                                continue
                            path=recorded[n][k]['path']
                            progress,arc=polyline(centers[i:i+1],path)
                            d=point_segment(obstacles[i],path[:-1],path[1:])
                            ahead.append(bool(np.any((arc[1:]>progress[0]+.025)&(d<=.30))))
                        hits=np.flatnonzero(ahead)
                        summary.update(active_plan_first_footprint_s=float(obs_times[hits[0]]) if len(hits) else None,
                                       active_plan_overlap_count=len(set(indices[hits])),
                                       starts_after_conservative_plan_receipt=bool(row['start']>=available[0]-1e-6))
                    data.append(summary)
                summaries[scope][key]=data
    (folder/'dense-recheck.json').write_text(json.dumps(summaries,indent=2)+'\n')


if __name__=='__main__':
    main(Path(sys.argv[1]))
