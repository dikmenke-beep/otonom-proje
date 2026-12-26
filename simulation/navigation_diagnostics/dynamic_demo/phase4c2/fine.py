"""Refine the nominal bottleneck at 5 mm/s velocity and 20 ms request resolution."""
import json
import sys
from pathlib import Path
import numpy as np

from optimize import (DEMO, STATIC, TRACE_DT, baseline, profiles, transform_paths, reconstruct,
                      context, evaluate, profile)


def main(output):
    stamps, robot, stages, _=baseline()
    refs=json.loads((DEMO/'phase4b_evidence/recorded_paths.json').read_text())
    plan=transform_paths({'7':refs['7']})['7'][0]
    config=json.loads((DEMO/'obstacle_config.json').read_text())['columns']
    measured=profiles()
    _,walls=reconstruct()
    result={}
    for key in ('4_return','7'):
        n=key[0]
        start,new=map(np.asarray,(config[n]['start'],config[n]['end']))
        if key=='4_return':
            start,new=new,start
        blockers=list(STATIC)+[row['end'] if other=='3' else row['start']
                               for other,row in config.items() if other!=n]
        distance=np.linalg.norm(new-start)
        ctx=context(key,stages,stamps,robot,plan,walls,blockers,start,new,1.)
        begin=stages[('5','end')]
        end=stages[('7','end')]
        grid=np.arange(begin,end,.02)
        extrema=[]
        for v in np.arange(10,51)/200:
            trajectory=profile(distance,v)
            if abs(v-.08)<1e-10:
                t,p=measured[n]['return' if n=='4' else 'outbound']
                x=np.clip((p-start)@(new-start)/distance,0,distance)
                trajectory=np.array([t,x,np.zeros(len(t))]).T
            row=evaluate(key,v,0.,grid,ctx,trajectory,start,new,np.asarray(config['4']['start']),None)
            valid=np.flatnonzero(row['behavior_pass'])
            if len(valid):
                i=valid[0] if key=='4_return' else valid[-1]
                extrema.append(dict(v=float(v),request_s=float(grid[i]),settle_s=float(row['settle_s'][i]),
                                    min_center_m=float(row['min_center_m'][i]),required_center_m=float(row['required_center_m'][i])))
        best=(min(extrema,key=lambda x:x['settle_s']) if key=='4_return' else max(extrema,key=lambda x:x['request_s']))
        result[key]={'by_speed':extrema,'best':best}
    result['slack_s']=result['7']['best']['request_s']-result['4_return']['best']['settle_s']-TRACE_DT
    output.write_text(json.dumps(result,indent=2)+'\n')
    print('nominal fine-grid interlock slack:',result['slack_s'],flush=True)


if __name__=='__main__':
    main(Path(sys.argv[1]))
