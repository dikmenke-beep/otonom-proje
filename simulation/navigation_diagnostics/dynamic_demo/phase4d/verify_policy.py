"""Pure fixture checks for the prepared environment policy and evidence logic."""
from dataclasses import replace
import json
from pathlib import Path
import sys
from live_trigger import Snapshot, Trigger
from live_evidence import PathRecord, assess


def check():
    ranges={2:((-2,-.5),(0,-1.9)),5:((1.65,1.1),(.57,1.68),(0,1.9)),
            7:((-.46,1.68),(-.9,.62),(-1.3,.48),(-1.65,.55))}
    pose={2:(-1.5,-1.6),5:(1.7,1.1),7:(-.46,1.68)}
    def sample(stage,sim,states):
        path=ranges[stage]
        return Snapshot(sim,True,False,stage,f'goal-{stage}',f'goal-{stage-1}',stage-1,'SUCCEEDED',0,
                        .02,True,pose[stage],sim-.02,0.,f'goal-{stage}',sim-.01,sim-.10,path[-1],path,states)
    all_wait={3:'WAITING',4:'WAITING',7:'WAITING'}
    s=sample(2,1.,all_wait)
    results={}
    bad={'stale_pose':dict(robot_stamp_s=.5),'invalid_frame':dict(frame_verified=False),
         'paused':dict(paused=True),'missing_clock':dict(clock_fresh=False),
         'wrong_plan':dict(plan_uuid='unrelated'),'failed_predecessor':dict(predecessor_status='ABORTED'),
         'late_column3':dict(stage_progress_m=.2),'unsafe_position':dict(robot_xy=(1.1,-1.1)),
         'physical_failure':dict(states={**all_wait,4:'FAILURE'}),
         'active_safety_hold':dict(states={**all_wait,4:'HELD'})}
    for name,update in bad.items():
        results[name]=Trigger().decide(replace(s,**update))[0] is None
    t=Trigger()
    results['3_outbound']=t.decide(s)[0]==(1,3,'outbound')
    results['outstanding_blocks_duplicate']=t.decide(s)[0] is None
    t.acknowledge(1,'accepted')
    results['accepted_blocks_duplicate']=t.decide(s)[0] is None
    s4=sample(5,2.,{**all_wait,3:'SUCCESS'})
    results['4_outbound']=t.decide(s4)[0]==(2,4,'outbound')
    t.acknowledge(2,'accepted')
    s7=sample(7,3.,{**all_wait,3:'SUCCESS',4:'SUCCESS'})
    results['7_outbound_with_4_parked']=t.decide(s7)[0]==(3,7,'outbound')
    results['out_of_order_clock']=t.decide(s4)[1]=='clock_regression'
    pre=PathRecord(100,'goal-7',frozenset({(1,1),(2,2)}))
    post=PathRecord(150,'goal-7',frozenset({(2,2),(3,3)}))
    results['causal_candidate']=assess(pre,110,120,130,{(1,1)},post)=='candidate_obstacle_driven_replan'
    results['ordinary_periodic_plan']=assess(pre,110,120,130,set(),post)=='no_new_obstruction_on_original_path'
    results['premature_plan']=assess(pre,110,120,160,{(1,1)},post)=='no_causal_order'
    results['path_remains_blocked']=assess(pre,110,120,130,{(2,2)},post)=='subsequent_path_still_blocked'
    return results


if __name__=='__main__':
    result=check()
    Path(sys.argv[1]).write_text(json.dumps(result,indent=2)+'\n')
    print(result)
    raise SystemExit(not all(result.values()))
