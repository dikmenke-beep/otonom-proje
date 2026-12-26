"""Focused trigger window and mailbox tests, with no Gazebo launch."""
from dataclasses import replace
import json
from pathlib import Path
import sys

from adapter import PLAN_WINDOWS, Snapshot, Trigger, trigger_opportunity, Adapter
from native import mailbox_status

first=10.0
plan=Snapshot(10.8,True,False,5,'G5','G4',4,'SUCCEEDED',0,0.,True,
              (-2.,-.5),10.78,.05,'G5',10.75,first,(.5724,1.90),
              ((-2.,-.5),(.5724,1.6779),(.5724,1.90)),{3:'WAITING',4:'WAITING',7:'WAITING'})
def eligible(**changes):
    return trigger_opportunity(Trigger(),replace(plan,**changes))[0]

policy=Trigger()
from policy import PROJECTION
checks={
    'approved_window':PLAN_WINDOWS[4]==1.0 and eligible(),
    'common_tf_gap_is_projection_only':'no_fresh_common_tf_stamp' in PROJECTION,
    'window_closed':not eligible(sim_s=11.001,robot_stamp_s=11.,plan_stamp_s=11.),
    'stale_plan_blocked':not eligible(plan_stamp_s=10.29),
    'wrong_goal_blocked':not eligible(plan_uuid='other'),
    'missing_predecessor_blocked':not eligible(predecessor_status='ABORTED'),
    'unsafe_sweep_blocked':not eligible(robot_xy=(0.,1.1)),
    'real_speed_violation_blocked':not eligible(robot_speed_mps=.10001),
    'no_earlier_lease':all(not eligible(stage=stage) for stage in range(1,5)),
    'one_shot_preview':trigger_opportunity(policy,plan)[0] and policy.pending is None and
        policy.next_id==1 and policy.decide(plan)[0]==(1,4,'outbound'),
    'unknown_native_state_blocks_mailbox':mailbox_status('boot 1 1 outbound 4 30 10.8',None)[1] is not None,
    'old_epoch_blocks_unacknowledged_motion':mailbox_status(
        'boot 1 2 outbound 4 30 10.8',dict(boot='boot',epoch=2,request_id=1))[1] is not None,
}

from types import SimpleNamespace
obj=SimpleNamespace(
    active='g5',goal_events={'g5':{'accepted':{'stage':5,'sim_s':10.0}},
      'g4':{'result':{'stage':4,'sim_s':9.0,'status':'SUCCEEDED','error_code':0}}},
    invalid_action_ids=set(),status={'g5':2},sim=10.8,policy=Trigger())
physical={'paused':False,'vel':.05,'pose_receipt_wall_ns':1000,
          'odom_receipt_wall_ns':1000}
state={'healthy':1,'failure':0,'physical_fault':'','fenced':1,'lease_valid':0,
       'pending':0,'in_flight':0,'stationary':1,
       'columns':{str(n):{'state':'WAITING','stationary':1} for n in (3,4,7)}}
checks.update({
 'goal_event_dispatch_without_projection':Adapter.goal_event_eligible(obj,state,physical,True,1001)[0],
 'goal_event_window_enforced':not Adapter.goal_event_eligible(
     SimpleNamespace(**{**obj.__dict__,'sim':11.001}),state,physical,True,1001)[0],
 'native_fault_blocks_goal_event':not Adapter.goal_event_eligible(
     obj,state|{'physical_fault':'contact'},physical,True,1001)[0],
 'unknown_physical_observation_blocks_goal_event':not Adapter.goal_event_eligible(
     obj,state,None,True,1001)[0],
})
result=dict(passed=all(checks.values()),checks=checks)
Path(sys.argv[1]).write_text(json.dumps(result,indent=2)+'\n')
print(result)
raise SystemExit(not result['passed'])
