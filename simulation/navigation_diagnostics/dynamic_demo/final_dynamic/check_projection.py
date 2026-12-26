"""Exercise the active-motion guard at the archived G5 TF rejection."""
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace as State

from adapter import Adapter, odom_projection_lag, time

out=Path(sys.argv[1])
evidence=out.parent.parent/'headless-speed-009'
observations=json.loads((out.parent/'archived-inputs.json').read_text())
frames=evidence/'frame-validation.jsonl'
with frames.open() as stream:
    frame=next(json.loads(line) for line in stream if '"wall_ns": 48626146934232' in line)
detail=frame['detail']
sim,now=frame['sim_s'],frame['wall_ns']
edges=detail['tf_edges']
goal='044a7b2c91dd44649eff7eba97940132'
physical=dict(
    xy=observations['robot'],column4_xy=observations['collision'],paused=False,
    vel=observations['/odom']['speed_mps'],odom_receipt_wall_ns=observations['/odom']['receipt_ns'],
    # The archived frame did not retain this exact receipt. Use the start of
    # the recorded preceding validation as a test fixture, not as evidence.
    pose_receipt_wall_ns=frame['last_valid_wall_ns'])
native=json.loads((evidence/'native-rejection.json').read_text())['native']
native.update(epoch=1,sim_s=sim,sample_wall_ns=now,lease_valid=1,
              fenced=0,request_id=70,result='renewed')
native['columns']['4'].update(state='MOVING',velocity_mps=.1)

def act(folder, *, state=native, pose=physical, reason='odom_tf_projection_lag',
        navigation=True, action_status=2, ack=14, command=None, tf=edges):
    sent=[]
    adapter=State(
        folder=folder, native_poll=State(take=lambda _:False),
        native_fence=State(warmed=True), native_state=state, sim=sim,
        lease_open_sim=sim-1, mailbox=command, motion_ack=ack, motion_epoch=1,
        physical_context=pose, queries=State(all_active=lambda _:navigation),
        policy=State(pending=None), active_obstacle_number=4, active_obstacle_goal=goal,
        goal_events={goal:{}}, active=goal,status={goal:action_status},
        invalid_action_ids=set(), fence_required=False, motion_outage_wall=None,
        projection_gap=None, registration_frozen=True, last_lease=0,
        ingress=State(bounds=tf), artifact=lambda *a,**k:None,
        write_native=lambda _,action:sent.append(action),
    )
    Adapter.coordinate(adapter,None,reason)
    return adapter.active_safety_ok,adapter.fence_required,sent

saved_clock=time.monotonic_ns
with TemporaryDirectory() as temp:
    folder=Path(temp)
    (folder/'mission-authorized.json').touch()
    time.monotonic_ns=lambda:now
    try:
        tests={
            'archived_age_and_independent_samples': round((sim-edges['odom'][0])*1000)==108 and
                observations['/navigate_to_pose/_action/status']['G5_status']==[2] and
                odom_projection_lag(sim,now,edges,physical),
            'acknowledged_projection_lag_renews':act(folder)==(True,False,['renew']),
            'missing_native_fences':act(folder,state=None)[:2]==(False,True),
            'unhealthy_native_fences':act(folder,state=native|{'healthy':0})==(False,True,['fence']),
            'expired_lease_fences':act(folder,state=native|{'lease_valid':0})==(False,True,['fence']),
            'native_fault_fences':act(folder,state=native|{'physical_fault':'contact'})==(False,True,['fence']),
            'navigation_loss_fences':act(folder,navigation=False)==(False,True,['fence']),
            'action_loss_fences':act(folder,action_status=4)==(False,True,['fence']),
            'pending_outbound_fences':act(folder,command=(14,'outbound',now),ack=None)==(False,True,['fence']),
            'speed_loss_fences':act(folder,pose=None)==(False,True,['fence']),
            'speed_excess_fences':act(folder,pose=physical|{'vel':.101})==(False,True,['fence']),
            'missing_map_edge_fences':act(folder,tf={'odom':edges['odom']})==(False,True,['fence']),
            'stale_odom_receipt_fences':act(folder,pose=physical|{'odom_receipt_wall_ns':now-400_000_001})==(False,True,['fence']),
            'clearance_loss_fences':act(folder,pose=physical|{'xy':physical['column4_xy']})==(False,True,['fence']),
            'ambiguous_tf_loss_fences':act(folder,reason='missing_time_aligned_tf')==(False,True,['fence']),
        }
    finally:
        time.monotonic_ns=saved_clock
result={'passed':all(tests.values()),'checks':tests}
out.write_text(json.dumps(result,indent=2)+'\n')
print(result)
raise SystemExit(not result['passed'])
