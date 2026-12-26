"""Recheck the startup blocker and the single allowed dispatch."""
from dataclasses import replace
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

HERE=Path(__file__).resolve().parent
sys.path.append(str(HERE.parent/'phase4e6'))
from live_trigger import Snapshot, Trigger
from policy import preflight_ready, trigger_opportunity
from native import MissionFence, mailbox_status
sys.path.append(str(HERE.parent/'phase4e9'))
from continuation import Continuation

archive=json.loads((HERE.parent/'phase4e18_evidence'/'g1-g3-focused'/'focused-gate-details.json').read_text())
fenced=archive['native_before_abort']
def ready(s=fenced, ctx=True, nav=True, mailbox=False):
    return preflight_ready(ctx,s,nav,mailbox,True)

base=Snapshot(10., True, False, 5,'g5','g4',4,'SUCCEEDED',0,0.,True,
              (-2.,-.5),9.99,.05,'g5',9.98,9.98,(.5724,1.90),
              ((-2.,-.5),(.5724,1.6779),(.5724,1.90)),
              {3:'WAITING',4:'WAITING',7:'WAITING'})
def dispatch(s):
    return Trigger().decide(s)[0] if s.stage==5 else None

checks=dict(
    archived_stale_preflight_defers=archive['expired_native_sample_age_ms']>400
        and archive['expired_odom_receipt_age_ms']>400 and not archive['authorized']
        and not ready(archive['native_at_abort'],nav=False),
    verified_fence_authorizes=ready(),
    request_not_allowed_preflight=not ready(mailbox=True),
    unsafe_native_health_defers=not ready(fenced|{'healthy':0}),
    no_navigation_proof_defers=not ready(nav=False),
    no_fresh_context_defers=not ready(ctx=False),
    only_four_on_fresh_g5=dispatch(base)==(1,4,'outbound'),
    no_g2=dispatch(replace(base,stage=2)) is None,
    no_g7=dispatch(replace(base,stage=7)) is None,
    stale_plan_blocks=dispatch(replace(base,plan_stamp_s=9.49,first_plan_s=9.49)) is None,
    held_does_not_restart=dispatch(replace(base,states=base.states|{4:'HELD'})) is None,
    lost_native_does_not_continue_after_launch=Continuation().evaluate(
        context_valid=False,context_age_ns=434_529_310,status=None,expected_epoch=1,
        outstanding=False,navigation_healthy=False,contact_clear=True)=='CRITICAL_ABORT')
policy=Trigger()
checks.update(
    g1_through_g4_lease_closed=all(not trigger_opportunity(policy,replace(base,stage=i))[0]
                                  for i in range(1,5)),
    stale_or_unsafe_plan_cannot_open=all(not trigger_opportunity(policy,s)[0] for s in (
        None, replace(base,plan_stamp_s=9.49), replace(base,robot_xy=(0.,1.1)))),
    preview_preserves_one_shot=trigger_opportunity(policy,base)[0] and
        policy.pending is None and policy.next_id==1 and policy.decide(base)[0]==(1,4,'outbound'),
)
abort=json.loads((HERE.parent/'phase4e19_evidence'/'live-single'/'abort-details.json').read_text())
with TemporaryDirectory() as directory:
    path=Path(directory)/'native-status.json'
    now=46053510000000
    boot,epoch,request,*_=abort['last_mailbox']
    row=fenced | dict(boot=boot,epoch=int(epoch),request_id=int(request),
                      sample_wall_ns=now-10_000_000,sim_s=float(abort['last_ack']['sim_s']),
                      lease_valid=1,fenced=0,acknowledged=0,result='renewed')
    path.write_text(json.dumps(row))
    reader=MissionFence(path.parent,clock=lambda:now)
    reader.warmed=True
    ros=abort['heartbeat_sim_s']
    checks['projection_still_rejects_37ms_lead']=reader.read(now,ros) is None and (
        reader.rejection['predicate']=='native_ros_sim_delta_outside_minus_15_to_100_ms'
        and reader.rejection['native']==row)
    verified=reader.read(now,ros,independent=True)
    payload=' '.join(abort['last_mailbox'])
    checks['native_ack_independent_of_ros_projection']=verified==row and mailbox_status(payload,verified)==(False,None)
    checks['reject_unacknowledged_old_epoch']=mailbox_status(payload,row|dict(epoch=2,request_id=7))[1] is not None
    checks['reject_unknown_mailbox_native_state']=mailbox_status(payload,None)[1] is not None
    checks['reject_unapproved_mailbox']=mailbox_status(payload.replace('renew 0','outbound 3'),verified)[1] is not None
    checks['reject_stale_native']=reader.read(now+401_000_000,ros,independent=True) is None
    path.unlink()
    checks['reject_missing_native']=reader.read(now,ros,independent=True) is None
result=dict(passed=all(checks.values()),checks=checks)
Path(sys.argv[1]).write_text(json.dumps(result,indent=2)+'\n')
print(result)
raise SystemExit(not result['passed'])
