"""Recheck the startup blocker and the single allowed dispatch."""
from dataclasses import replace
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

HERE=Path(__file__).resolve().parent
sys.path.append(str(HERE.parent/'phase4e6'))
from live_trigger import Snapshot, Trigger
from policy import preflight_ready, authorized_motion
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
result=dict(passed=all(checks.values()),checks=checks)
Path(sys.argv[1]).write_text(json.dumps(result,indent=2)+'\n')
print(result)
raise SystemExit(not result['passed'])
