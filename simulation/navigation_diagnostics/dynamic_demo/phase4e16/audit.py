"""Read-only gate audit. No live controller requests or policy changes."""
import json
from pathlib import Path
from types import SimpleNamespace
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'phase4e14'))
from adapter import Adapter
from live_trigger import Trigger, Snapshot
sys.path.append(str(ROOT/'phase4e9'))
from continuation import Continuation


def records(path):
    with path.open() as stream:
        return [json.loads(line) for line in stream]


def check(output):
    prior = ROOT/'phase4e15_evidence'/'replay.json'
    evidence = ROOT/'phase4e14_evidence'/'g1-g2-diagnostic'
    physics = ROOT/'phase4e11_evidence'/'native-physics'/'physics-gate.json'
    audit = json.loads(prior.read_text())
    native = json.loads(physics.read_text())
    commands = (evidence/'commands.csv').read_text().splitlines()[1:]
    dispatch = audit['first_eligible_trigger']['sim_s']
    target_time = audit['hypothetical_target_settled_sim_s']
    g2 = audit['goal']
    frames = [r for r in records(evidence/'frame-validation.jsonl')
              if dispatch <= r['sim_s'] <= min(audit['g2_finish']['sim_s'],target_time)]
    loss = next(r for r in frames if not r['valid'])
    fixture = SimpleNamespace(active_obstacle_number=3,active_obstacle_goal=g2['uuid'],
        goal_events={g2['uuid']:{'accepted':g2}},status={g2['uuid']:2},
        states={3:'MOVING'},brake_if_needed=lambda reason:reason)
    brake = Adapter.runtime_guard(fixture,None,loss['result'])
    # Existing dispatch policy, evaluated with identical valid geometry
    # on either side of its original plan-age limit.
    stamp = dispatch
    valid = Snapshot(stamp,True,False,2,'g2','g1',1,'SUCCEEDED',0,0.,
        True,(-2.,-.5),stamp,.05,'g2',stamp-.01,stamp-.01,(0.,-1.),
        ((-2.,-.5),(0.,-1.)),{3:'WAITING',4:'WAITING',7:'WAITING'})
    from dataclasses import replace
    stale = replace(valid,plan_stamp_s=stamp-.501,first_plan_s=stamp-.501)
    held = replace(valid,states={3:'HELD',4:'WAITING',7:'WAITING'})
    nh = records(evidence/'continuation-events.jsonl')
    waiting = next(r['native'] for r in nh if r['native'] and r['native']['acknowledged'])
    policy = Continuation()
    held_status = waiting | {'columns':{**waiting['columns'],
        '3':waiting['columns']['3'] | {'state':'HELD'}}}
    active = waiting | {'in_flight':1,'stationary':0,'acknowledged':0}
    def evaluate(status, healthy=True, pending=False, age=620_000_000, context=False):
        return policy.evaluate(context_valid=context,context_age_ns=age,status=status,
            expected_epoch=1,outstanding=pending,navigation_healthy=healthy,contact_clear=True)
    start_outage=evaluate(active,age=100_000_000)
    after_brake=evaluate(held_status)
    checks=dict(
        fresh_plan_initial_dispatch_only=Trigger().decide(valid)[0] is not None,
        stale_plan_not_authorized=Trigger().decide(stale)[0] is None,
        held_not_automatically_rearmed=Trigger().decide(held)[0] is None,
        conflicting_motion_interlock=Trigger().decide(replace(valid,states={3:'WAITING',4:'MOVING',7:'WAITING'}))[0] is None,
        common_frame_loss_still_brakes=brake==loss['result'],
        active_outage_not_reclassified_after_hold=start_outage=='ACTIVE_OUTAGE_HOLD' and after_brake=='CRITICAL_ABORT',
        invalid_native_health_aborts=evaluate(waiting | {'healthy':0})=='CRITICAL_ABORT',
        latched_native_failure_aborts=evaluate(waiting | {'failure':1})=='CRITICAL_ABORT',
        navigation_health_loss_aborts=evaluate(waiting,healthy=False)=='CRITICAL_ABORT',
        verified_native_heartbeat_braking_reused=native['passed'] and native['checks']['native_expiry_brake'],
        archived_native_is_stationary_only=not commands and all(
            not r['native']['lease_valid'] and r['native']['stationary']
            for r in nh if r['native']))
    result=dict(checks_passed=all(checks.values()),checks=checks,ready=False,
      candidate_start_sim_s=dispatch,expected_end_sim_s=target_time,archived_end_sim_s=audit['g2_finish']['sim_s'],
      initial_stale_plan=audit['first_original_brake'],first_plan_transform_gap=audit['plan_transform_failures'][0],
      first_general_context_loss=dict(sim_s=loss['sim_s'],reason=loss['result'],detail=loss['detail'],
          elapsed_after_candidate_sim_s=loss['sim_s']-dispatch),
      missing_or_invalid_frames=sum(not r['valid'] for r in frames),
      examined_frames=len(frames),counterfactual_guard_action=brake,
      archive_motion_proof_available=False,live_changes=False)
    output.write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))
    raise SystemExit(not result['checks_passed'])


if __name__=='__main__':
    check(Path(sys.argv[1]))
