import copy
import json
from pathlib import Path
import sys
from continuation import native_status, Continuation

NOW=2_000_000_000
GOOD=dict(boot='unique',epoch=2,sequence=100,sim_s=7.85,sample_wall_ns=NOW,
          request_id=10,fenced=1,acknowledged=1,stationary=1,healthy=1,failure=0,
          pending=0,in_flight=0,lease_valid=0,physical_fault='',
          columns={n:dict(state='WAITING',velocity_mps=0.,stationary=1) for n in ('3','4','7')})

def verify(raw):
    return native_status(raw,NOW,7.86,'unique',100)

def decide(policy=None,**changes):
    fields=dict(context_valid=False,context_age_ns=620_000_000,status=verify(GOOD),
                expected_epoch=2,outstanding=False,navigation_healthy=True,contact_clear=True)
    fields.update(changes)
    return (policy or Continuation()).evaluate(**fields)

def suite():
    active=copy.deepcopy(GOOD)
    active.update(acknowledged=0,stationary=0,in_flight=1)
    active['columns']['3'].update(state='MOVING',stationary=0,velocity_mps=.08)
    braking=copy.deepcopy(active)
    braking['columns']['3']['state']='BRAKING'
    held=copy.deepcopy(GOOD)
    held['columns']['3']['state']='HELD'
    failed=copy.deepcopy(GOOD)
    failed.update(acknowledged=0,stationary=0,failure=1)
    failed['columns']['3'].update(state='FAILURE',stationary=0)
    policy=Continuation()
    was_active=decide(policy,status=verify(active),context_age_ns=100)=='ACTIVE_OUTAGE_HOLD'
    sequence=[decide(policy,status=verify(held),context_age_ns=200),
              decide(policy,status=verify(held))]
    checks=dict(
        stationary=decide()=='STATIONARY_DEGRADED_UNVERIFIED',
        moving_not_reclassified=was_active and sequence==['CONTROLLED_HOLD','CRITICAL_ABORT'],
        pending_aborts=decide(outstanding=True)=='CRITICAL_ABORT',
        braking_is_active=decide(status=verify(braking),context_age_ns=10)=='ACTIVE_OUTAGE_HOLD',
        old_fence_epoch=decide(expected_epoch=3)=='CRITICAL_ABORT',
        stale_snapshot=verify(dict(GOOD,sample_wall_ns=NOW-400_000_001)) is None,
        stale_sequence=verify(dict(GOOD,sequence=99)) is None,
        wrong_boot=verify(dict(GOOD,boot='prior')) is None,
        missing_status=decide(status=None)=='CRITICAL_ABORT',
        malformed=verify(dict(GOOD,columns=None)) is None,
        contradictory=verify(dict(GOOD,lease_valid=1)) is None,
        nav_failure=decide(navigation_healthy=False)=='CRITICAL_ABORT',
        contact=decide(contact_clear=False)=='CRITICAL_ABORT',
        unhealthy_under_fence=decide(status=verify(dict(GOOD,acknowledged=0,healthy=0,
                                      physical_fault='missing_robot_pose')))=='CRITICAL_ABORT',
        latched_failure=decide(status=verify(failed))=='CRITICAL_ABORT',
        recovered_held_does_not_rearm=decide(status=verify(held),context_valid=True)=='CONTROLLED_HOLD',
        recovered_valid=decide(context_valid=True)=='VALID_CONTEXT',
        inconsistent_native_velocity=verify(dict(GOOD,columns={**GOOD['columns'],
                       '7':dict(state='WAITING',stationary=1,velocity_mps=None)})) is None)
    return checks

if __name__=='__main__':
    checks=suite()
    result=dict(passed=all(checks.values()),checks=checks)
    Path(sys.argv[1]).write_text(json.dumps(result,indent=2)+'\n')
    print(result)
    raise SystemExit(not result['passed'])
