"""Focused checks of the approved narrow exception and native mailbox."""
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

HERE=Path(__file__).resolve().parent
sys.path.append(str(HERE.parent/'phase4e6'))
from policy import PROJECTION, authorized_motion, valid_speed
from native import publish
from handoff import column3_handoff

status=dict(boot='verified',epoch=3,healthy=1,failure=0,physical_fault='',lease_valid=1,fenced=0,
            in_flight=1,pending=0,columns={'3':{'state':'MOVING','stationary':0},
                                           '4':{'state':'WAITING','stationary':1},
                                           '7':{'state':'WAITING','stationary':1}})
def proof(s=status,epoch=3,identity=True,physical=True,nav=True,pending=False):
    return authorized_motion(s,3,epoch,identity,physical,nav,pending)

with TemporaryDirectory() as root:
    path=Path(root)
    publish(path,status,9,3,'outbound',12.345,987654321)
    serialized=(path/'request').read_text().split()
    checks=dict(
        mailbox=serialized==['verified','3','9','outbound','3','987654321','12.345000000'],
        acknowledged_moving_pose=proof(),
        no_plan_error_does_not_mean_physical_loss='plan_transform_invalid' in PROJECTION,
        stale_plan_is_projection_only='stale_plan' in PROJECTION,
        tf_health_loss_fails_closed='no_fresh_common_tf_stamp' not in PROJECTION,
        native_age_failure_fails_closed='stale_native_data' not in PROJECTION and not proof(None),
        invalid_observation=not proof(physical=False),
        bad_navigation=not proof(nav=False),
        inconsistent_action=not proof(identity=False),
        expired_lease=not proof(status|{'lease_valid':0}),
        motion_pending=not proof(pending=True),
        old_authorization_epoch=not proof(epoch=2),
        contact_failure=not proof(status|{'failure':1}),
        existing_speed_bound=valid_speed(dict(vel=.1,paused=False)) and
                             not valid_speed(dict(vel=.1001,paused=False)),
        handoff_limited=column3_handoff(dict(vel=.1,paused=False,sim=10.29),None,'old',
            dict(uuid='old',stage=2,status='SUCCEEDED',error_code=0,sim_s=10),4)=='wait' and
            column3_handoff(dict(vel=.1,paused=False,sim=10.31),None,'old',
            dict(uuid='old',stage=2,status='SUCCEEDED',error_code=0,sim_s=10),4)=='brake')
result=dict(passed=all(checks.values()),checks=checks)
Path(sys.argv[1]).write_text(json.dumps(result,indent=2)+'\n')
print(result)
raise SystemExit(not result['passed'])
