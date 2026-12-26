from copy import deepcopy
import sys
from pathlib import Path

sys.path.append(str(Path(__file__).resolve().parents[1]/'phase4e20'))
sys.path.append(str(Path(__file__).resolve().parents[1]/'phase4e6'))
sys.path.append(str(Path(__file__).resolve().parents[1]/'phase4e9'))
from stack import motion_safety_proof

wall=10_000_000_000
heartbeat=dict(active_safety_ok=True,active_safety_wall_ns=wall-20_000_000,
    motion_ack=12,motion_epoch=4,motion_column=4,motion_goal='goal-uuid',motion_phase='lease_open')
status=dict(epoch=4,request_id=12,healthy=1,failure=0,physical_fault='',lease_valid=1,
    fenced=0,in_flight=0,pending=0,stationary=1,result='opened',
    columns={str(n):dict(stationary=1,state='WAITING') for n in (3,4,7)})
checks={
    'fresh_stationary_open_ack_allows_projection_gap':motion_safety_proof(heartbeat,status,wall,True),
    'wrong_native_ack_id_fails_closed':not motion_safety_proof(heartbeat,status|{'request_id':11},wall,True),
    'pending_motion_fails_closed':not motion_safety_proof(heartbeat,status|{'pending':1},wall,True),
    'in_flight_motion_cannot_use_preparation_proof':not motion_safety_proof(heartbeat,status|{'in_flight':1},wall,True),
    'unhealthy_navigation_fails_closed':not motion_safety_proof(heartbeat,status,wall,False),
    'stale_native_safety_heartbeat_fails_closed':not motion_safety_proof(
        heartbeat|{'active_safety_wall_ns':wall-400_000_001},status,wall,True),
    'fenced_state_is_not_motion_proof':not motion_safety_proof(heartbeat,status|{'fenced':1,'lease_valid':0},wall,True),
    'moving_requires_in_flight_ack':motion_safety_proof(
        heartbeat|{'motion_phase':'moving'},status|{'in_flight':1,'stationary':0},wall,True),
}
print({'passed':all(checks.values()),'checks':checks})
raise SystemExit(not all(checks.values()))
