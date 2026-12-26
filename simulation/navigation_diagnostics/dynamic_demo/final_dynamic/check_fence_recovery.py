import json
import time
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'phase4e20'))
from native import fence_ack_status, mailbox_status

now=time.monotonic_ns()
base=dict(boot='boot-a',epoch=2,sequence=200,sample_wall_ns=now,sim_s=140.0,
    fenced=1,acknowledged=1,lease_valid=0,stationary=1,healthy=1,physical_fault='',
    failure=0,in_flight=0,pending=0,request_id=410,result='fencing',
    columns={str(n):dict(state='SUCCESS' if n==4 else 'WAITING',stationary=1) for n in (3,4,7)})
request='boot-a 1 410 fence 0 63128316176948 128.499000000'
checks={
    'fresh_matching_fence_accepted':fence_ack_status(request,base)==(True,None),
    'stale_status_unavailable_waits':fence_ack_status(request,None)==(False,'native_status_not_fresh'),
    'unconsumed_request_waits':fence_ack_status(request,dict(base,request_id=409))[1]=='awaiting_fence_request_consumption',
    'wrong_ack_id_rejected':fence_ack_status(request,dict(base,request_id=411))[1]=='fence_request_superseded',
    'unfenced_status_rejected':fence_ack_status(request,dict(base,fenced=0))[1]=='native_fence_not_settled',
    'active_column_rejected':fence_ack_status(request,dict(base,in_flight=1))[1]=='native_fence_not_settled',
    'physical_fault_rejected':fence_ack_status(request,dict(base,physical_fault='robot_pose'))[1]=='native_physical_health_failed',
    'recovery_does_not_weaken_mailbox':mailbox_status(request,dict(base,boot='other'))[1]=='mailbox_boot_mismatch',
}
result={'passed':all(checks.values()),'checks':checks}
out=Path(sys.argv[1]) if len(sys.argv)>1 else Path('/tmp/fence-recovery-check.json')
out.write_text(json.dumps(result,indent=2)+'\n')
print(json.dumps(result,sort_keys=True))
raise SystemExit(not result['passed'])
