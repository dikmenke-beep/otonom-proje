from pathlib import Path
from tempfile import TemporaryDirectory
import json
import sys
from cadence import Cadence
from native import DiagnosticFence


with TemporaryDirectory() as root:
    folder=Path(root)
    native=DiagnosticFence(folder,clock=lambda:0)
    path=folder/'native-status.json'
    raw=dict(boot='test',epoch=1,request_id=0,fenced=1,acknowledged=1,stationary=1,
        healthy=1,failure=0,in_flight=0,pending=0,lease_valid=0,physical_fault='',
        columns={k:dict(state='WAITING',velocity_mps=0.,stationary=1) for k in ('3','4','7')})
    cadence=Cadence(20_000_000)
    start=1_000_000_000
    ticks=[]
    for offset in range(0,440,3):
        now=start+offset*1_000_000
        if cadence.take(now):
            ticks.append(now)
            raw.update(sequence=len(ticks),sample_wall_ns=now,sim_s=offset/1000)
            path.write_text(json.dumps(raw))
            assert native.read(now,raw['sim_s']) is not None
    checks=dict(warmed=native.warmed,bounded_polling_gap=max(b-a for a,b in zip(ticks,ticks[1:]))<=23_000_000,
                stale=native.read(now+401_000_000,raw['sim_s']) is None)
    path.write_text(json.dumps(raw|{'healthy':0,'physical_fault':'invalid_world_pose'}))
    checks['invalid']=native.read(now,raw['sim_s']) is None
    path.unlink()
    checks['missing']=native.read(now,raw['sim_s']) is None
result=dict(passed=all(checks.values()),checks=checks)
Path(sys.argv[1]).write_text(json.dumps(result,indent=2)+'\n')
print(result)
raise SystemExit(not result['passed'])
