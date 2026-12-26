"""Replay the precise rejected request and test the new publication gate."""
from pathlib import Path
import json
import sys

from startup import Startup

root=Path(sys.argv[1])
trace=[json.loads(line) for line in (root/'diagnostic'/'client.jsonl').open()]
evaluations=[json.loads(line) for line in (root/'diagnostic'/'freshness.jsonl').open()]
first=next(r for r in evaluations if r['id']==1)
window=Startup()
cold=[r['status'] for r in trace if r['kind']=='observed']
rejected_cold=all(not window.ready(s) for s in cold)
model=dict(healthy=1,fenced=1,acknowledged=1,stationary=1)
advanced=Startup()
warm=[dict(model,sequence=i+10,sample_wall_ns=1_000_000_000+i*40_000_000,
           sim_s=.5+i*.055) for i in range(6)]
repeated=Startup()
checks=dict(
    exact_recorded_wall_age_rejects=first['native_wall_ns']-first['parsed_wall_ns']==220_013_120
         and not first['within_wall_age'] and first['not_future'] and first['sim_age_s']==0,
    cold_start_window_blocks_all_recorded_cold_ticks=rejected_cold,
    repeated_tick_cannot_authorize=all(not repeated.ready(warm[0]) for _ in range(5)),
    healthy_advancing_window_authorizes=any(advanced.ready(s) for s in warm),
    stale_and_future_rejected=all(r['result']=='stale_request' for r in evaluations if r['id'] in (3,4)))
result=dict(passed=all(checks.values()),checks=checks)
(root/'startup-regression.json').write_text(json.dumps(result,indent=2)+'\n')
print(result)
raise SystemExit(not result['passed'])
