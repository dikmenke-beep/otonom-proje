"""Audit the dispatch-inhibited stationary evidence-writer stress run."""
import csv
import json
from pathlib import Path
import sys


def main(folder):
    worker=json.loads((folder/'evidence-worker.json').read_text())
    ready=json.loads((folder/'startup.ready').read_text())
    with (folder/'frame-validation.jsonl').open() as f:
        frames=[r for line in f if (r:=json.loads(line))['wall_ns']>=ready['wall_ns']]
    valid=[r for r in frames if r['valid']]
    ages=[(r['wall_ns']-r['last_valid_wall_ns'])/1e9 for r in frames if r['last_valid_wall_ns']]
    with (folder/'commands.csv').open() as f:
        empty=not list(csv.DictReader(f))
    checks=dict(
        actual_writer_stalls=worker['stress_pulses']==3 and worker['max_sink_wall_ns']>=310_000_000,
        no_queue_overflow=worker['peak']<worker['capacity'],
        fresh_watchdog=bool(ages) and max(ages)<=.50 and not (folder/'supervisor-abort.json').exists(),
        coherent_under_stress=bool(valid) and all(r['detail']['age_sim_s']<=.10 for r in valid),
        did_not_navigate_or_dispatch=empty and not (folder/'mission.log').exists(),
        all_processes_gone=all(not d['pids'] for d in json.loads((folder/'post-shutdown-processes.json').read_text()).values()),
        integrity=(folder/'integrity-before.txt').read_bytes()==(folder/'integrity-after.txt').read_bytes())
    report=dict(passed=all(checks.values()),checks=checks,worker=worker,frames=len(frames),valid=len(valid),
                max_valid_age_wall_s=max(ages,default=None),
                max_loop_gap_wall_s=max((r['loop_delay_ns']/1e9 for r in frames),default=None))
    (folder.parent/'stress-gate.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))
    raise SystemExit(not report['passed'])


if __name__=='__main__':
    main(Path(sys.argv[1]))
