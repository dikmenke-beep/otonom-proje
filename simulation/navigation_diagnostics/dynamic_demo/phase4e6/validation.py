"""Summarize the observed moving-frame availability and diagnostic gates."""
from collections import Counter
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.append(str(ROOT/'phase4e3'))
from audit_run import audit


def read_rows(folder,name):
    path=folder/name
    if path.is_file():
        with path.open() as stream:
            return [json.loads(line) for line in stream]
    return []


def evaluate(folder, diagnostic):
    audit(folder)
    mission=json.loads((folder/'mission-summary.json').read_text())
    poses=read_rows(folder,'frame-validation.jsonl')
    actions=read_rows(folder,'adapter-events.jsonl')
    observed=read_rows(folder,'heartbeat-observed.jsonl')
    begin=next((r['wall_ns'] for r in actions if r['kind']=='action_client_event'
                and r['event']['kind']=='accepted'),None)
    end_sim=max((r['sim_s'] for r in read_rows(folder,'mission-events.jsonl') if r['kind']=='result'),
                default=float('inf'))
    chosen=[s for s in poses if begin is not None and s['wall_ns']>=begin and s['sim_s']<=end_sim]
    valid=[s for s in chosen if s['valid']]
    last_valid_ages=[(r['wall_ns']-r['last_valid_wall_ns'])/1e9
                     for r in chosen if r['last_valid_wall_ns'] is not None]
    fastest=lambda values:max(values,default=None)
    intervals=[(b['wall_ns']-a['wall_ns'])/1e9 for a,b in zip(valid,valid[1:])]
    if chosen and valid:
        intervals.extend([(valid[0]['wall_ns']-chosen[0]['wall_ns'])/1e9,
                          (chosen[-1]['wall_ns']-valid[-1]['wall_ns'])/1e9])
    heartbeat=[r['heartbeat'] for r in observed if begin is not None and r['heartbeat']['wall_ns']>=begin and r['heartbeat']['sim_s']<=end_sim]
    if not heartbeat:
        heartbeat=read_rows(folder,'heartbeat.json')
    gaps=[(b['wall_ns']-a['wall_ns'])/1e9 for a,b in zip(heartbeat,heartbeat[1:])]
    metric=dict(moving_valid_fraction=len(valid)/len(chosen) if chosen else None,
        snapshots=len(chosen),valid=len(valid),
        failure_counts=dict(Counter(r['result'] for r in chosen if not r['valid'])),
        max_observed_invalid_interval_wall_s=fastest(intervals),
        max_age_since_advanced_validation_wall_s=fastest(last_valid_ages),
        max_common_stamp_age_sim_s=fastest(r['detail']['age_sim_s'] for r in valid),
        max_native_bracket_sim_s=fastest(r['detail']['interval_sim_s'] for r in valid),
        max_position_disagreement_m=fastest(r['detail']['position_error_m'] for r in valid),
        max_yaw_disagreement_rad=fastest(r['detail']['yaw_error_rad'] for r in valid),
        max_controller_sample_age_sim_s=fastest(v for r in valid for v in r['detail']['controller_age_sim_s'].values()),
        max_callback_loop_gap_wall_s=fastest(r['loop_delay_ns']/1e9 for r in chosen),
        max_tf_callback_insert_wall_s=fastest(r['tf_max_processing_ns']/1e9 for r in heartbeat),
        max_sampled_heartbeat_gap_wall_s=fastest(gaps),
        heartbeat_samples=len(heartbeat))
    gates=dict(required_goals=all(mission['goals'][str(i)]['status']=='SUCCEEDED'
                                   for i in range(1,3 if diagnostic else 9)),
        supervisor_clean=not (folder/'supervisor-abort.json').exists(),
        no_unintended_contact=mission['unintended_contacts']==0,
        no_outage=bool(valid) and metric['max_age_since_advanced_validation_wall_s']<=.50,
        within_common_frame_tolerances=bool(valid) and (
            metric['max_common_stamp_age_sim_s']<=.10 and metric['max_position_disagreement_m']<=.025
            and metric['max_yaw_disagreement_rad']<=.035 and metric['max_controller_sample_age_sim_s']<=.10),
        clean_process_groups=all(not x['pids'] for x in json.loads((folder/'post-shutdown-processes.json').read_text()).values()),
        integrity=(folder/'integrity-before.txt').read_bytes()==(folder/'integrity-after.txt').read_bytes(),
        collision_monitor_shutdown=any('process has finished cleanly' in l and 'collision_monitor' in l
                                       for l in (folder/'nav.log').open()))
    if diagnostic:
        gates['no_obstacle_dispatch']=not mission['commands'] and not (folder/'adapter-lease.pending').exists()
    return dict(passed=all(gates.values()),checks=gates,metrics=metric)


if __name__=='__main__':
    folder=Path(sys.argv[1])
    result=evaluate(folder,'--diagnostic' in sys.argv[2:])
    (folder/'validation-summary.json').write_text(json.dumps(result,indent=2)+'\n')
    if '--diagnostic' in sys.argv[2:]:
        (folder.parent/'diagnostic-gate.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))
    raise SystemExit(not result['passed'])
