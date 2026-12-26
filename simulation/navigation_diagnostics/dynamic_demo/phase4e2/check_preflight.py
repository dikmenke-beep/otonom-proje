"""Evaluate measured autonomous-control lease loss against Phase 4D budgets."""
import csv
import json
from pathlib import Path
import sys


def check(folder):
    def rows(name):
        with (folder/name).open() as stream:
            return list(csv.DictReader(stream))

    fault = json.loads((folder/'fault-injected.json').read_text())
    events = rows('events-3.csv')
    commands = rows('commands.csv')
    tracking = rows('tracking-3.csv')
    braking, held = (float(next(e['sim_s'] for e in events if e['state']==state))
                     for state in ('BRAKING','HELD'))
    before = min(tracking, key=lambda r: abs(float(r['sim_s'])-braking))
    stopped = min(tracking, key=lambda r: abs(float(r['sim_s'])-held))
    distance = float(stopped['progress_m'])-float(before['progress_m'])
    delay = braking-fault['last_physics_sim_s']
    expected_contacts = all('/model/ground_plane/' in r['collision']+r['other'] and
                            any(w in r['collision']+r['other'] for w in ('wheel_left','wheel_right','caster'))
                            for r in rows('contacts.csv'))
    checks = dict(
        independent_brake=[(e['state'],e['reason']) for e in events]==[
            ('MOVING','outbound'),('BRAKING','adapter_lease_expired'),('HELD','brake_complete')],
        bounded_latency=0<=delay<=.5,
        bounded_stopping=0<=held-braking<=.403 and 0<=distance<=.0162,
        rejects_new_dispatch=[(c['column'],c['result']) for c in commands]==[
            ('3','accepted'),('4','adapter_lease_expired')],
        stationary_inactive=all(not rows(f'events-{n}.csv') for n in (4,7)),
        no_unintended_contact=expected_contacts,
        no_navigation_dispatch=not (folder/'mission.log').exists() and not (folder/'mission-events.jsonl').exists(),
        groups_stopped=all(not x['pids'] for x in json.loads((folder/'post-shutdown-processes.json').read_text()).values()),
        baseline_and_controllers_intact=(folder/'integrity-before.txt').read_bytes()==(folder/'integrity-after.txt').read_bytes())
    report = dict(passed=all(checks.values()),checks=checks,
                  fault_to_brake_sim_s_upper=delay,lease_sim_stamp_to_brake_s=braking-fault['lease_sim_s'],
                  brake_to_hold_sim_s=held-braking,braking_distance_m=distance)
    (folder/'gate-summary.json').write_text(json.dumps(report,indent=2)+'\n')
    return report


if __name__=='__main__':
    result = check(Path(sys.argv[1]))
    print(json.dumps(result,indent=2))
    raise SystemExit(not result['passed'])
