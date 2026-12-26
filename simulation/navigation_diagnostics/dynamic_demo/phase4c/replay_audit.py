"""Causal read-only replay of baseline input availability; sends no commands."""
import csv
import json
import math
import sys
from pathlib import Path

from timing import BASE, DEMO, baseline


def audit():
    refs = json.loads((DEMO/'phase4b_evidence/recorded_paths.json').read_text())
    _,_,_,outcomes = baseline()
    events = []
    for n, goal in [('3','3'),('4','5'),('7','7')]:
        for plan in refs[n]:
            p = plan['record']
            last = plan['xy'][-1]
            events.append((p['monotonic_ns'],'plan',{'goal':goal,'stamp_ns':p['stamp_ns'],
                                                     'offset':p['offset'],'target':last}))
    with (BASE/'gazebo-stats.csv').open() as f:
        for row in csv.DictReader(f):
            events.append((int(row['monotonic_ns']),'clock',int(row['simulation_ns'])))
    with (BASE/'commands-odom.csv').open() as f:
        for row in csv.DictReader(f):
            if row['topic']=='/odom':
                values = dict(stamp_ns=int(row['stamp_ns']), x=float(row['x'])-2,
                              y=float(row['y'])-.5, vx=float(row['linear_x']))
                events.append((int(row['monotonic_ns']),'odom',values))
    with (BASE/'goal-windows.jsonl').open() as f:
        for line in f:
            row=json.loads(line)
            events.append((row['monotonic_ns'],row['phase'],row))
    sim=None
    odom=None
    stage=None
    successes=[]
    stages={}
    entries=[]
    clock_regressions=0
    for receipt,kind,item in sorted(events,key=lambda row: row[0]):
        if kind=='clock':
            if sim is not None and item<sim:
                clock_regressions += 1
            sim=item
        elif kind=='odom':
            odom=item
        elif kind=='begin':
            stage=item
            stages[item['goal']]=dict(receipt_ns=receipt, last_native_sim_s=sim/1e9,
                                     plans_seen=0, first_plan=None)
        elif kind=='end':
            # The separately logged result is bound retrospectively to this
            # receipt. No replay event can see a result before this point.
            status=outcomes.get(item['goal'])
            if status==(4,0):
                successes.append(dict(goal=item['goal'],last_native_sim_s=sim/1e9,
                                      authoritative_result=status,receipt_ns=receipt))
            stage=None
        elif kind=='plan':
            if stage is None or item['goal']!=stage['goal']:
                continue
            tracked=stages[item['goal']]
            tracked['plans_seen'] += 1
            end_pose=(stage['target_x']-2,stage['target_y']-.5)
            if tracked['first_plan'] is None:
                tracked['first_plan']=dict(receipt_ns=receipt,last_native_sim_s=sim/1e9,
                    header_sim_s=item['stamp_ns']/1e9, offset=item['offset'], last_odom=odom,
                    target_error_m=math.dist(item['target'],end_pose),
                    stage_to_plan_receipt_s=(receipt-tracked['receipt_ns'])/1e9)
            entries.append(dict(goal=item['goal'],receipt_ns=receipt,
                                native_sim_s=sim/1e9, latest_odom_sim_s=odom['stamp_ns']/1e9,
                                plan_header_sim_s=item['stamp_ns']/1e9))
    return dict(commands_sent=0, clock_regressions=clock_regressions,stages=stages,results=successes,
                plan_receipts=entries,
                limitations='Recorded native world statistics approximate receipt-time clock; result binding is retrospective, not an online action event.')


if __name__=='__main__':
    Path(sys.argv[1]).write_text(json.dumps(audit(),indent=2)+'\n')
