"""Quantify the return-to-closure scheduling gap and an optimistic floor-only bound."""
import csv
import gzip
import json
from pathlib import Path
import sys

import numpy as np

from optimize import ACTIONS, RATES, LAGS, TRACE_DT


def minimum(path):
    store={action:{} for action in ACTIONS}
    with gzip.open(path,'rt') as file:
        for row in csv.DictReader(file):
            action=row['action']
            key=(float(row['speed_mps']),float(row['request_nominal_s']))
            scenario=(float(row['rate']),float(row['latency_s']))
            def number(name):
                return float(row[name]) if row[name] else None
            start,settle,center,sweep,margin,need=(number(name) for name in (
                'actual_start_s','settle_s','min_center_m','start_sweep_m','planning_margin_m','required_center_m'))
            coarse=(
                center>=.50 and sweep>=.50 and
                (action=='4_return' or action=='7' and number('closure_s') is not None
                 and number('passage_s') is not None and number('closure_s')<number('passage_s')
                 and number('first_visible_s') is not None)
            )
            if row['behavior_pass']=='True' or coarse:
                values=dict(start=start,settle=settle,center=center,sweep=sweep,margin=margin,need=need,
                            passed=row['behavior_pass']=='True',floor=coarse,
                            **{name:number(name) for name in ('plan_s','first_visible_s','footprint_overlap_s',
                                'disk_overlap_s','marking_s','replan_opportunity_s','arrival_s','passage_s','closure_s',
                                'reaction_s','settled_later_min_center_m')})
                store[action].setdefault(key,{})[scenario]=values
    return store


def scoped(store, rates, bound, permissive):
    keys=[(rate,lag) for rate in rates for lag in LAGS if lag<=bound]
    options={}
    for action in ACTIONS:
        options[action]=[]
        criterion='floor' if permissive and action in ('4_return','7') else 'passed'
        for key,cases in store[action].items():
            if all(k in cases and cases[k][criterion] for k in keys):
                selected={k:cases[k] for k in keys}
                options[action].append(dict(speed_mps=key[0],request_nominal_s=key[1],cases=selected,
                    margin=min(v['margin'] for v in selected.values())))
    returns=options['4_return']
    closures=options['7']
    if not returns or not closures:
        return dict(count=0,closest=None)
    slack=np.full((len(returns),len(closures)), np.inf)
    for rate in rates:
        settled=np.asarray([max(v['settle'] for k,v in row['cases'].items() if k[0]==rate) for row in returns])
        start=np.asarray([min(v['start'] for k,v in row['cases'].items() if k[0]==rate) for row in closures])
        slack=np.minimum(slack,start[None,:]-settled[:,None]-TRACE_DT)
    i,j=np.unravel_index(np.argmax(slack),slack.shape)
    def serialize(row):
        return dict(speed_mps=row['speed_mps'],request_nominal_s=row['request_nominal_s'],
                    worst_reserve_margin_m=row['margin'],
                    cases={f'{k[0]}/{k[1]}':v for k,v in row['cases'].items()})
    def conservative_pick(action):
        if not options[action]:
            return None
        reference=[row for row in options[action] if row['speed_mps']==.08]
        return serialize(max(reference or options[action],key=lambda r:r['margin']))
    return dict(count=int((slack>=0).sum()), closest=dict(interlock_slack_s=float(slack[i,j]),
                column_4_return=serialize(returns[i]),column_7=serialize(closures[j])),
                column_3_individual=conservative_pick('3'),column_4_outbound_individual=conservative_pick('4'))


def main(folder):
    data=minimum(folder/'candidates.csv.gz')
    result={}
    for scope,rates,lag in [('nominal',(1.,),0.),('varied_0ms',RATES,0.),('varied_100ms',RATES,.1),
                            ('varied_250ms',RATES,.25),('varied_500ms',RATES,.5)]:
        result[scope]={'full_envelope': scoped(data,rates,lag,False),
                       'optimistic_floor_only':scoped(data,rates,lag,True)}
    (folder/'interlock-diagnostic.json').write_text(json.dumps(result,indent=2)+'\n')
    for scope,group in result.items():
        for name,g in group.items():
            x=g['closest']
            print(scope,name,g['count'],x['interlock_slack_s'] if x else None)


if __name__=='__main__':
    main(Path(sys.argv[1]))
