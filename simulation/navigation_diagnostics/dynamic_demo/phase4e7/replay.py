"""Read-only audit of the rejected Phase 4E.6 observation and unchanged guards."""
import json
from collections import Counter
from math import isclose
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'phase4e6'))
from coherent import NativePose, interpolate
from runtime_safety import FrameFreshness, common_transform_time, frame_outage, stale_heartbeat
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage


def read(path):
    with path.open() as stream:
        return [json.loads(line) for line in stream]


def audit(prior, fault):
    termination = read(prior/'frame-outage.json')[0]
    hb = termination['heartbeat']
    end = termination['supervisor_wall_ns']
    start = hb['last_valid']['validated_wall_ns']
    window = [r for r in read(prior/'frame-validation.jsonl') if start <= r['wall_ns'] <= end]
    last = window[-1]
    detail = last['detail']
    common = common_transform_time(last['sim_s'], detail['pose_sim_s'], detail['odom_sim_s'],
                                   detail['tf_edges'])
    ros_odom = {}
    tf_odom = {}
    with (prior/'ros-messages.cdr').open('rb') as cdr:
        for row in read(prior/'ros-index.jsonl'):
            if not start-1_500_000_000 <= row['receipt_ns'] <= end:
                continue
            if row['topic']=='/odom':
                ros_odom[round(row['source_sim_s']*1e9)]=row
            if row['topic']=='/tf':
                cdr.seek(row['offset'])
                for tf in deserialize_message(cdr.read(row['length']),TFMessage).transforms:
                    if (tf.header.frame_id,tf.child_frame_id)==('odom','base_footprint'):
                        stamp=tf.header.stamp.sec*10**9+tf.header.stamp.nanosec
                        tf_odom[stamp]=row
    examples=[]
    for stamp in sorted(set(ros_odom) & set(tf_odom)):
        o,t=ros_odom[stamp],tf_odom[stamp]
        examples.append(dict(sim_s=stamp/1e9,odom_callback_ns=o['receipt_ns'], tf_callback_ns=t['receipt_ns'],
            tf_minus_odom_callback_ms=(t['receipt_ns']-o['receipt_ns'])/1e6,
            tf_minus_odom_dds_source_ms=(t['dds_source_ns']-o['dds_source_ns'])/1e6,
            tf_minus_odom_dds_receipt_ms=(t['dds_received_ns']-o['dds_received_ns'])/1e6))
    fresh=FrameFreshness()
    fresh.validate(hb['last_valid'],start)
    sample=lambda t, r: NativePose(t,r,(0.,0.),0.)
    stale=[sample(7.77,end-430_000_000),sample(7.79,end-420_000_000)]
    fresh_pair=[sample(7.77,end-350_000_000),sample(7.79,end-340_000_000)]
    def admitted(history):
        bracket=interpolate(history,common)
        return bracket is not None and all(0<=end-p.receipt_ns<=400_000_000 for p in bracket[2:])
    control=dict(delayed_tf_with_fresh_bracket=admitted(fresh_pair),
        delayed_native_bracket_remains_rejected=not admitted(stale),
        retaining_more_stale_history_does_not_cure=not admitted([sample(7.75,0),*stale,sample(7.85,end)]),
        missing_bracket_rejected=not admitted([sample(7.85,end)]),
        no_tf_extrapolation=common_transform_time(7.857,7.857,7.86,{'map':(7.8,0)}) is None,
        no_native_extrapolation=interpolate(fresh_pair,7.80) is None,
        fresh_heartbeat_not_a_substitute=not stale_heartbeat(end,hb) and frame_outage(end,fresh.last),
        repeated_observation_cannot_refresh=not fresh.validate(hb['last_valid'],end),
        accepted_native_braking_and_failed_dispatch=fault['passed'])
    control['recorded_rejection_is_receipt_age_not_missing_history']=(
        last['result']=='stale_native_bracket' and isclose(common,7.78))
    return dict(passed=all(control.values()),checks=control, end_sim_s=last['sim_s'],
        common_sim_s=common,common_age_sim_s=last['sim_s']-common,
        cutoff_wall_s=.4,watchdog_age_wall_s=(end-start)/1e9,
        window_counts=dict(Counter(r['result'] for r in window)),
        latest_valid_record=window[0],latest_rejected_record=last,matched_tf_and_odom_receipts=examples,
        limits='Rejected endpoint receipt timestamps were not persisted. Delayed-bracket fixtures are synthetic; recorded failure classification and TF/odometry receipt pairs are observed.')


if __name__=='__main__':
    stress=ROOT/'phase4e6_evidence'/'stationary-stress'
    fault=json.loads((ROOT/'phase4e2_evidence'/'heartbeat-fault'/'gate-summary.json').read_text())
    result=audit(stress,fault)
    Path(sys.argv[1]).write_text(json.dumps(result,indent=2)+'\n')
    print(result['checks'])
    print('Common stamp, age and watchdog age:',result['common_sim_s'],result['common_age_sim_s'],result['watchdog_age_wall_s'])
    print('Same-stamp pairs:',len(result['matched_tf_and_odom_receipts']))
    print(result['matched_tf_and_odom_receipts'][-5:])
    raise SystemExit(not result['passed'])
