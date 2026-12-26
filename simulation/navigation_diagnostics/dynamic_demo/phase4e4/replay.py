"""Replay recorded TF delivery order and native physics pose source times."""
from collections import Counter
import csv
import gzip
import json
from math import atan2, pi
from pathlib import Path
import sys

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

from coherent import NativePose, TransformIngress, interpolate, consistency
from runtime_safety import FrameFreshness, common_transform_time, frame_outage

ROOT=Path(__file__).resolve().parents[1]


def recording(folder):
    path=folder/'poses.csv'
    opener=path.open('r') if path.exists() else gzip.open(path.with_suffix('.csv.gz'),'rt')
    poses=[]
    with opener as stream:
        for r in csv.DictReader(stream):
            if r['kind']=='robot' and r['paused']=='0':
                w,x,y,z=(float(r['q'+axis]) for axis in 'wxyz')
                heading=atan2(2*(w*z+x*y),1-2*(y*y+z*z))
                poses.append(NativePose(float(r['sim_s']),0,(float(r['x']),float(r['y'])),heading))
    return poses


def compare(folder, opening, closing):
    physics=recording(folder)
    buffer=Buffer()
    ingestion=TransformIngress(buffer)
    latest_odom=None
    samples=[]
    with (folder/'ros-index.jsonl').open() as index,(folder/'ros-messages.cdr').open('rb') as raw:
        for line in index:
            row=json.loads(line)
            sim=row['receipt_ros_sim_s']
            if sim>closing:
                break
            topic=row['topic']
            if topic in ('/tf','/tf_static','/odom'):
                raw.seek(row['offset'])
                msg=deserialize_message(raw.read(row['length']),Odometry if topic=='/odom' else TFMessage)
                if topic=='/odom':
                    latest_odom=row['source_sim_s']
                else:
                    ingestion.ingest(msg,topic=='/tf_static',row['receipt_ns'])
            if sim<opening or topic!='/clock' or latest_odom is None:
                continue
            matched=common_transform_time(sim,sim,latest_odom,ingestion.bounds)
            result='missing_tf_window'
            sample=dict(wall_ns=row['receipt_ns'],sim_s=sim,matched_sim_s=matched)
            if matched is not None:
                interp=interpolate(physics,matched)
                if interp is None or interp[-1].stamp>sim:
                    result='missing_causal_physics_bracket'
                else:
                    try:
                        t=Time(nanoseconds=round(matched*1e9))
                        pose=buffer.lookup_transform('odom','base_footprint',t).transform
                        buffer.lookup_transform('map','odom',t)
                    except TransformException:
                        result='lookup_unavailable'
                    else:
                        position,angle,ok=consistency(pose,interp)
                        result='ok' if ok else 'same_time_pose_disagrees'
                        sample.update(position_error_m=position,yaw_error_rad=angle,
                                      source_age_sim_s=sim-matched)
            sample['result']=result
            samples.append(sample)
    stats=Counter(s['result'] for s in samples)
    valid=[s for s in samples if s['result']=='ok']
    values=[s['wall_ns'] for s in valid]
    # This is TF/geometry availability at recorded clock receipts. The native
    # journal does not preserve transport receipt for every physics pose.
    outages=[b-a for a,b in zip([samples[0]['wall_ns'],*values],[*values,samples[-1]['wall_ns']])]
    return dict(tested=len(samples),results=dict(stats),valid_fraction=len(valid)/len(samples),
                max_valid_observation_gap_wall_s=max(outages)/1e9,
                max_age_sim_s=max((s['source_age_sim_s'] for s in valid),default=None),
                max_position_m=max((s['position_error_m'] for s in valid),default=None),
                max_yaw_rad=max((s['yaw_error_rad'] for s in valid),default=None),
                samples=samples)


def checks():
    buffer=Buffer()
    path=TransformIngress(buffer)

    def tf(parent,child,stamp,invalid=False):
        x=TransformStamped()
        x.header.frame_id=parent
        x.child_frame_id=child
        x.header.stamp.sec=int(stamp)
        x.header.stamp.nanosec=round((stamp-int(stamp))*1e9)
        x.transform.rotation.w=1.0
        if invalid:
            x.transform.translation.x=float('nan')
        return TFMessage(transforms=[x])

    def insert(parent,child,stamp,static=False,invalid=False):
        from time import monotonic_ns
        path.ingest(tf(parent,child,stamp,invalid),static,monotonic_ns())

    insert('map','odom',21.28)
    insert('odom','base_footprint',21.28)
    before=common_transform_time(21.38,21.38,21.38,path.bounds)
    pending=tf('odom','base_footprint',21.38)
    from time import monotonic_ns
    path.ingest(pending,False,monotonic_ns())
    insert('map','odom',21.38)
    after=common_transform_time(21.38,21.38,21.38,path.bounds)
    buffer.lookup_transform('map','base_footprint',Time(nanoseconds=21_380_000_000))
    stamp=path.edges['base_footprint']
    insert('odom','base_footprint',21.29)
    insert('odom','base_footprint',21.38)
    insert('odom','base_footprint',21.39,invalid=True)
    insert('base_footprint','base_scan',0,static=True)
    scan_static = buffer.lookup_transform('base_footprint','base_scan',Time()).child_frame_id=='base_scan'
    a=NativePose(21.28,1,(-2.,-.5),pi-.01)
    b=NativePose(21.32,2,(-1.996,-.5),-pi+.01)
    xy,angle,_,_=interpolate([a,b],21.30)
    o=FrameFreshness()
    first=dict(pose_source_sim_s=1.,odom_source_sim_s=1.,transform_source_sim_s=1.)
    o.validate(first,1_000_000_000)
    paused=not o.validate(None,1_100_000_000) and not o.validate(first,1_200_000_000)
    cutoff=frame_outage(1_500_000_001,o.last)
    resumed=o.validate({k:1.01 for k in first},1_500_000_002)
    return dict(
        delayed_100ms_not_available_before_insert=before is None or before<=21.28,
        insertion_and_metadata_consistent=after==21.38,
        rejects_out_of_order_duplicate_and_nan=path.edges['base_footprint']==stamp and path.rejected==2 and path.duplicates==1,
        static_transform_available=scan_static,
        position_and_shortest_yaw_interpolation=abs(xy[0]+1.998)<1e-9 and abs(abs(angle)-pi)<1e-9,
        missing_tf_blocks=common_transform_time(21.38,21.38,21.38,{}) is None,
        missing_gazebo_pose_blocks=interpolate([],21.30) is None,
        oversized_native_bracket_rejected=interpolate([a,NativePose(21.39,2,b.xy,b.yaw)],21.30) is None,
        no_extrapolation=interpolate([a,b],21.321) is None,
        no_aging_outside_budget=common_transform_time(21.39,21.28,21.28,{'odom':(21.28,0),'map':(21.28,0)}) is None,
        pause_and_repeated_pose_never_refresh=paused,
        true_outage_and_fresh_resume=cutoff and resumed)


if __name__=='__main__':
    test=checks()
    prior=json.loads((ROOT/'phase4e3_evidence'/'regression.json').read_text())
    test['preserved_phase4e3_regressions']=prior['passed'] and len(prior['checks'])==22
    replay={
        'phase4e2_moving':compare(ROOT/'phase4e2_evidence'/'live-first',21.32,57.249),
        'phase4e3_failure_interval':compare(ROOT/'phase4e3_evidence'/'live-retry',20.411,21.566)}
    test['causal_reconstruction_bounds_gaps']=all(
        r['valid_fraction']>.90 and r['max_valid_observation_gap_wall_s']<=.5 for r in replay.values())
    result=dict(passed=all(test.values()),checks=test,replay=replay,
                limitation='Raw ROS receipt order is preserved. Physics source ticks are replayed causally; per-tick Gazebo transport receipt times and original callback scheduling are not fully recorded. No end-to-end watchdog claim from replay alone.')
    Path(sys.argv[1]).write_text(json.dumps(result,indent=2)+'\n')
    print(test)
    for label,r in replay.items():
        print(label,{k:v for k,v in r.items() if k!='samples'})
    raise SystemExit(not result['passed'])
