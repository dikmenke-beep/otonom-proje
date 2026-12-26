"""Replay recorded failing observations and exercise the live guards."""
from dataclasses import replace
import json
from pathlib import Path
from types import SimpleNamespace
import sys

from geometry_msgs.msg import TransformStamped
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

from adapter import Adapter, seconds
from live_trigger import Snapshot, Trigger
from runtime_safety import (FrameFreshness, causal_tracking, common_transform_time, frame_outage,
                            stale_heartbeat, valid_robot_speed)
from handoff import column3_handoff


def run(prior):
    sample=json.loads((prior/'column3-brake-diagnosis.json').read_text())['latest_odom_at_brake']['speed']
    snapshots=[json.loads(l) for l in (prior/'native-snapshots.jsonl').open()]
    last=snapshots[-1]
    final=json.loads((prior/'heartbeat.json').read_text())
    wall=int(last['wall_ns'])
    checks={}
    active=SimpleNamespace(active_obstacle_number=3,states={3:'MOVING'},active_obstacle_goal='active',
                           brake_if_needed=lambda reason: reason,goal_events={},status={})
    snap=Snapshot(10.,True,False,2,'active','previous',1,'SUCCEEDED',0,0.,True,(-2.,-.5),9.99,.1,
                  'active',9.98,9.98,(-.8,-1.2),((-2.,-.5),(-.8,-1.2)),{3:'WAITING',4:'WAITING',7:'WAITING'})
    for name,val,good in (('below',.099,True),('equal',.10,True),('recorded',sample,True),
                          ('physical_overspeed',.10010680987332932,False),
                          ('outside_roundoff',.100000001,False),('negative',-.01,False),
                          ('missing',None,False),('invalid','0.1',False),
                          ('nan',float('nan'),False),('infinite',float('inf'),False)):
        candidate=replace(snap,robot_speed_mps=val)
        decision=Trigger().decide(candidate)[1]
        brake=Adapter.runtime_guard(active,candidate,'fixture')
        completed=dict(uuid='active',stage=2,status='SUCCEEDED',error_code=0,sim_s=9.9)
        handoff=column3_handoff(dict(paused=False,vel=val,sim=10.),None,'active',completed,4)
        checks['speed_'+name]=(valid_robot_speed(val)==good and (brake is None)==good
                              and (decision=='proposed')==good and (handoff=='wait')==good)
    check=FrameFreshness()
    observation=dict(pose_source_sim_s=last['stamp'],odom_source_sim_s=last['sim']-last['age']['/odom'])
    assert check.validate(observation,wall)
    checks['recorded_230ms_gap_allowed']=not frame_outage(final['wall_ns'],check.last)
    for delta in (100_000_000,300_000_000,499_000_000):
        assert not check.validate(None,wall+delta)
        assert not check.validate(observation,wall+delta)
        assert not check.validate(dict(observation,pose_source_sim_s=last['stamp']+.001),wall+delta)
    checks['repeated_invalid_and_repeated_source_do_not_refresh']=check.last['validated_wall_ns']==wall
    checks['continuous_outage_terminates']=not frame_outage(wall+500_000_000,check.last) and frame_outage(wall+500_000_001,check.last)
    checks['missing_frame_brakes']=Adapter.runtime_guard(active,None,'missing_time_aligned_tf')=='missing_time_aligned_tf'
    checks['missing_controller_brakes']=Adapter.runtime_guard(active,None,'stale_controller_state')=='stale_controller_state'
    checks['missing_controller_sample_rejected']=causal_tracking([],57.025) is None
    checks['future_controller_sample_rejected']=causal_tracking([(57.060,0.,'HELD')],57.025) is None
    checks['causal_controller_sample_survives_future_tick']=causal_tracking(
        [(57.024,0.,'HELD'),(57.060,0.,'HELD')],57.025)==(57.024,0.,'HELD')
    checks['stale_heartbeat']=stale_heartbeat(final['wall_ns']+1_000_000_001,final)
    checks['native_lease_preflight_reused']=json.loads((prior.parent/'heartbeat-fault'/'gate-summary.json').read_text())['passed']

    # Replay only messages already received at each evaluation, using the same
    # TF cache and explicit stamped lookup as the adapter.
    buffer=Buffer()
    edges={}
    comparisons=[]
    target=last['wall_ns']
    with (prior/'ros-index.jsonl').open() as index,(prior/'ros-messages.cdr').open('rb') as raw:
        for line in index:
            event=json.loads(line)
            received=event['receipt_ns']
            if received>final['wall_ns']:
                break
            if event['topic']!='/tf' or event['receipt_ros_sim_s']<55:
                continue
            raw.seek(event['offset'])
            msg=deserialize_message(raw.read(event['length']),TFMessage)
            for tf in msg.transforms:
                parent,child=tf.header.frame_id,tf.child_frame_id
                if (parent,child) in (('odom','base_footprint'),('map','odom')):
                    buffer.set_transform(tf,'recorded_phase4e2')
                    edges[parent]=(seconds(tf.header.stamp),received)
            sim=event['receipt_ros_sim_s']
            if received>=target:
                simulated_pose=sim-.008
                odom_stamp=sim
                old=simulated_pose-.025
                new=common_transform_time(sim,simulated_pose,odom_stamp,edges)
                outcomes=[]
                for stamp in (old,new):
                    ok=stamp is not None
                    if ok:
                        try:
                            for parent,child in (('odom','base_footprint'),('map','odom')):
                                buffer.lookup_transform(parent,child,Time(nanoseconds=round(stamp*1e9)))
                        except TransformException:
                            ok=False
                    outcomes.append(ok)
                comparisons.append(dict(sim_s=sim,old_ok=outcomes[0],new_ok=outcomes[1],
                                        old_stamp=old,new_stamp=new,available=dict(edges)))
    checks['replayed_tf_buffers_support_causal_lookup']=any(c['new_ok'] for c in comparisons)
    checks['missing_tf_never_falls_back']=common_transform_time(57.025,57.02,57.02,{'odom':(57.02,0)}) is None
    return dict(passed=all(checks.values()),checks=checks,replayed_gap_wall_s=(final['wall_ns']-wall)/1e9,
                speed_used=sample,tf_replay=comparisons)


if __name__=='__main__':
    here=Path(__file__).resolve().parent.parent
    result=run(here/'phase4e2_evidence'/'live-first')
    Path(sys.argv[1]).write_text(json.dumps(result,indent=2)+'\n')
    print(result['checks'])
    raise SystemExit(not result['passed'])
