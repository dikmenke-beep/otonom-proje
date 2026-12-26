"""Causal replay of archived ROS callbacks with the unchanged E.14 guards."""
import csv
import gzip
import json
from pathlib import Path
from types import SimpleNamespace
import sys

from action_msgs.msg import GoalStatusArray
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'phase4e14'))
from adapter import Adapter, seconds
from coherent import TransformIngress
from registration import Registration
from live_trigger import Trigger, PLAN_WINDOWS, distance

SOURCE=ROOT/'phase4e14_evidence'/'g1-g2-diagnostic'


def read(name):
    with (SOURCE/name).open() as stream:
        return [json.loads(l) for l in stream]


def replay():
    events=read('adapter-events.jsonl')
    associations=[r for r in events if r['kind']=='diagnostic_plan_association']
    first_loss=next(r for r in associations if r['reason']=='plan_transform_invalid')
    action=[r for r in events if r['kind']=='action_client_event']
    mission=read('mission-events.jsonl')
    g2=next(r for r in mission if r['kind']=='accepted' and r['stage']==2)
    finish=next(r for r in mission if r['kind']=='result' and r['stage']==2)
    registration=read('registration.json')[0]
    frames=[r for r in read('frame-validation.jsonl') if mission[0]['sim_s']<=r['sim_s']<=finish['sim_s']]
    odom=None
    events_i=0
    buffer=Buffer()
    ingress=TransformIngress(buffer)
    context=SimpleNamespace(buffer=buffer,registration=Registration(registration['x'],registration['y'],
                             registration['yaw_rad']),active=None,invalid_action_ids=set(),
                             goal_events={},status={},messages={},first_plan={},stage_origin={},
                             states={3:'WAITING',4:'WAITING',7:'WAITING'},sim=0)
    context.plan_world=lambda msg:Adapter.plan_world(context,msg)
    xy={}
    with gzip.open(SOURCE/'poses.csv.gz','rt') as stream:
        for row in csv.DictReader(stream):
            if row['kind']=='robot':
                xy[round(float(row['sim_s'])*1000)]=(float(row['x']),float(row['y']))
    topics={'/tf':TFMessage,'/tf_static':TFMessage,'/odom':Odometry,'/plan':NavPath,
            '/navigate_to_pose/_action/status':GoalStatusArray}
    first=None
    original_brake=None
    cache_brake=None
    candidate=None
    eligible_times=[]
    sweep=[]
    cached=None
    causes=[]
    counts={}
    last_label=None
    traces=[]
    last_plan_receipt=None
    initial=Trigger()
    cache_guard=None
    with (SOURCE/'ros-index.jsonl').open() as index, (SOURCE/'ros-messages.cdr').open('rb') as raw:
        messages=(json.loads(line) for line in index)
        item=next(messages,None)
        # Include exact decision wall times as extra probes; only frame
        # evaluations can authorize a counterfactual trigger.
        probes=[dict(r,probe=False) for r in frames]
        probes.extend(dict(wall_ns=r['wall_ns'],sim_s=r['sim_s'],probe=True,original=r)
                      for r in associations if r['reason']=='plan_transform_invalid')
        for row in sorted(probes,key=lambda x:x['wall_ns']):
            wall=row['wall_ns']
            while item and item['receipt_ns']<=wall:
                topic=item['topic']
                if topic in topics:
                    raw.seek(item['offset'])
                    msg=deserialize_message(raw.read(item['length']),topics[topic])
                    if topic.startswith('/tf'):
                        ingress.ingest(msg,topic=='/tf_static',item['receipt_ns'])
                    elif topic=='/odom':
                        odom=msg
                    elif topic=='/plan':
                        last_plan_receipt=item['receipt_ns']
                        context.messages[topic]=(last_plan_receipt,msg)
                    else:
                        for status in msg.status_list:
                            context.status[bytes(status.goal_info.goal_id.uuid).hex()]=status.status
                item=next(messages,None)
            while events_i<len(action) and action[events_i]['wall_ns']<=wall:
                r=action[events_i]['event']
                context.goal_events.setdefault(r['uuid'],{})[r['kind']]=r
                if r['kind']=='accepted':
                    context.active=r['uuid']
                events_i+=1
            context.sim=row['sim_s']
            if row['probe']:
                msg=context.messages['/plan'][1]
                try:
                    context.plan_world(msg)
                except (TransformException,ValueError) as exc:
                    error=str(exc)
                else:
                    error=None
                causes.append(dict(sim_s=row['sim_s'],wall_ns=wall,plan_stamp_s=seconds(msg.header.stamp),
                    plan_frame=msg.header.frame_id,plan_receipt_wall_ns=last_plan_receipt,
                    inserted_edges=ingress.bounds.copy(),error=error))
                continue
            if context.active!=g2['uuid']:
                continue
            snapshot=None
            robot=None
            label=row['result']
            if row['valid'] and odom is not None:
                pose_stamp=row['detail']['pose_source_sim_s']
                position=xy.get(round(pose_stamp*1000))
                if position is not None:
                    from math import hypot
                    robot=dict(sim=row['sim_s'],stamp=pose_stamp,xy=position,paused=False,
                               vel=hypot(odom.twist.twist.linear.x,odom.twist.twist.linear.y))
                    snapshot,label=Adapter.snapshot(context,robot)
            counts[label]=counts.get(label,0)+1
            if label!=last_label:
                traces.append(dict(sim_s=row['sim_s'],wall_ns=wall,label=label))
                last_label=label
            if snapshot and first is None:
                first=dict(sim_s=snapshot.sim_s,plan_stamp=snapshot.plan_stamp_s)
            if snapshot and snapshot.sim_s-g2['sim_s']<=PLAN_WINDOWS[3]:
                tentative,_=Trigger().decide(snapshot)
                if tentative:
                    eligible_times.append(snapshot.sim_s)
            if candidate is not None:
                position=xy.get(round(row['sim_s']*1000))
                if position is not None:
                    sweep.append(distance(position,(1.1,-1.1),(.91,-2.22)))
            if snapshot and candidate is None:
                cmd,why=initial.decide(snapshot)
                if cmd:
                    candidate=dict(sim_s=snapshot.sim_s,wall_ns=wall,robot_xy=snapshot.robot_xy,
                                   plan_stamp=snapshot.plan_stamp_s,stage_progress_m=snapshot.stage_progress_m)
                    original_guard=SimpleNamespace(active_obstacle_number=3,active_obstacle_goal=g2['uuid'],
                        goal_events=context.goal_events,status=context.status,states={3:'MOVING'},
                        brake_if_needed=lambda reason:reason)
                    cache_guard=SimpleNamespace(**vars(original_guard))
            if candidate is None:
                continue
            # Evaluate a hypothetical bounded cache ONLY as an alternative.
            # The archived timestamp and goal ID are never refreshed.
            if snapshot and 0<=snapshot.sim_s-snapshot.plan_stamp_s<=.5:
                cached=snapshot
            if original_brake is None:
                reason=Adapter.runtime_guard(original_guard,snapshot,label,robot)
                if reason:
                    original_brake=dict(sim_s=row['sim_s'],wall_ns=wall,reason=reason)
            if cache_brake is None:
                fallback=snapshot
                if (snapshot is None and label=='plan_transform_invalid' and robot and cached and
                        0<=row['sim_s']-cached.plan_stamp_s<=.5):
                    from dataclasses import replace
                    fallback=replace(cached,sim_s=row['sim_s'],robot_xy=robot['xy'],
                                     robot_stamp_s=robot['stamp'],robot_speed_mps=robot['vel'])
                reason=Adapter.runtime_guard(cache_guard,fallback,label,robot)
                if reason:
                    cache_brake=dict(sim_s=row['sim_s'],wall_ns=wall,reason=reason)
    for cause in causes:
        recovery=next((r for r in associations if r['wall_ns']>cause['wall_ns'] and r['reason']=='ok'),None)
        if recovery is not None:
            cause['observed_recovery_wall_ms']=(recovery['wall_ns']-cause['wall_ns'])/1e6
            cause['observed_recovery_sim_ms']=(recovery['sim_s']-cause['sim_s'])*1e3
    travel=14.745  # accepted Phase 4D combined motion and settle measurement
    return dict(ready=False,eligible_frames=len(eligible_times),
        last_eligible_sim_s=max(eligible_times,default=None),
        approved_profile_sim_s=travel,
        hypothetical_target_settled_sim_s=candidate['sim_s']+travel if candidate else None,
        minimum_robot_to_entire_sweep_center_m=min(sweep,default=None),g1_g2_frame_count=len(frames),goal=g2,g2_finish=finish,first_association=first,
        first_eligible_trigger=candidate,first_original_brake=original_brake,
        first_bounded_cache_brake=cache_brake,plan_transform_failures=causes,status_counts=counts,
        g2_transitions=traces,trigger_plan_window_sim_s=PLAN_WINDOWS[3],
        limitation='Replay uses archived callback ordering and same-tick native physics poses; the robot trajectory is obstacle-disabled. G3 and later goals are absent.')


if __name__=='__main__':
    data=replay()
    Path(sys.argv[1]).write_text(json.dumps(data,indent=2)+'\n')
    print(json.dumps({k:v for k,v in data.items() if k not in ('g2_transitions',)},indent=2))
