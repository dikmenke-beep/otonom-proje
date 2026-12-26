"""Read-only ROS/Gazebo observations with an obstacle-only output channel."""
import argparse
from collections import Counter, deque
import csv
import json
from math import atan2, cos, sin, hypot, isfinite
from pathlib import Path
import sys
from threading import Lock
import time

from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import TwistStamped
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.world_stats_pb2 import WorldStatistics
from gz.transport13 import Node as GzNode
from lifecycle_msgs.srv import GetState
from map_msgs.msg import OccupancyGridUpdate
from nav2_msgs.srv import GetCostmap
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.serialization import serialize_message
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

HERE=Path(__file__).resolve().parent
sys.path.append(str(HERE.parent/'phase4e20'))
sys.path.append(str(HERE.parent/'phase4e6'))
sys.path.append(str(HERE.parent/'phase4e1'))
sys.path.append(str(HERE.parent/'phase4d'))
from live_trigger import CONFIG, PLAN_WINDOWS, Snapshot, Trigger, distance, intersects
from causal import Trial, PathRecord, footprint, lethal_grid, find_scan_hit, make_candidate
from resources import atomic_json
from runtime_safety import FrameFreshness, common_transform_time, causal_tracking, valid_robot_speed
from coherent import TransformIngress, NativePose, interpolate, valid_pose
from registration import Registration, StationaryWindow
from evidence import Evidence
from lifecycle import LifecycleQueries
from native import MissionFence, publish
from policy import PROJECTION, authorized_motion, valid_speed, trigger_opportunity
from cadence import Cadence
from handoff import column3_handoff


PLAN_WINDOWS[4]=1.00


def seconds(t):
    return t.sec+1e-9*t.nanosec


def native_seconds(t):
    return t.sec+1e-9*t.nsec


def yaw(q):
    return atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def transform(points,t):
    theta=yaw(t.rotation)
    c,s=cos(theta),sin(theta)
    return tuple((t.translation.x+c*x-s*y,t.translation.y+s*x+c*y) for x,y in points)


def odom_projection_lag(sim, now, edges, physical):
    """Recognize the observed odom TF lag after independent checks passed."""
    if not valid_speed(physical):
        return False
    odom_edge=edges.get('odom')
    map_edge=edges.get('map')
    if not odom_edge or not map_edge:
        return False
    odom_tf,odom_wall=odom_edge
    map_tf,map_wall=map_edge
    if not (all(map(isfinite,(sim,odom_tf,map_tf))) and
            0 < odom_tf < sim-.10 and map_tf > 0 and sim-map_tf<=.10 and
            0<=now-odom_wall<=500_000_000 and 0<map_wall<=now and
            all(0<=now-physical[key]<=400_000_000 for key in ('pose_receipt_wall_ns','odom_receipt_wall_ns'))):
        return False
    return distance(physical['xy'],physical['column4_xy'],CONFIG['4']['end'])>=.631


class Adapter(Node):
    def __init__(self,folder,diagnostic=False,stress=False):
        super().__init__('dynamic_environment',parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.folder=folder
        self.diagnostic=diagnostic
        self.native_fence=MissionFence(folder)
        self.native_poll=Cadence(20_000_000)
        self.native_state=None
        self.mailbox=None
        self.motion_epoch=None
        self.motion_ack=None
        self.motion_phase=None
        self.fence_required=False
        self.active_safety_ok=False
        self.projection_gap=None
        self.motion_outage_wall=None
        self.physical_context=None
        self.registration=Registration()
        self.registration_window=StationaryWindow()
        self.registration_frozen=False
        self.messages={}
        self.count=Counter()
        self.frames={}
        self.buffer=Buffer(node=self)
        self.ingress=TransformIngress(self.buffer)
        self.native={}
        self.last_heartbeat=0
        self.last_flush=0
        self.last_lease=0
        self.lease_open_sim=None
        self.last_gap_reason=None
        self.last_loop_wall_ns=0
        self.loop_delay_ns=0
        self.max_loop_delay_ns=0
        self.evidence=Evidence(folder,serialize_message,stress)
        self.max_receive_ns=0
        self.frame_freshness=FrameFreshness()
        self.pose_history=deque(maxlen=128)
        self.robot_history=deque(maxlen=128)
        self.last_native_source=-1.
        self.lock=Lock()
        self.gz=GzNode()
        self.gz.subscribe(Pose_V,'/world/default/dynamic_pose/info',
                          lambda m:self.on_native('poses',m))
        self.gz.subscribe(WorldStatistics,'/world/default/stats',
                          lambda m:self.on_native('stats',m))
        self.last_native_log=-1.
        self.policy=Trigger()
        self.ack_offset=0
        self.acks={}
        self.states={}
        self.tracking={}
        self.last_brake=-1
        self.last_decision=None
        self.goal_offset=0
        self.goal_events={}
        self.active=None
        self.status={}
        self.first_plan={}
        self.stage_origin={}
        self.invalid_action_ids=set()
        self.real_replan_candidates=0
        self.nonzero_commands=0
        self.origin=None
        self.odom_anchor=None
        self.spawn_consistency_max=0.
        transient=QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        best=QoSProfile(depth=12,reliability=ReliabilityPolicy.BEST_EFFORT)
        types={'/clock':Clock,'/scan':LaserScan,'/odom':Odometry,'/tf':TFMessage,'/tf_static':TFMessage,
               '/map':OccupancyGrid,'/global_costmap/costmap':OccupancyGrid,'/local_costmap/costmap':OccupancyGrid,
               '/global_costmap/costmap_updates':OccupancyGridUpdate,
               '/local_costmap/costmap_updates':OccupancyGridUpdate,'/plan':NavPath,
               '/cmd_vel':TwistStamped,'/cmd_vel_nav':TwistStamped,
               '/navigate_to_pose/_action/status':GoalStatusArray}
        transient_topics={'/tf_static','/map','/global_costmap/costmap','/local_costmap/costmap',
                          '/navigate_to_pose/_action/status'}
        tf_qos=QoSProfile(depth=100,durability=DurabilityPolicy.VOLATILE)
        tf_static_qos=QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        topic_qos={'/tf':tf_qos,'/tf_static':tf_static_qos}
        self.subs=[self.create_subscription(typ,topic,lambda m,info,t=topic:self.receive(t,m,info),
                                          topic_qos.get(topic,transient if topic in transient_topics else best))
                  for topic,typ in types.items()]
        self.lifecycle={name:self.create_client(GetState,f'/{name}/get_state')
                        for name in ('planner_server','controller_server','bt_navigator','collision_monitor',
                                     'slam_toolbox','global_costmap/global_costmap','local_costmap/local_costmap')}
        self.queries=LifecycleQueries(self.lifecycle,GetState.Request,self.artifact)
        self.map_first_stamp=None
        self.map_advancing=False
        self.costmap_client=self.create_client(GetCostmap,'/global_costmap/get_costmap')
        self.costmap_request=None
        self.costmap_sample=None
        self.costmap_poll=0.
        self.trial=None
        self.last_scan_eval=-1
        self.last_trial_plan=-1
        self.last_stage_id=None
        self.missed=set()
        self.observed_transitions=[]
        self.last_physical_states={}
        self.active_obstacle_goal=None
        self.active_obstacle_number=None

    def on_native(self,name,message):
        with self.lock:
            stamped=(time.monotonic_ns(),message)
            if name=='poses':
                source=native_seconds(message.header.stamp)
                if source<=self.last_native_source:
                    return
                self.last_native_source=source
                robot=next((pose for pose in message.pose if pose.name=='burger'),None)
                if robot is None or not valid_pose(robot.position,robot.orientation):
                    self.pose_history.clear()
                    self.robot_history.clear()
                    return
                self.pose_history.append(stamped)
                self.robot_history.append(NativePose(source,stamped[0],
                    (robot.position.x,robot.position.y),yaw(robot.orientation)))
            self.native[name]=stamped

    @property
    def sim(self):
        return seconds(self.messages['/clock'][1].clock) if '/clock' in self.messages else 0.

    def artifact(self,kind,**values):
        self.evidence.submit('adapter-events.jsonl',dict(kind=kind,sim_s=self.sim,wall_ns=time.monotonic_ns(),**values))

    def receive(self,topic,m,info):
        receipt=time.monotonic_ns()
        self.messages[topic]=(receipt,m)
        self.count[topic]+=1
        if topic in ('/cmd_vel','/cmd_vel_nav'):
            t=m.twist
            self.nonzero_commands+=any(abs(v)>1e-5 for v in (t.linear.x,t.linear.y,t.angular.z))
        if topic=='/navigate_to_pose/_action/status':
            for item in m.status_list:
                self.status[bytes(item.goal_info.goal_id.uuid).hex()]=item.status
        if topic in ('/tf','/tf_static'):
            self.ingress.ingest(m,topic=='/tf_static',receipt)
        if hasattr(m,'header'):
            stamp=seconds(m.header.stamp)
            self.frames[topic]=m.header.frame_id
        else:
            stamp=seconds(m.clock) if topic=='/clock' else None
        if topic=='/map' and m.info.width and m.info.height and any(cell>=0 for cell in m.data):
            if self.map_first_stamp is None:
                self.map_first_stamp=stamp
            self.map_advancing |= stamp>self.map_first_stamp
        if topic=='/clock' and self.count[topic]%10!=1:
            return
        # Phase 15J's recorder owns these serialized topics. Keep timing
        # metadata here for alignment and the independent scan watchdog audit.
        recorded_by_baseline=topic in ('/plan','/map','/global_costmap/costmap',
                                      '/global_costmap/costmap_updates','/scan','/tf','/tf_static')
        self.evidence.submit('ros-index.jsonl',dict(topic=topic,receipt_ns=receipt,source_sim_s=stamp,
            receipt_ros_sim_s=self.sim,frame=self.frames.get(topic),
            dds_source_ns=info.get('source_timestamp'),dds_received_ns=info.get('received_timestamp')),None if recorded_by_baseline else m)
        self.max_receive_ns=max(self.max_receive_ns,time.monotonic_ns()-receipt)

    def poll_files(self):
        f=self.folder/'commands.csv'
        if f.exists():
            with f.open() as file:
                file.seek(self.ack_offset)
                while True:
                    offset=file.tell()
                    line=file.readline()
                    if not line.endswith('\n'):
                        file.seek(offset)
                        break
                    if line.startswith('id,'):
                        continue
                    id,stamp,col,action,result=line.rstrip().split(',')
                    if result=='dispatch_pending':
                        continue
                    self.acks[int(id)]=(float(stamp),int(col),action,result,time.monotonic_ns())
                    if self.policy.pending is not None and self.policy.pending[0]==int(id):
                        self.policy.acknowledge(int(id),result)
                    self.artifact('controller_ack',id=int(id),native_sim_s=float(stamp),column=int(col),
                                  action=action,result=result)
                self.ack_offset=file.tell()
        for col in (3,4,7):
            path=self.folder/f'tracking-{col}.csv'
            if not path.exists():
                continue
            with path.open('rb') as file:
                file.seek(max(0,path.stat().st_size-8192))
                lines=file.read().split(b'\n')[1:-1]
            recent=[]
            for line in lines:
                fields=line.decode().split(',')
                if len(fields)==8 and fields[0].isdigit():
                    stamp,velocity=float(fields[1]),float(fields[5])
                    if not isfinite(stamp) or not isfinite(velocity) or fields[2] not in (
                            'WAITING','MOVING','BRAKING','HELD','SUCCESS','FAILURE'):
                        recent.clear()
                        break
                    recent.append((stamp,velocity,fields[2]))
            if recent:
                self.states[col]=recent[-1][2]
                self.tracking[col]=recent
                stamp,velocity,state=recent[-1]
                if self.last_physical_states.get(col)!=state:
                    item=dict(column=col,state=state,native_sim_s=stamp,
                              velocity=velocity,wall_ns=time.monotonic_ns())
                    self.observed_transitions.append(item)
                    self.artifact('observed_controller_state',transition=item)
                    self.last_physical_states[col]=state
            else:
                self.tracking.pop(col,None)
        path=self.folder/'mission-events.jsonl'
        if path.exists():
            with path.open() as file:
                file.seek(self.goal_offset)
                while True:
                    offset=file.tell()
                    line=file.readline()
                    if not line.endswith('\n'):
                        file.seek(offset)
                        break
                    event=json.loads(line)
                    self.goal_events.setdefault(event['uuid'],{}).update({event['kind']:event})
                    if event['kind']=='accepted':
                        if self.active and self.active!=event['uuid'] and 'result' not in self.goal_events[self.active]:
                            self.invalid_action_ids.add(event['uuid'])
                        if self.active and self.active!=event['uuid']:
                            self.miss_if_untriggered(self.active,'stage_ended')
                        self.active=event['uuid']
                    elif event['kind']=='result':
                        self.miss_if_untriggered(event['uuid'],'goal_result_received')
                    self.artifact('action_client_event',event=event)
                self.goal_offset=file.tell()

    def miss_if_untriggered(self,uuid,reason):
        if self.diagnostic:
            return
        from live_trigger import STAGES
        event=self.goal_events[uuid].get('accepted')
        number=STAGES.get(event['stage']) if event else None
        if number in (3,4,7) and number not in self.policy.dispatched and uuid not in self.missed:
            self.missed.add(uuid)
            self.artifact('safe_trigger_opportunity_missed',uuid=uuid,column=number,reason=reason)

    def native_context(self):
        with self.lock:
            return self.native.copy()

    def navigation_observations_ready(self):
        """Check ROS navigation inputs only; world/odom projection is experimental."""
        now=time.monotonic_ns()
        sim=self.sim
        required=('/clock','/scan','/odom','/map','/global_costmap/costmap','/local_costmap/costmap')
        if not all(topic in self.messages for topic in required):
            return False,'missing_ros_navigation_topic'
        clock_wall,clock=self.messages['/clock']
        if now-clock_wall>1_000_000_000:
            return False,'stale_ros_clock'
        scan_wall,scan=self.messages['/scan']
        if now-scan_wall>2_500_000_000 or not 0<=sim-seconds(scan.header.stamp)<=.55:
            return False,'stale_lidar'
        odom_wall,odom=self.messages['/odom']
        if (now-odom_wall>400_000_000 or not isfinite(seconds(odom.header.stamp)) or
                seconds(odom.header.stamp)>sim+.015):
            return False,'stale_odometry'
        for kind,limit in (('global',2.5),('local',1.5)):
            topic=f'/{kind}_costmap/costmap'
            _,msg=self.messages[topic]
            if not msg.data or not msg.info.width or not msg.info.height:
                return False,'stale_costmap'
            # Costmap full grids are transient-local snapshots and may be
            # published only once. Use the same fresh incremental update
            # timestamp as frame_snapshot(), but only when it belongs to the
            # latched grid's frame. These are the exact existing sim-time
            # age limits (2.5s global, 1.5s local), not a freshness extension.
            costmap_stamp=seconds(msg.header.stamp)
            update=self.messages.get(f'/{kind}_costmap/costmap_updates')
            if update and update[1].header.frame_id==msg.header.frame_id:
                update_stamp=seconds(update[1].header.stamp)
                if isfinite(update_stamp) and update_stamp<=sim+.015:
                    costmap_stamp=max(costmap_stamp,update_stamp)
            costmap_age=sim-costmap_stamp
            # DDS and /clock callbacks are independent. Match the existing
            # frame_snapshot time-alignment allowance (15 ms); do not label a
            # just-received costmap update stale solely because its timestamp
            # is a few milliseconds ahead of the latest /clock receipt.
            if not isfinite(costmap_stamp) or not -.015<=costmap_age<=limit:
                return False,'stale_costmap'
        try:
            # This is the same ROS TF query used by Nav2's pose consumers; it is
            # not paired with Gazebo ground truth or used for experiment projection.
            self.buffer.lookup_transform('map','base_footprint',Time())
        except TransformException:
            return False,'navigation_tf_unavailable'
        return True,'ok'

    def physical_observation(self):
        """Fresh native Gazebo state plus ROS speed, without TF registration."""
        now=time.monotonic_ns()
        native=self.native_context()
        if not all(k in native for k in ('poses','stats')) or '/clock' not in self.messages or '/odom' not in self.messages:
            return None
        pose_receipt,poses=native['poses']
        stats_receipt,stats=native['stats']
        clock_receipt,clock=self.messages['/clock']
        odom_receipt,odom=self.messages['/odom']
        if any(not 0<=now-stamp<=400_000_000 for stamp in
               (pose_receipt,stats_receipt,odom_receipt)) or not 0<=now-clock_receipt<=250_000_000:
            return None
        sim=self.sim
        pose_sim=native_seconds(poses.header.stamp)
        odom_sim=seconds(odom.header.stamp)
        stats_sim=native_seconds(stats.sim_time)
        if (not 0<=sim-pose_sim<=.10 or abs(sim-stats_sim)>.30 or
                not isfinite(odom_sim) or odom_sim>sim+.015 or stats.paused):
            return None
        entries={p.name:p for p in poses.pose}
        keys=('burger','dynamic_column_3','dynamic_column_4','dynamic_column_7')
        if not all(k in entries and valid_pose(entries[k].position,entries[k].orientation) for k in keys):
            return None
        vel=hypot(odom.twist.twist.linear.x,odom.twist.twist.linear.y)
        if not isfinite(vel):
            return None
        return dict(sim=sim,stamp=pose_sim,
            xy=tuple(getattr(entries['burger'].position,k) for k in ('x','y')),
            vel=vel,paused=False,pose_receipt_wall_ns=pose_receipt,odom_receipt_wall_ns=odom_receipt,
            **{f'column{n}_xy':(entries[f'dynamic_column_{n}'].position.x,
                                entries[f'dynamic_column_{n}'].position.y) for n in (3,4,7)})

    def fresh_active_plan(self,number):
        """Validate a fresh plan for the accepted action without Gazebo projection."""
        accepted=self.goal_events.get(self.active,{}).get('accepted')
        message=self.messages.get('/plan')
        if not accepted or not message or self.active in self.invalid_action_ids:
            return False
        receipt,msg=message
        now=time.monotonic_ns()
        if not 0<=now-receipt<=400_000_000 or len(msg.poses)<2:
            return False
        stamp=seconds(msg.header.stamp)
        if not (accepted['sim_s']<=stamp<=self.sim and 0<=self.sim-stamp<=.5):
            return False
        target=accepted['target_map']
        endpoint=msg.poses[-1].pose.position
        end=(endpoint.x,endpoint.y)
        try:
            if msg.header.frame_id=='odom':
                tf=self.buffer.lookup_transform('odom','map',Time(nanoseconds=int(stamp*1e9))).transform
                end=transform([target],tf)[0]
            elif msg.header.frame_id!='map':
                return False
        except TransformException:
            return False
        if hypot(end[0]-target[0],end[1]-target[1])>.12:
            return False
        first=self.first_plan.setdefault(self.active,stamp)
        return stamp>=first and 0<=self.sim-first<=PLAN_WINDOWS[number]

    def frame_snapshot(self):
        required=('/clock','/odom','/scan','/map','/global_costmap/costmap','/local_costmap/costmap')
        now=time.monotonic_ns()
        if not all(t in self.messages for t in required):
            return None,'missing_ros_topic'
        native=self.native_context()
        if not all(k in native for k in ('poses','stats')):
            return None,'missing_native_topic'
        if any((now-native[k][0])/1e9>.40 for k in native):
            return None,'stale_native_data'
        if (now-self.messages['/clock'][0])/1e9>.25:
            return None,'stale_ros_clock'
        sim=self.sim
        with self.lock:
            selected=next(((wall,msg) for wall,msg in reversed(self.pose_history)
                           if native_seconds(msg.header.stamp)<=sim),None)
            history=tuple(p for p in self.robot_history if p.stamp<=sim)
        if selected is None or (now-selected[0])/1e9>.4:
            return None,'no_causal_gazebo_pose'
        poses=selected[1]
        stats=native['stats'][1]
        stamp=native_seconds(poses.header.stamp)
        if not 0<=sim-stamp<=.10 or abs(sim-native_seconds(stats.sim_time))>.30:
            return None,'clock_alignment'
        entries={p.name:p for p in poses.pose}
        keys=['burger','dynamic_column_3','dynamic_column_4','dynamic_column_7']
        if not all(k in entries and valid_pose(entries[k].position,entries[k].orientation) for k in keys):
            return None,'missing_world_poses'
        xy=tuple(getattr(entries['burger'].position,k) for k in ('x','y'))
        odom_receipt,odom=self.messages['/odom']
        vel=hypot(odom.twist.twist.linear.x,odom.twist.twist.linear.y)
        odom_stamp=seconds(odom.header.stamp)
        if not isfinite(vel):
            return None,'invalid_robot_speed'
        if not -.015<=sim-odom_stamp<=.10:
            return None,'stale_odometry'
        ages={t:sim-seconds(self.messages[t][1].header.stamp) for t in required if t!='/clock'}
        for kind in ('global','local'):
            update=self.messages.get(f'/{kind}_costmap/costmap_updates')
            if update and update[1].header.frame_id==self.frames[f'/{kind}_costmap/costmap']:
                key=f'/{kind}_costmap/costmap'
                ages[key]=min(ages[key],sim-seconds(update[1].header.stamp))
        if ages['/scan']>.55 or ages['/global_costmap/costmap']>2.5 or ages['/local_costmap/costmap']>1.5:
            return None,'stale_sensor_or_costmap'
        controller={n:causal_tracking(self.tracking.get(n,()),sim) for n in (3,4,7)}
        if any(v is None or not 0<=sim-v[0]<=.10 for v in controller.values()):
            self.frame_error=dict(controller=controller,
                                  newest={n:rows[-1] for n,rows in self.tracking.items()})
            return None,'stale_controller_state'
        column_positions={n:entries[f'dynamic_column_{n}'].position for n in (3,4,7)}
        column4=column_positions[4]
        self.physical_context=dict(sim=sim,stamp=stamp,xy=xy,vel=vel,paused=stats.paused,
                                   **{f'column{n}_xy':(p.x,p.y) for n,p in column_positions.items()},
                                   pose_receipt_wall_ns=selected[0],odom_receipt_wall_ns=odom_receipt)
        matched=common_transform_time(sim,stamp,odom_stamp,self.ingress.bounds)
        self.frame_error=dict(tf_edges=self.ingress.bounds,pose_sim_s=stamp,odom_sim_s=odom_stamp)
        if matched is None:
            reason='no_fresh_common_tf_stamp'
            self.frame_error.update(physical=self.physical_context)
            if (0<stamp and 0<odom_stamp and odom_stamp>=sim-.10 and
                    odom_projection_lag(sim,now,self.ingress.bounds,self.physical_context)):
                reason='odom_tf_projection_lag'
            return None,reason
        when=Time(nanoseconds=round(matched*1e9))
        for parent,child in (('odom','base_footprint'),('map','odom')):
            try:
                transform=self.buffer.lookup_transform(parent,child,when).transform
            except TransformException as exc:
                self.frame_error=dict(edge=f'{parent}->{child}',requested_sim_s=matched,
                                      pose_sim_s=stamp,odom_sim_s=odom_stamp,
                                      tf_edges=self.ingress.bounds,error=str(exc))
                return None,'missing_time_aligned_tf'
            if parent=='odom':
                odom_tf=transform
            else:
                map_tf=transform
        native_match=interpolate(history,matched)
        if native_match is None:
            self.frame_error.update(common_stamp=matched)
            return None,'missing_native_bracket'
        _,_,left,right=native_match
        if any(not 0<=now-p.receipt_ns<=400_000_000 for p in (left,right)):
            return None,'stale_native_bracket'
        if not (valid_pose(map_tf.translation,map_tf.rotation) and
                valid_pose(odom_tf.translation,odom_tf.rotation)):
            return None,'invalid_transform'
        odom_xy=(odom_tf.translation.x,odom_tf.translation.y)
        odom_heading=yaw(odom_tf.rotation)
        native_xy,native_heading,_,_=native_match
        if (not self.registration_frozen
                and (self.folder/'registration-request').exists() and not self.active
                and not self.nonzero_commands and not stats.paused
                and self.states=={3:'WAITING',4:'WAITING',7:'WAITING'}):
            candidate=self.registration_window.add(matched,odom_xy,odom_heading,native_xy,native_heading,
                                                    vel,odom.twist.twist.angular.z)
            if candidate is not None:
                self.registration=candidate
                self.registration_frozen=True
                atomic_json(self.folder/'registration.json',dict(x=candidate.x,y=candidate.y,
                    yaw_rad=candidate.heading,common_sim_s=matched,validated_wall_ns=time.monotonic_ns()))
        discrepancy,yaw_error=self.registration.residual(odom_xy,odom_heading,native_xy,native_heading)
        agrees=discrepancy<=.025 and yaw_error<=.035
        nominal_error=Registration().residual(odom_xy,odom_heading,native_xy,native_heading)
        alignment=dict(common_stamp=matched,age_sim_s=sim-matched,
            source_bracket_sim_s=[left.stamp,right.stamp],native_bracket_wall_ns=[left.receipt_ns,right.receipt_ns],
            interval_sim_s=right.stamp-left.stamp, position_error_m=discrepancy,yaw_error_rad=yaw_error,
            pose_source_sim_s=stamp,odom_source_sim_s=odom_stamp, tf_edges=self.ingress.bounds.copy(),
            nominal_error_m=nominal_error[0],nominal_yaw_error_rad=nominal_error[1])
        self.frame_error.update(alignment)
        self.spawn_consistency_max=max(discrepancy,self.spawn_consistency_max)
        if not agrees:
            return None,'world_odom_disagreement'
        alignment["controller_age_sim_s"]={n:sim-v[0] for n,v in controller.items()}
        observation=dict(pose_source_sim_s=stamp,pose_receipt_wall_ns=selected[0],
                         odom_source_sim_s=odom_stamp,odom_receipt_wall_ns=odom_receipt,
                         transform_source_sim_s=matched,clock_source_sim_s=sim,
                         clock_receipt_wall_ns=self.messages['/clock'][0])
        context=dict(sim=sim,stamp=stamp,xy=xy,vel=vel,map_tf=map_tf,paused=stats.paused,
                     age=ages,discrepancy=discrepancy,observation=observation,alignment=alignment,
                     poses={k:[entries[k].position.x,entries[k].position.y,entries[k].position.z] for k in keys})
        if sim-self.last_native_log>=.05:
            self.last_native_log=sim
            self.evidence.submit('native-snapshots.jsonl',dict(context, map_tf=None,
                native_stats_s=native_seconds(stats.sim_time),wall_ns=now,states=self.states.copy(),
                native_statistics_receipt_wall_ns=native['stats'][0]))
        if self.origin is None:
            self.origin=xy
        return context,'ok'

    def plan_world(self,msg):
        stamp=seconds(msg.header.stamp)
        points=tuple((p.pose.position.x,p.pose.position.y) for p in msg.poses)
        if msg.header.frame_id=='map':
            t=self.buffer.lookup_transform('odom','map',Time(nanoseconds=int(stamp*1e9))).transform
            points=transform(points,t)
        elif msg.header.frame_id!='odom':
            raise ValueError('Unexpected global plan frame')
        return tuple(self.registration.point(point) for point in points),stamp

    def snapshot(self,c,fixture=None):
        if fixture is not None:
            # These are internal fixtures. No mock action or plan is published
            # to ROS, and neither fixture constitutes a navigation result.
            goal=fixture
            plan=((c['xy'][0],c['xy'][1]),(0.,-1.9))
            plan_stamp=fixture.get('plan_stamp',c['sim']-.01)
            first=plan_stamp
            pred=dict(uuid='fixture-g1',stage=1,status='SUCCEEDED',error_code=0)
        else:
            if not self.active or self.active in self.invalid_action_ids:
                return None,'no_accepted_goal'
            state=self.goal_events[self.active]
            goal=state['accepted']
            if 'result' in state or self.status.get(self.active) not in (1,2):
                return None,'goal_not_active'
            previous=[v['result'] for v in self.goal_events.values() if 'result' in v
                      and v['result']['stage']==goal['stage']-1
                      and v['result']['sim_s']<=goal['sim_s']
                      and self.status.get(v['result']['uuid'])==4]
            if len(previous)!=1 or '/plan' not in self.messages:
                return None,'predecessor_or_plan_missing'
            pred=previous[0]
            try:
                plan,plan_stamp=self.plan_world(self.messages['/plan'][1])
                t=self.buffer.lookup_transform('odom','map',Time(nanoseconds=int(plan_stamp*1e9))).transform
                target=transform([goal['target_map']],t)[0]
                goal=dict(goal,target=self.registration.point(target))
            except (TransformException,ValueError):
                return None,'plan_transform_invalid'
            if plan_stamp<goal['sim_s'] or len(plan)<2 or hypot(plan[-1][0]-goal['target'][0],plan[-1][1]-goal['target'][1])>.12:
                return None,'plan_identity_mismatch'
            first=self.first_plan.setdefault(self.active,plan_stamp)
            if self.active not in self.stage_origin:
                self.stage_origin[self.active]=c['xy']
            # Strip already traversed vertices; retain nearest path segment.
            from live_trigger import distance
            index=min(range(len(plan)-1),key=lambda i:distance(c['xy'],plan[i],plan[i+1]))
            plan=plan[index:]
        origin=self.stage_origin.get(goal['uuid'],c['xy'])
        return Snapshot(c['sim'],True,c['paused'],goal['stage'],goal['uuid'],pred['uuid'],pred['stage'],
            pred['status'],pred['error_code'],hypot(c['xy'][0]-origin[0],c['xy'][1]-origin[1]),True,
            c['xy'],c['stamp'],c['vel'],goal['uuid'],plan_stamp,first,goal['target'],plan,self.states.copy()),'ok'

    def world_points(self,points,frame,stamp):
        if frame=='map':
            tf=self.buffer.lookup_transform('odom','map',Time(nanoseconds=stamp)).transform
            points=transform(points,tf)
        elif frame!='odom':
            raise ValueError('Unverified grid frame')
        return tuple(self.registration.point(point) for point in points)

    def poll_costmap(self):
        # Query full snapshots for causal attribution. Topic updates are
        # archived verbatim, but an incremental patch alone carries no origin.
        if self.costmap_request is not None and self.costmap_request.done():
            grid=self.costmap_request.result().map
            self.costmap_request=None
            stamp=grid.header.stamp.sec*10**9+grid.header.stamp.nanosec
            try:
                data=lethal_grid(grid,lambda points:self.world_points(points,grid.header.frame_id,stamp))
            except (TransformException,ValueError):
                self.artifact('grid_transform_unavailable',stamp_ns=stamp)
            else:
                self.evidence.submit('ros-index.jsonl',dict(topic='GetCostmap:global',
                    receipt_ns=time.monotonic_ns(),source_sim_s=stamp/1e9,receipt_ros_sim_s=self.sim,
                    frame=grid.header.frame_id),grid)
                self.costmap_sample=(stamp,data)
        if self.costmap_request is None and self.sim-self.costmap_poll>=.15 and self.costmap_client.service_is_ready():
            self.costmap_poll=self.sim
            self.costmap_request=self.costmap_client.call_async(GetCostmap.Request())

    def observe_trial(self,c,s):
        trial=self.trial
        if trial is None or c is None:
            return
        result=self.goal_events.get(trial.goal_uuid,{}).get('result')
        if result:
            self.artifact('trial_result',result=result,candidate_plan_ns=trial.candidate_plan,
                          alternative_route_samples=trial.followed_samples,
                          alternative_displacement_m=trial.max_route_displacement_m,
                          route_follow_supported=trial.followed_samples>=5 and trial.max_route_displacement_m>=.20)
            self.trial=None
            return
        center=c['poses'][f'dynamic_column_{trial.column}']
        drift=hypot(center[0]-trial.initial_center[0],center[1]-trial.initial_center[1])
        if trial.motion_ns is None and drift>.001:
            trial.motion_ns=round(c['stamp']*1e9)
            self.artifact('physical_motion_observed',column=trial.column,native_stamp_ns=trial.motion_ns)
        scan=self.messages['/scan'][1]
        stamp=scan.header.stamp.sec*10**9+scan.header.stamp.nanosec
        if trial.motion_ns is not None and trial.scan_ns is None and stamp>max(self.last_scan_eval,trial.motion_ns):
            try:
                tf=self.buffer.lookup_transform('odom',scan.header.frame_id,Time(nanoseconds=stamp)).transform
            except TransformException:
                pass
            else:
                self.last_scan_eval=stamp
                # Require paired contemporaneous world geometry for the scan.
                if abs(c['stamp']-stamp/1e9)<=.15 and drift>.035:
                    h=find_scan_hit(scan,(*self.registration.point((tf.translation.x,tf.translation.y)),yaw(tf.rotation)+self.registration.heading),
                                    center[:2],trial.initial_center)
                    if h>=2:
                        trial.scan_ns=stamp
                        self.artifact('physical_lidar_candidate',column=trial.column,stamp_ns=stamp,matched_rays=h)
        if trial.scan_ns is not None and trial.mark_ns is None and self.costmap_sample:
            grid_stamp,lethal=self.costmap_sample
            if grid_stamp>=trial.scan_ns:
                # Clearance must be created by new cells at the cylinder,
                # and those same cells must hit the pre-motion footprint.
                near=frozenset((x,y) for x,y in lethal-trial.baseline_lethal
                               if hypot((x+.5)*.05-center[0],(y+.5)*.05-center[1])<=.22)
                if trial.original.footprint_cells & near:
                    trial.mark_ns=grid_stamp
                    trial.blocked=near
                    self.artifact('new_lethal_obstruction',stamp_ns=grid_stamp,cells=sorted(near))
        if s is not None and trial.goal_uuid==s.active_uuid:
            plan_ns=round(s.plan_stamp_s*1e9)
            if plan_ns!=self.last_trial_plan:
                self.last_trial_plan=plan_ns
                candidate=make_candidate(trial,plan_ns,s.active_uuid,s.remaining_path)
                if candidate:
                    self.artifact('causal_classification',plan_ns=plan_ns,result=candidate)
                    if candidate=='candidate_obstacle_driven_replan' and trial.candidate_plan is None:
                        trial.candidate_plan=plan_ns
                        trial.candidate_path=s.remaining_path
                        trial.route_origin=c['xy']
                        self.real_replan_candidates+=1
            stamped=round(c['stamp']*1e9)
            if trial.candidate_plan is not None and stamped>max(trial.candidate_plan,trial.last_native_sample_ns) and min(
                    distance(c['xy'],a,b) for a,b in zip(trial.candidate_path,trial.candidate_path[1:]))<=.18:
                trial.last_native_sample_ns=stamped
                trial.followed_samples+=1
                trial.max_route_displacement_m=max(trial.max_route_displacement_m,
                    hypot(c['xy'][0]-trial.route_origin[0],c['xy'][1]-trial.route_origin[1]))

    def loop(self):
        began=time.monotonic_ns()
        self.loop_delay_ns=began-self.last_loop_wall_ns if self.last_loop_wall_ns else 0
        self.last_loop_wall_ns=began
        self.max_loop_delay_ns=max(self.max_loop_delay_ns,self.loop_delay_ns)
        rclpy.spin_once(self,timeout_sec=.01)
        self.poll_files()
        self.frame_error={}
        self.physical_context=self.physical_observation()
        context,reason=self.frame_snapshot()
        if (self.folder/'fixture-cross-frame-loss').exists():
            context,reason=None,'fixture_cross_frame_loss'
        now=time.monotonic_ns()
        if reason!=self.last_gap_reason:
            self.last_gap_reason=reason
            if context is None:
                self.artifact('frame_rejection',reason=reason,detail=self.frame_error)
        advanced=self.frame_freshness.validate(
            context['observation'] if context and not context['paused'] else None,now)
        self.evidence.submit('frame-validation.jsonl',dict(wall_ns=now,sim_s=self.sim,result=reason,
            valid=context is not None,advanced=advanced,loop_delay_ns=self.loop_delay_ns,
            last_valid_wall_ns=self.frame_freshness.last['validated_wall_ns'] if self.frame_freshness.last else None,
            detail=context['alignment'] if context else self.frame_error))
        if not self.diagnostic:
            self.coordinate(context,reason)
        if now-self.last_heartbeat>=40_000_000:
            self.last_heartbeat=now
            atomic_json(self.folder/'heartbeat.json',dict(wall_ns=now,sim_s=self.sim,
                last_valid=self.frame_freshness.last,context_ok=context is not None,
                reason=reason,scan_receipt_ns=self.messages.get('/scan',(0,None))[0],
                scan_count=self.count['/scan'],clock_receipt_ns=self.messages.get('/clock',(0,None))[0],
                states=self.states,active_safety_ok=self.active_safety_ok,
                active_safety_wall_ns=time.monotonic_ns() if self.active_safety_ok else None,
                motion_outage_wall_ns=self.motion_outage_wall,
                motion_epoch=self.motion_epoch,motion_ack=self.motion_ack,odom_receipt_ns=self.messages.get('/odom',(0,None))[0],
                motion_phase=self.motion_phase,motion_column=self.active_obstacle_number,
                motion_goal=self.active_obstacle_goal,
                lifecycle_health=self.queries.health.copy(),tf_max_processing_ns=self.ingress.max_processing_ns,
                tf_rejected=self.ingress.rejected,tf_duplicates=self.ingress.duplicates,
                max_loop_delay_ns=self.max_loop_delay_ns,max_receive_ns=self.max_receive_ns))
        return context,reason

    def write_native(self, state, operation, column=0, request_id=None):
        if operation in ('outbound','rearm') and (operation!='outbound' or column not in (3,4,7)):
            raise RuntimeError('Only approved one-shot outbound motion for columns 3, 4 and 7 is permitted')
        if request_id is None:
            request_id=self.policy.next_id
            self.policy.next_id+=1
        wall=time.monotonic_ns()
        publish(self.folder,state,request_id,column,operation,self.sim,wall)
        self.mailbox=(request_id,operation,wall)
        if operation!='renew':
            self.artifact('native_request',id=request_id,epoch=state['epoch'],operation=operation,column=column)
        return request_id


    def goal_event_eligible(self,state,physical,navigation_healthy,now_wall_ns,snapshot=None):
        if not state or not physical or not navigation_healthy:
            return False,None
        if (not state['healthy'] or state['failure'] or state['physical_fault'] or
                not state['fenced'] and not state['lease_valid'] or state['pending'] or
                state['in_flight'] or not state['stationary'] or
                any(c['state'] not in ('WAITING','SUCCESS') or not c['stationary']
                    for c in state['columns'].values())):
            return False,None
        if not valid_speed(physical):
            return False,None
        if not 0 <= now_wall_ns-physical['pose_receipt_wall_ns'] <= 400_000_000:
            return False,None
        if not 0 <= now_wall_ns-physical['odom_receipt_wall_ns'] <= 400_000_000:
            return False,None
        stages={3:2,4:5,7:7}
        windows={3:PLAN_WINDOWS[3],4:1.0,7:PLAN_WINDOWS[7]}
        number=next((n for n,stage in stages.items() if self.goal_events.get(self.active,{}).get('accepted',{}).get('stage')==stage),None)
        accepted=self.goal_events.get(self.active,{}).get('accepted')
        if (number is None or number in self.policy.dispatched or not accepted or
                self.active in self.invalid_action_ids or
                self.status.get(self.active) not in (1,2) or
                'result' in self.goal_events.get(self.active,{})):
            return False,None
        if not 0 <= self.sim-accepted['sim_s'] <= windows[number]:
            return False,accepted
        predecessors=[event['result'] for event in self.goal_events.values()
                     if 'result' in event and event['result']['stage']==accepted['stage']-1
                     and event['result']['sim_s']<=accepted['sim_s']
                     and event['result']['status']=='SUCCEEDED'
                     and event['result']['error_code']==0]
        if len(predecessors)!=1:
            return False,accepted
        if number in (3,7):
            if not self.fresh_active_plan(number):
                return False,accepted
        return True,accepted

    def coordinate(self, context, reason):
        self.active_safety_ok=False
        now=time.monotonic_ns()
        if self.native_poll.take(now):
            self.native_state=self.native_fence.read(now,self.sim,independent=True)
        state=self.native_state
        now=time.monotonic_ns()
        if not (self.folder/'mission-authorized.json').is_file() or not self.native_fence.warmed:
            return
        if state and not 0<=now-state['sample_wall_ns']<=400_000_000:
            state=None
        if state and state['fenced']:
            self.lease_open_sim=None
            if (self.motion_phase=='parked' and state['stationary'] and state['acknowledged'] and
                    not state['lease_valid'] and not state['pending'] and not state['in_flight']):
                self.motion_phase=None
        if self.mailbox and state and state['request_id']==self.mailbox[0]:
            if self.mailbox[1]=='open' and state['result']=='opened':
                self.lease_open_sim=state['sim_s']
                self.motion_ack=self.mailbox[0]
                self.motion_epoch=state['epoch']
                self.motion_phase='lease_open'
            if self.mailbox[1]=='renew' and state['result']=='renewed' and self.motion_phase=='lease_open':
                self.motion_ack=self.mailbox[0]
                self.motion_epoch=state['epoch']
            if self.mailbox[1]=='outbound' and state['result']=='accepted':
                self.motion_ack=self.mailbox[0]
                self.motion_epoch=state['epoch']
                self.motion_phase='moving'
            if state['result']!='dispatch_pending':
                self.mailbox=None
        # A control request still awaiting native consumption must not be overwritten
        # except by fencing on loss. Acknowledged motion is tracked independently of plans.
        outstanding=bool(self.mailbox and self.mailbox[1] in ('outbound','open'))
        physical=self.physical_context
        nav_ok=self.queries.all_active(now)
        has_motion=bool(state and state['in_flight'])
        pending_motion=bool(self.policy.pending or (self.mailbox and self.mailbox[1]=='outbound'))
        preparing=self.motion_phase=='lease_open'
        busy=has_motion or pending_motion or (self.motion_ack is not None and not preparing)
        if state and self.active_obstacle_number and state['columns'][str(self.active_obstacle_number)]['state']=='SUCCESS':
            self.motion_ack=None
            self.motion_epoch=None
            self.motion_phase='parked'
            self.active_obstacle_number=None
            self.active_obstacle_goal=None
            busy=False
        if (state is None or not state['healthy'] or state['failure'] or
                not valid_speed(physical) or not nav_ok):
            if busy and self.motion_outage_wall is None:
                self.motion_outage_wall=now
            self.fence_required=True
        snapshot,why=self.snapshot(context) if context else (None,reason)
        if busy and self.active_obstacle_goal:
            known=self.goal_events.get(self.active_obstacle_goal,{})
            same=(self.active==self.active_obstacle_goal and self.status.get(self.active) in (1,2)
                  and 'result' not in known and self.active not in self.invalid_action_ids)
            if not same and self.active_obstacle_number==3:
                completed=known.get('result')
                current=self.goal_events.get(self.active,{})
                accepted=current.get('accepted',{})
                if accepted.get('stage')==3 and self.status.get(self.active) in (1,2):
                    handoff=column3_handoff(self.physical_context,snapshot,self.active_obstacle_goal,
                                            completed,self.status.get(self.active))
                    same=handoff in ('wait','adopt')
                    if same:
                        self.artifact('column3_goal_handoff',mode=handoff,
                            old_goal=self.active_obstacle_goal,new_goal=self.active,
                            completed=completed,accepted=accepted)
            nav_valid=(snapshot is not None and 0<=self.sim-snapshot.plan_stamp_s<=.5)
            odom_only=(why=='odom_tf_projection_lag' and self.active_obstacle_number==4
                       and self.motion_ack is not None and
                       odom_projection_lag(self.sim,now,self.ingress.bounds,physical))
            gap=(why in PROJECTION or odom_only or snapshot is not None and not nav_valid)
            if not same or not (nav_valid or gap):
                self.fence_required=True
                if self.motion_outage_wall is None:
                    self.motion_outage_wall=now
            proof=authorized_motion(state,self.active_obstacle_number,self.motion_epoch,same,
                                    valid_speed(physical),nav_ok,pending_motion)
            if preparing:
                accepted=self.goal_events.get(self.active_obstacle_goal,{}).get('accepted',{})
                action_current=(self.active==self.active_obstacle_goal and
                    self.status.get(self.active) in (1,2) and 'result' not in
                    self.goal_events.get(self.active_obstacle_goal,{}) and
                    self.active not in self.invalid_action_ids and
                    accepted.get('stage')=={3:2,4:5,7:7}.get(self.active_obstacle_number))
                plan_current=(self.active_obstacle_number==4 or self.fresh_active_plan(self.active_obstacle_number))
                proof=bool(action_current and plan_current and nav_ok and valid_speed(physical) and state and
                    state['healthy'] and not state['failure'] and not state['physical_fault'] and
                    state['epoch']==self.motion_epoch and state['request_id']==self.motion_ack and
                    state['result'] in ('opened','renewed') and state['lease_valid'] and not state['fenced'] and
                    state['stationary'] and not state['pending'] and not state['in_flight'] and
                    all(c['stationary'] and c['state'] in ('WAITING','SUCCESS')
                        for c in state['columns'].values()) and self.motion_outage_wall is None)
            if not self.fence_required and (gap or self.motion_ack is not None) and not proof:
                self.fence_required=True
                if self.motion_outage_wall is None:
                    self.motion_outage_wall=now
            self.active_safety_ok=proof and not self.fence_required
            projection=(why if snapshot is None else 'stale_plan') if gap and proof and not self.fence_required else None
            if projection!=self.projection_gap:
                self.artifact('projection_mode',gap=projection,native=state,goal=self.active_obstacle_goal,
                              navigation_healthy=nav_ok,physical=physical if odom_only else None)
                self.projection_gap=projection
        elif context is None and reason not in PROJECTION:
            self.fence_required=True
        if self.fence_required:
            if state and not state['fenced'] and (self.mailbox is None or self.mailbox[1]!='fence'):
                self.write_native(state,'fence')
            if (not busy and self.motion_outage_wall is None and state and
                    state['acknowledged'] and state['fenced'] and state['stationary'] and
                    not state['lease_valid'] and not state['pending'] and not state['in_flight'] and
                    nav_ok and not outstanding):
                self.fence_required=False
                if self.motion_phase=='lease_open':
                    self.motion_ack=None
                    self.motion_epoch=None
                    self.motion_phase=None
                    self.active_obstacle_goal=None
                    self.active_obstacle_number=None
            else:
                return
        if self.mailbox or not state:
            return
        dispatch_snapshot=self.snapshot(context)[0] if context else None
        eligible,goal_state=self.goal_event_eligible(state,physical,nav_ok,now,dispatch_snapshot)

        if state['fenced']:
            if not busy and eligible and state['acknowledged'] and state['stationary']:
                number=next(n for n,stage in {3:2,4:5,7:7}.items()
                            if self.goal_events.get(self.active,{}).get('accepted',{}).get('stage')==stage)
                self.active_obstacle_goal=self.active
                self.active_obstacle_number=number
                self.motion_phase='opening'
                self.write_native(state,'open')
                self.last_lease=now
            return
        if not busy and not eligible:
            self.write_native(state,'fence')
            return
        if not state['lease_valid']:
            return
        if now-self.last_lease>=40_000_000:
            self.write_native(state,'renew')
            self.last_lease=now
            return
        if (not busy and eligible and self.lease_open_sim is not None
                and state['sim_s']-self.lease_open_sim>=.25):
            # The accepted mission stage selects one approved column. Native Start
            # independently verifies swept clearance in Gazebo before motion.
            number=next(n for n,stage in {3:2,4:5,7:7}.items()
                        if self.goal_events.get(self.active,{}).get('accepted',{}).get('stage')==stage)
            rid=self.policy.next_id
            self.policy.next_id+=1
            self.policy.pending=(rid,number,'outbound')
            self.active_obstacle_goal=self.active
            self.active_obstacle_number=number
            self.motion_ack=None
            self.motion_epoch=None
            self.motion_phase='outbound_pending'
            self.write_native(state,'outbound',number,rid)
            self.artifact('goal_event_trigger',goal=self.active,column=number,accepted_sim_s=goal_state['sim_s'],
                          elapsed_sim_s=self.sim-goal_state['sim_s'],plan_projection='required' if number in (3,7) else 'optional')
            if snapshot is not None and self.costmap_sample and 0<=self.sim-self.costmap_sample[0]/1e9<=.5:
                self.trial=Trial(number,self.active,
                    PathRecord(round(snapshot.plan_stamp_s*1e9),self.active,footprint(snapshot.remaining_path)),
                    self.costmap_sample[1],physical[f'column{number}_xy'])
            else:
                self.artifact('causal_baseline_unverified',goal=self.active,column=number,
                              plan_projection='unavailable',reason=why)

    def await_ready(self):
        deadline=time.monotonic()+75
        initial_sim=None
        last_reason=''
        while time.monotonic()<deadline:
            self.loop()
            self.queries.poll(time.monotonic_ns())
            nav_ready,reason=self.navigation_observations_ready()
            if reason!=last_reason:
                print('readiness',round(self.sim,3),reason,flush=True)
                last_reason=reason
            if nav_ready and initial_sim is None:
                initial_sim=self.sim
            elif not nav_ready:
                initial_sim=None
            if (nav_ready and initial_sim is not None and self.sim-initial_sim>=2. and
                    self.map_advancing and self.queries.all_active(time.monotonic_ns())):
                atomic_json(self.folder/'startup.ready',dict(sim_s=self.sim,wall_ns=time.monotonic_ns(),
                    lifecycle={key:label for key,(_,label) in self.queries.health.items()},
                    scan_count=self.count['/scan'],ros_navigation_tf_ready=True,
                    experimental_projection_available=self.frame_freshness.last is not None))
                return None,None
        raise RuntimeError('Readiness timeout: '+last_reason+' lifecycle='+str(self.queries.health)
                           +' pending='+str(list(self.queries.pending))+' map_advancing='+str(self.map_advancing))

    def close(self):
        self.evidence.close()


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path)
    args=parser.parse_args()
    rclpy.init()
    adapter=Adapter(args.folder,False)
    try:
        adapter.await_ready()
        while rclpy.ok():
            adapter.queries.poll(time.monotonic_ns())
            context,reason=adapter.loop()
            goal=adapter.goal_events.get(adapter.active,{}).get('accepted',{})
            if goal.get('stage') in (4,5,7) or adapter.trial is not None:
                adapter.poll_costmap()
            if adapter.trial is not None and adapter.projection_gap is None:
                snapshot,_=adapter.snapshot(context) if context else (None,reason)
                adapter.observe_trial(context,snapshot)
    except KeyboardInterrupt:
        pass
    finally:
        adapter.close()
        adapter.destroy_node()
        rclpy.try_shutdown()
