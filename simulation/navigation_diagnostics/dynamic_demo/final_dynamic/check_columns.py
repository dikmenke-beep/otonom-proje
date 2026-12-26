from pathlib import Path
from types import SimpleNamespace
import sys
import time

sys.path.append(str(Path(__file__).resolve().parents[1]/'phase4e6'))
from live_trigger import Snapshot, Trigger
from adapter import Adapter

def eligible(column,stage,previous_stage,progress,path,sim=10.2,first=10.05,plan_ok=True):
    obj=SimpleNamespace(active=f'g{stage}',sim=sim,policy=Trigger(),fresh_active_plan=lambda number:plan_ok,
        invalid_action_ids=set(),status={f'g{stage}':2},
        goal_events={f'g{stage}':{'accepted':{'stage':stage,'sim_s':10.0}},
                     f'g{previous_stage}':{'result':{'stage':previous_stage,'sim_s':9.9,
                        'status':'SUCCEEDED','error_code':0}}})
    state={'healthy':1,'failure':0,'physical_fault':'','fenced':1,'lease_valid':0,
        'pending':0,'in_flight':0,'stationary':1,
        'columns':{str(n):{'state':'SUCCESS' if n==3 and column>3 else 'WAITING',
                           'stationary':1} for n in (3,4,7)}}
    physical={'paused':False,'vel':.05,'pose_receipt_wall_ns':1000,'odom_receipt_wall_ns':1000}
    snap=Snapshot(sim,True,False,stage,f'g{stage}',f'g{previous_stage}',previous_stage,
        'SUCCEEDED',0,progress,True,(-2.,-.5),sim-.01,.05,f'g{stage}',sim-.01,first,
        (1.,1.),path,{3:'WAITING',4:'WAITING',7:'WAITING'})
    return Adapter.goal_event_eligible(obj,state,physical,True,1001,snap)[0]

checks={
 'column3_early_goal_event':eligible(3,2,1,.05,((-2.,-.5),(.91,-2.22))),
 'column3_late_stage_blocked':not eligible(3,2,1,.05,((-2.,-.5),(.91,-2.22)),sim=10.8),
 'column7_fresh_action_plan':eligible(7,7,6,.2,((-2.,-1.),(-.5,-1.))),
 'column7_missing_fresh_plan_blocked':not eligible(7,7,6,.2,((-2.,.5),(-.5,.5)),plan_ok=False),
 'column4_goal_event_retained':eligible(4,5,4,1.0,((-2.,-.5),(.5724,1.6779))),
}
from rosgraph_msgs.msg import Clock
from builtin_interfaces.msg import Time as RosTime
from nav_msgs.msg import OccupancyGrid, Odometry
from map_msgs.msg import OccupancyGridUpdate
from sensor_msgs.msg import LaserScan
now=time.monotonic_ns()
def stamped(message,sec=10):
    message.header.stamp=RosTime(sec=sec,nanosec=0)
    return message
clock=Clock(); clock.clock=RosTime(sec=10,nanosec=0)
odom=stamped(Odometry()); odom.header.frame_id='odom'
scan=stamped(LaserScan())
grid=stamped(OccupancyGrid()); grid.data=[0]; grid.info.width=1; grid.info.height=1
global_grid=stamped(OccupancyGrid(),sec=1); global_grid.data=[0]; global_grid.info.width=1; global_grid.info.height=1
local_grid=stamped(OccupancyGrid(),sec=1); local_grid.data=[0]; local_grid.info.width=1; local_grid.info.height=1
messages={'/clock':(now,clock),'/scan':(now,scan),'/odom':(now,odom),
          '/map':(now,grid),'/global_costmap/costmap':(now,global_grid),'/local_costmap/costmap':(now,local_grid)}
fake=SimpleNamespace(messages=messages,sim=10.,buffer=SimpleNamespace(lookup_transform=lambda *_:object()))
for kind in ('global','local'):
    update=OccupancyGridUpdate(); update.header.frame_id=''
    # The grid fixture uses an empty frame, so this exercises update freshness
    # while preserving the production frame-match predicate.
    update.header.stamp=RosTime(sec=10,nanosec=0)
    fake.messages[f'/{kind}_costmap/costmap_updates']=(now,update)
nav_ready,nav_reason=Adapter.navigation_observations_ready(fake)
checks['ros_navigation_readiness_independent_of_projection']=nav_ready and nav_reason=='ok'
messages['/odom']=(now-500_000_000,stamped(Odometry()))
checks['stale_navigation_odometry_receipt_fails_closed']=not Adapter.navigation_observations_ready(fake)[0]
messages['/odom']=(now,stamped(Odometry()))
messages['/odom']=(now,stamped(Odometry()))
for kind,stamp in (('global',8),('local',8.5)):
    update=OccupancyGridUpdate(); update.header.frame_id=''; update.header.stamp=RosTime(sec=stamp,nanosec=0)
    fake.messages[f'/{kind}_costmap/costmap_updates']=(now,update)
checks['fresh_costmap_update_satisfies_existing_age_limit']=Adapter.navigation_observations_ready(fake)[0]
for kind in ('global','local'):
    update=OccupancyGridUpdate(); update.header.frame_id=''; update.header.stamp=RosTime(sec=10,nanosec=10_000_000)
    fake.messages[f'/{kind}_costmap/costmap_updates']=(now,update)
checks['clock_transport_skew_within_15ms_is_aligned']=Adapter.navigation_observations_ready(fake)[0]
for kind in ('global','local'):
    update=OccupancyGridUpdate(); update.header.frame_id=''; update.header.stamp=RosTime(sec=10,nanosec=16_000_000)
    fake.messages[f'/{kind}_costmap/costmap_updates']=(now,update)
checks['costmap_timestamp_beyond_alignment_bound_fails_closed']=not Adapter.navigation_observations_ready(fake)[0]
for kind,stamp in (('global',7.49),('local',8.49)):
    update=OccupancyGridUpdate(); update.header.frame_id=''; update.header.stamp=RosTime(sec=stamp,nanosec=0)
    fake.messages[f'/{kind}_costmap/costmap_updates']=(now,update)
checks['stale_costmap_update_fails_closed']=not Adapter.navigation_observations_ready(fake)[0]
print({'passed':all(checks.values()),'checks':checks})
raise SystemExit(not all(checks.values()))
