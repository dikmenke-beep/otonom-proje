"""Verify measured stationary integration data and native stopping behavior."""
import csv
import json
from math import hypot
from pathlib import Path
import sys
from xml.etree import ElementTree

import numpy as np
from nav_msgs.msg import OccupancyGrid
from rclpy.serialization import deserialize_message


def read_csv(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def main(d):
    result=json.loads((d/'adapter-summary.json').read_text())
    actions={r['action']:r for r in read_csv(d/'commands.csv')}
    tracking=read_csv(d/'tracking-3.csv')
    events=read_csv(d/'events-3.csv')
    brake_sim=float(actions['brake']['sim_s'])
    held_sim=float(next(r['sim_s'] for r in events if r['state']=='HELD'))
    brake_i=round(brake_sim*1000)
    held_i=round(held_sim*1000)
    before=tracking[brake_i-1]
    first=next(r for r in tracking[brake_i:held_i] if float(r['joint_mps'])<float(before['joint_mps'])-.00005)
    coast=float(tracking[held_i-1]['progress_m'])-float(before['progress_m'])
    active=np.array([float(r['joint_mps']) for r in tracking[brake_i-1:held_i]])
    peak=float(np.max(-np.diff(active))*1000)
    first_sim=float(first['sim_s'])
    first_trace=next(x for x in result['observed_controller_transitions'] if x['state']=='BRAKING')
    now=result['brake']
    ack={}
    for name,f in [('outbound',result['outbound']),('brake',now)]:
        a=result['acknowledgements'][str(f['id'])]
        ack[name]=dict(sim_s=a[0]-f['sim_s'],wall_s=(a[4]-f['wall_ns'])/1e9)
    budget=dict(ack=ack,command_to_first_actual_brake_sim_s=first_sim-now['sim_s'],
        command_to_observed_braking_wall_s=(first_trace['wall_ns']-now['wall_ns'])/1e9,
        brake_to_hold_sim_s=held_sim-brake_sim,braking_distance_m=coast,
        phase4d_08_budget_m=.08*.5+.08**2/.4,peak_brake_mps2=peak)
    topics=[json.loads(line) for line in (d/'ros-index.jsonl').read_text().splitlines()]
    native=[json.loads(line) for line in (d/'native-snapshots.jsonl').read_text().splitlines()]
    clock_delta=max(abs(p['sim']-p['stamp']) for p in native)
    stats_delta=max(abs(p['sim']-p['native_stats_s']) for p in native)
    map_rows=[r for r in topics if r['topic']=='/map']
    with (d/'ros-messages.cdr').open('rb') as data:
        m=map_rows[-1]
        data.seek(m['offset'])
        grid=deserialize_message(data.read(m['length']),OccupancyGrid)
    mapped=dict(width=grid.info.width,height=grid.info.height,resolution=float(grid.info.resolution),
                known_cells=sum(x>=0 for x in grid.data))
    roots=ElementTree.parse(d/'test_world.sdf')
    pose_rows=read_csv(d/'poses.csv')
    models={}
    for row in pose_rows:
        if row['kind']=='collision':
            models.setdefault(row['entity'],set()).add(tuple(row[f] for f in ('x','y','z')))
    stationary_count=sum(len(p)==1 for p in models.values())
    logs=[json.loads(line) for line in (d/'adapter-events.jsonl').read_text().splitlines()]
    refused={r['result'] for r in logs if r['kind']=='trigger_decision' and r['fixture']}
    raw_counts=result['counts']
    checks={
      'ros_gazebo_clocks_synchronized':clock_delta<=.10 and stats_delta<=.30 and result['clock_end_s']>result['clock_start_s'],
      'lidar_odom_tf_available':all(raw_counts.get(t,0)>2 for t in ('/scan','/odom','/tf')) and raw_counts['/tf_static']>=1,
      'online_map_generated':mapped['known_cells']>0,
      'global_and_local_costmaps_available': all(raw_counts.get('/'+k+'_costmap/costmap',0)>=1 and
           raw_counts.get('/'+k+'_costmap/costmap_updates',0)>=1 for k in ('local','global')),
      'nav2_and_collision_monitor_active':len(result['lifecycle'])==7 and all(v=='active' for v in result['lifecycle'].values()),
      'common_world_frame_consistent':result['world_pose_error_max_m']<=.025,
      'stationary_original_spawn_no_drive':result['nonzero_robot_commands']==0 and
          hypot(result['final_robot_xy'][0]+2,result['final_robot_xy'][1]+.5)<.02,
      'no_navigation_action_or_fixture_plan_published':result['no_actual_navigation_action'] and
          raw_counts.get('/plan',0)==0 and raw_counts.get('/navigate_to_pose/_action/status',0)==0,
      'nine_cylinders_and_only_fixture_mover':len(models)==9 and stationary_count==8 and
           len(roots.findall('.//visual/geometry/cylinder'))==9,
      'controller_ack_and_wire_deduplication':len(actions)==2 and result['duplicate_wire_rejected'] and
           [e['state'] for e in events]==['MOVING','BRAKING','HELD'],
      'stale_and_missing_input_gates':{'missing_or_stale_plan','invalid_pose'}<=refused and
           now['reason']=='stale_plan' and any(r['kind']=='fixture_expiry' and r['age_s']>.50 for r in logs),
      'latency_within_500ms_envelope':all(.0<=v['wall_s']<=.50 and 0<=v['sim_s']<=.50 for v in ack.values())
            and 0<=budget['command_to_first_actual_brake_sim_s']<=.50
            and 0<=budget['command_to_observed_braking_wall_s']<=.50,
      'stopping_within_approved_model':.195<=peak<=.205 and coast<=.0162 and held_sim-brake_sim<=.403,
      'no_unintended_contact':all('ground_plane' in r['other']+r['collision'] and '/burger/' in r['other']+r['collision']
                                  for r in read_csv(d/'contacts.csv')),
      'all_processes_exited_cleanly':all(line.split()[-1]=='0' for line in (d/'shutdown.txt').read_text().splitlines()),
    }
    report=dict(checks=checks,stationary_pass=all(checks.values()),latency_and_stop=budget,mapped=mapped,
                max_ros_gz_pose_clock_delta_s=clock_delta,max_ros_gz_stats_clock_delta_s=stats_delta,
                input_evidence=result,live_replanning_verified=False)
    (d/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k!='input_evidence'},indent=2))
    raise SystemExit(not report['stationary_pass'])


if __name__=='__main__':
    main(Path(sys.argv[1]))
