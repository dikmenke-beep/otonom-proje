"""Replay frozen pre-motion registration over every archived exact-time pair."""
import csv
import json
from pathlib import Path
import sys

from registration import Registration, StationaryWindow, estimate
from runtime_safety import FrameFreshness, frame_outage, valid_robot_speed

ROOT=Path(__file__).resolve().parents[1]


def replay(output):
    result={}
    for name,start in (('4E2',21.32),('4E3',20.411),('4E4',20.337)):
        with (output/f'{name}-matched.csv').open() as f:
            rows=[{k:(v if k=='mode' else float(v)) for k,v in r.items()} for r in csv.DictReader(f)]
        window=StationaryWindow()
        registration=None
        anchor_stamp=None
        moving=[]
        for r in rows:
            s=r['sim_s']
            odom=(r['odom_x'],r['odom_y'])
            gz=(r['gazebo_x'],r['gazebo_y'])
            if registration is None and start-1.5<=s<start:
                registration=window.add(s,odom,r['odom_yaw_rad'],gz,r['gazebo_yaw_rad'],
                                        r['odom_v_mps'],r['odom_omega_rps'])
                if registration:
                    anchor_stamp=s
            if s>=start and registration is not None:
                pos,heading=registration.residual(odom,r['odom_yaw_rad'],gz,r['gazebo_yaw_rad'])
                moving.append((r['receipt_ns'],s,pos,heading))
        if not moving:
            result[name]={'pass':False}
            continue
        valid=[r for r in moving if r[2]<=.025 and r[3]<=.035]
        walls=[moving[0][0],*(r[0] for r in valid),moving[-1][0]]
        result[name]=dict(anchor_sim_s=anchor_stamp,registration=vars(registration),
                          samples=len(moving),valid=len(valid),max_position_m=max(r[2] for r in moving),
                          max_yaw_rad=max(r[3] for r in moving),
                          max_valid_pair_gap_wall_s=max(b-a for a,b in zip(walls,walls[1:]))/1e9,
                          pass_=len(valid)==len(moving))
    return result


def main(output):
    replay_result=replay(output)
    previous=json.loads((ROOT/'phase4e4_evidence'/'offline-gate.json').read_text())
    f=FrameFreshness()
    fresh=dict(pose_source_sim_s=2.,odom_source_sim_s=2.,transform_source_sim_s=2.)
    f.validate(fresh,100)
    anchor=estimate((0.,0.),0.,(-2.0115,-.5),0.)
    tests=dict(
        complete_available_trajectories=all(r.get('pass_',False) for r in replay_result.values()),
        accepted_tf_and_native_lease_regressions=previous['passed'] and json.loads(
            (ROOT/'phase4e2_evidence'/'heartbeat-fault'/'gate-summary.json').read_text())['passed'],
        planar_registration=anchor.point((.5,0.))==(-1.5114999999999998,-.5),
        rejects_genuine_offset=estimate((0.,0.),0.,(-2.03,-.5),0.) is None,
        rejects_genuine_rotation=estimate((0.,0.),.04,(-2.,-.5),0.) is None,
        invalid_numeric=estimate((float('nan'),0.),0.,(-2.,-.5),0.) is None,
        invalid_speed=not valid_robot_speed(float('inf')),
        known_rotation_valid=anchor.residual((0.,0.),1.,(-2.0115,-.5),1.)==(0.,0.),
        dynamic_mismatch_still_rejected=anchor.residual((1.,0.),0.,(-.98,-.5),0.)[0]>.025,
        stale_data_and_no_artificial_refresh=(not f.validate(fresh,300) and not f.validate(None,400)
                                              and frame_outage(500_000_101,f.last)))
    tests['planar_registration']=anchor.residual((.5,0.),0.,(-1.5115,-.5),0.)[0]<1e-12
    supported=json.loads((ROOT/'phase4e2_evidence'/'live-first'/'plans-around-column3.json').read_text())
    actions=[json.loads(l) for l in (ROOT/'phase4e2_evidence'/'live-first'/'mission-events.jsonl').open()]
    g2=next(e for e in actions if e['stage']==2 and e['kind']=='accepted')
    g1=next(e for e in actions if e['stage']==1 and e['kind']=='result')
    tests['unchanged_archived_goal_and_plan_identity']=(g1['status']=='SUCCEEDED' and g1['sim_s']<=g2['sim_s']
        and g2['sim_s']<=supported[0]['source_sim_s']<=g2['sim_s']+.5
        and supported[0]['target_map']==g2['target_map'])
    report=dict(passed=all(tests.values()),checks=tests,replay=replay_result,
        limitation='Exact source-time archive pairs with recorded ROS TF receipts. Native transport and executor receipt gaps are unavailable for all samples. No G4–G7 obstacle interaction was observed.')
    (output/'offline-gate.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))
    raise SystemExit(not report['passed'])


if __name__=='__main__':
    main(Path(sys.argv[1]))
