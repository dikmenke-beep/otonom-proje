"""Offline fixtures for action UUID and grid attribution; publishes no ROS data."""
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace as S

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'phase4d'))
from causal import PathRecord, Trial, footprint, lethal_grid, make_candidate
from mission_events import observed_mission_class
from handoff import column3_handoff


class Future:
    def __init__(self,value):
        self.value=value

    def result(self):
        return self.value

    def done(self):
        return True

    def add_done_callback(self,callback):
        callback(self)


class BaselineFixture:
    def __init__(self,_):
        self.latest={'/clock':S(clock=S(sec=8,nanosec=0))}
        self.action=S(send_goal_async=lambda *_:Future(S(accepted=True,goal_id=S(uuid=list(range(16))))))

    def navigate(self,label,x,y,yaw):
        self.action.send_goal_async(S())
        self.result=Future(S(status=4,result=S(error_code=0)))


def check():
    with TemporaryDirectory() as d:
        client=observed_mission_class(BaselineFixture,d)(None)
        client.navigate('4',.1,1.2,0)
        records=[json.loads(line) for line in (Path(d)/'mission-events.jsonl').read_text().splitlines()]
    check={'accepted_uuid_and_result':len(records)==2 and records[0]['uuid']==records[1]['uuid']
           and records[0]['kind']=='accepted' and records[1]['status']=='SUCCEEDED'}
    def grid(origin,data):
        return S(info=S(origin=S(position=S(x=origin,y=0.),orientation=S(x=0.,y=0.,z=0.,w=1.)),
                         resolution=.05,width=3),data=data)
    anchor=lambda points:points
    before=lethal_grid(grid(0.,[100,0,0]),anchor)
    shifted=lethal_grid(grid(-.05,[0,100,0]),anchor)
    assert before==shifted
    check['rolling_origin_world_cell_equivalence']=before==shifted
    path=((-0.25,.025),(.4,.025))
    old=PathRecord(100,'abcd',footprint(path))
    trial=Trial(4,'abcd',old,before,(.5,.5),motion_ns=120,scan_ns=130,mark_ns=140,blocked=frozenset({(4,0)}))
    check['same_goal_newly_obstructed_then_avoided']=make_candidate(trial,150,'abcd',
             ((-.25,.3),(.4,.3)))=='candidate_obstacle_driven_replan'
    check['ordinary_periodic_path_blocked']=make_candidate(trial,150,'abcd',path)=='subsequent_path_still_blocked'
    check['different_goal_rejected']=make_candidate(trial,150,'ef01',path)=='different_goal'
    check['replan_before_marking_rejected']=make_candidate(trial,135,'abcd',path)=='no_causal_order'
    c=dict(paused=False,vel=.02,sim=8.1)
    completed=dict(uuid='g2',stage=2,status='SUCCEEDED',error_code=0,sim_s=8.)
    check['column3_confirmed_bounded_handoff']=column3_handoff(c,None,'g2',completed,4)=='wait'
    check['column3_missing_fresh_context_brakes']=column3_handoff(None,None,'g2',completed,4)=='brake'
    check['column3_expired_handoff_brakes']=column3_handoff(dict(c,sim=8.4),None,'g2',completed,4)=='brake'
    approved=S(stage=3,predecessor_uuid='g2',sim_s=8.2,plan_stamp_s=8.18)
    check['column3_live_g3_plan_adopted']=column3_handoff(c,approved,'g2',completed,4)=='adopt'
    return check


if __name__=='__main__':
    checks=check()
    Path(sys.argv[1]).write_text(json.dumps(checks,indent=2)+'\n')
    print(checks)
    raise SystemExit(not all(checks.values()))
