"""Environment-only trigger policy. A future adapter must supply verified inputs."""
from dataclasses import dataclass
import json
from math import hypot, isfinite
from pathlib import Path

from runtime_safety import valid_robot_speed

CONFIG = json.loads((Path(__file__).resolve().parents[1]/'phase4d'/'experiment.json').read_text())['columns']
STAGES = {2: 3, 5: 4, 7: 7}
PLAN_WINDOWS = {3: .55, 4: .30, 7: .70}


@dataclass(frozen=True)
class Snapshot:
    sim_s: float
    clock_fresh: bool
    paused: bool
    stage: int
    active_uuid: str
    predecessor_uuid: str
    predecessor_goal: int
    predecessor_status: str
    predecessor_error_code: int
    stage_progress_m: float
    frame_verified: bool
    robot_xy: tuple[float, float]
    robot_stamp_s: float
    robot_speed_mps: float
    plan_uuid: str
    plan_stamp_s: float
    first_plan_s: float
    target_xy: tuple[float, float]
    remaining_path: tuple[tuple[float, float], ...]
    states: dict[int, str]


def distance(point, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    square = dx*dx+dy*dy
    u = ((point[0]-a[0])*dx+(point[1]-a[1])*dy)/square if square else 0
    u = max(0., min(1.,u))
    return hypot(point[0]-a[0]-u*dx,point[1]-a[1]-u*dy)


def intersects(a,b,c,d):
    def side(p,q,r):
        return (q[0]-p[0])*(r[1]-p[1])-(q[1]-p[1])*(r[0]-p[0])
    return side(a,b,c)*side(a,b,d)<0 and side(c,d,a)*side(c,d,b)<0


class Trigger:
    """Fail-closed policy with an explicit single outstanding command."""
    def __init__(self):
        self.last_time = -1.
        self.dispatched = set()
        self.pending = None
        self.next_id = 1
        self.rejected = False

    def decide(self, s):
        if not isfinite(s.sim_s) or s.sim_s < self.last_time:
            self.rejected=True
            return None,'clock_regression'
        self.last_time=s.sim_s
        if (self.rejected or not s.clock_fresh or s.paused or self.pending is not None or
            set(s.states)!={3,4,7} or set(s.states.values())-{'WAITING','MOVING','BRAKING','HELD','SUCCESS'}):
            return None,'disabled_or_waiting'
        number=STAGES.get(s.stage)
        if number is None or number in self.dispatched:
            return None,'unrelated_stage_or_duplicate'
        if (not s.active_uuid or not s.predecessor_uuid or s.predecessor_uuid==s.active_uuid or
            s.predecessor_goal!=s.stage-1 or s.predecessor_status!='SUCCEEDED' or s.predecessor_error_code!=0):
            return None,'predecessor_not_confirmed'
        if s.states[number]!='WAITING' or any(v in {'MOVING','BRAKING','HELD'} for v in s.states.values()):
            return None,'sequence_busy'
        if (not s.frame_verified or not 0<=s.sim_s-s.robot_stamp_s<=.10 or
            not valid_robot_speed(s.robot_speed_mps) or not all(map(isfinite,s.robot_xy))):
            return None,'invalid_pose'
        if (s.plan_uuid!=s.active_uuid or not 0<=s.sim_s-s.plan_stamp_s<=.5 or
            not 0<=s.sim_s-s.first_plan_s<=PLAN_WINDOWS[number] or s.first_plan_s>s.plan_stamp_s or
            len(s.remaining_path)<2 or not all(isfinite(q) for p in (*s.remaining_path,s.target_xy) for q in p)):
            return None,'missing_or_stale_plan'
        if hypot(s.remaining_path[-1][0]-s.target_xy[0],s.remaining_path[-1][1]-s.target_xy[1])>.12:
            return None,'plan_target_mismatch'
        column=CONFIG[str(number)]
        start,end=column['start'],column['end']
        v=column['speed_mps']
        envelope=max(.50,.456+(v+.10)*.50+v*v/.4+.10*v/.20)
        if distance(s.robot_xy,start,end)<envelope:
            return None,'unsafe_remaining_sweep'
        segments=list(zip(s.remaining_path,s.remaining_path[1:]))
        if number==3 and not 0<=s.stage_progress_m<=.10:
            return None,'early_column3_window_closed'
        if number in (4,7) and min(distance(end,a,b) for a,b in segments)>.30:
            return None,'no_remaining_path_interaction'
        if number==7 and not any(intersects((-1.1,0.),end,a,b) for a,b in segments):
            return None,'remaining_plan_misses_passage'
        command=(self.next_id,number,'outbound')
        self.next_id+=1
        self.pending=command
        return command,'proposed'

    def acknowledge(self, command_id, result):
        if self.pending is None or self.pending[0]!=command_id:
            self.rejected=True
            raise ValueError('Unexpected command acknowledgement')
        _,number,_=self.pending
        if result=='accepted':
            self.dispatched.add(number)
        elif result not in ('safety_not_clear','busy'):
            self.rejected=True
        self.pending=None


def publish_request(path, request):
    """For a future single-writer adapter; the Gazebo supervisor has final authority."""
    path=Path(path)
    pending=path.with_suffix('.pending')
    pending.write_text('{} {} {}\n'.format(*request))
    pending.replace(path)
