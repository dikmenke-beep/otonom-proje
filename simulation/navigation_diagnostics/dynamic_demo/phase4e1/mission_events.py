"""Future mission-client instrumentation. Importing this module sends no goals."""
import json
from pathlib import Path
import traceback

from action_msgs.msg import GoalStatus


class AcceptedGoalFeed:
    def __init__(self, action, owner):
        self.action=action
        self.owner=owner

    def __getattr__(self,name):
        return getattr(self.action,name)

    def send_goal_async(self, goal, *args, **kwargs):
        future=self.action.send_goal_async(goal,*args,**kwargs)
        self.owner.goal_request=future
        future.add_done_callback(self.owner.record_acceptance)
        return future


def observed_mission_class(baseline_class, directory):
    """Decorate the protected mission client in a future separately approved run."""
    feed=Path(directory)/'mission-events.jsonl'

    class ObservedMission(baseline_class):
        def __init__(self,node):
            super().__init__(node)
            self.action=AcceptedGoalFeed(self.action,self)

        def clock_s(self):
            stamp=self.latest['/clock'].clock
            return stamp.sec+stamp.nanosec*1e-9

        def emit(self,kind,**fields):
            with feed.open('a') as file:
                file.write(json.dumps(dict(kind=kind,sim_s=self.clock_s(),**fields))+'\n')

        def record_acceptance(self, future):
            if future is not self.goal_request or self.observed_uuid:
                return
            handle=future.result()
            if handle and handle.accepted:
                self.observed_uuid=bytes(handle.goal_id.uuid).hex()
                self.emit('accepted',uuid=self.observed_uuid,stage=self.observed_stage,
                          target_map=self.observed_target)

        def run(self,*args,**kwargs):
            try:
                return super().run(*args,**kwargs)
            except Exception:
                # Preserve the baseline mission behavior while retaining the
                # concrete Python call site for an otherwise opaque pybind
                # conversion error in mission.log.
                traceback.print_exc()
                raise

        def navigate(self,label,x,y,yaw):
            self.observed_uuid=None
            self.goal_request=None
            self.observed_stage=8 if label=='START' else int(label)
            self.observed_target=(x,y)
            self.result=None
            try:
                return super().navigate(label,x,y,yaw)
            finally:
                if self.goal_request is not None and self.goal_request.done():
                    self.record_acceptance(self.goal_request)
                if self.observed_uuid:
                    wrapped=self.result.result() if self.result is not None and self.result.done() else None
                    success=wrapped and wrapped.status==GoalStatus.STATUS_SUCCEEDED and wrapped.result.error_code==0
                    self.emit('result',uuid=self.observed_uuid,stage=self.observed_stage,
                              status='SUCCEEDED' if success else 'FAILED',
                              action_status=wrapped.status if wrapped else None,
                              error_code=int(wrapped.result.error_code) if wrapped else None)
    return ObservedMission
