"""Bounded continuation of an already-started column 3 crossing."""
from runtime_safety import valid_robot_speed


def column3_handoff(context, snapshot, old_uuid, completed, action_status):
    if context is None or context['paused'] or not valid_robot_speed(context.get('vel')) or not completed or action_status!=4:
        return 'brake'
    if (completed['uuid']!=old_uuid or completed['stage']!=2 or
            completed['status']!='SUCCEEDED' or completed['error_code']!=0):
        return 'brake'
    if snapshot is not None and snapshot.stage==3 and snapshot.predecessor_uuid==old_uuid and (
            0<=snapshot.sim_s-snapshot.plan_stamp_s<=.5):
        return 'adopt'
    # The native capsule supervisor stays in force. This permits an existing
    # cross-goal movement to finish its short action handoff, never to start.
    if snapshot is None and 0<=context['sim']-completed['sim_s']<=.30:
        return 'wait'
    return 'brake'
