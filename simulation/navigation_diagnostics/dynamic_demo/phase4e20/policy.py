"""The approved exception applies only to an identified, accepted movement."""
from runtime_safety import valid_robot_speed

PROJECTION = frozenset({'missing_native_bracket','stale_native_bracket','world_odom_disagreement',
                        'plan_transform_invalid','stale_plan','no_fresh_common_tf_stamp'})


def authorized_motion(status, column, epoch, identity, physical, navigation, outstanding):
    return bool(physical and navigation and identity and status and
                status['epoch']==epoch and status['healthy'] and not status['failure'] and
                not status['physical_fault'] and status['lease_valid'] and not status['fenced'] and
                status['in_flight'] and not status['pending'] and not outstanding and
                status['columns'][str(column)]['state']=='MOVING' and
                all(k==str(column) or v['stationary'] for k,v in status['columns'].items()))


def valid_speed(context):
    return bool(context and not context['paused'] and valid_robot_speed(context['vel']))


def preflight_ready(context, native, navigation, mailbox_present, warmed):
    """Positive authorization proof while the robot and cylinders are uncommanded."""
    return bool(navigation and not mailbox_present and warmed and native and
                native['epoch']==1 and native['acknowledged'] and native['fenced'] and
                not native['lease_valid'] and native['stationary'] and native['healthy'] and
                native['request_id']==0 and not (native['failure'] or native['pending'] or
                native['in_flight'] or native['physical_fault']) and
                all(c['state']=='WAITING' and c['stationary'] for c in native['columns'].values()))


def trigger_opportunity(policy, snapshot):
    """Preview the existing trigger without consuming its one-shot request."""
    if snapshot is None or snapshot.stage!=5:
        return False, 'unrelated_stage_or_no_snapshot'
    from copy import copy
    request,reason=copy(policy).decide(snapshot)
    return request is not None,reason
