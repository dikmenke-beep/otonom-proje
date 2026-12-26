"""The approved exception applies only to an identified, accepted movement."""
from runtime_safety import valid_robot_speed

PROJECTION = frozenset({'missing_native_bracket','stale_native_bracket','world_odom_disagreement',
                        'plan_transform_invalid','stale_plan'})


def authorized_motion(status, column, epoch, identity, physical, navigation, outstanding):
    return bool(physical and navigation and identity and status and
                status['epoch']==epoch and status['healthy'] and not status['failure'] and
                not status['physical_fault'] and status['lease_valid'] and not status['fenced'] and
                status['in_flight'] and not status['pending'] and not outstanding and
                status['columns'][str(column)]['state']=='MOVING' and
                all(k==str(column) or v['stationary'] for k,v in status['columns'].items()))


def valid_speed(context):
    return bool(context and not context['paused'] and valid_robot_speed(context['vel']))
