"""Authorization decisions for a mission supervisor reading coherent native status."""
from math import isfinite

STATIONARY = {'WAITING', 'HELD', 'SUCCESS'}
PHYSICAL = STATIONARY | {'MOVING', 'BRAKING', 'FAILURE'}
FRAME_LIMIT_NS = 500_000_000


def native_status(raw, now_ns, sim_s, boot, sequence_floor=0):
    """Return a verified snapshot or None. Freshness uses both clock domains."""
    try:
        stamp, wall = raw['sim_s'], raw['sample_wall_ns']
        if (not boot or raw['boot'] != boot or type(raw['sequence']) is not int or
                raw['sequence'] < sequence_floor or raw['sequence'] <= 0 or
                type(wall) is not int or not 0 <= now_ns-wall <= 400_000_000 or
                not isfinite(stamp) or not isfinite(sim_s) or not -.015 <= sim_s-stamp <= .10 or
                type(raw['epoch']) is not int or raw['epoch'] <= 0 or
                type(raw['request_id']) is not int or raw['request_id'] < 0):
            return None
        if any(type(raw[k]) is not int or raw[k] not in (0,1) for k in
               ('healthy','failure','in_flight','pending','stationary','fenced','acknowledged','lease_valid')):
            return None
        if set(raw['columns']) != {'3','4','7'} or not isinstance(raw['physical_fault'],str):
            return None
        columns = list(raw['columns'].values())
        for item in columns:
            if (item['state'] not in PHYSICAL or
                    type(item['stationary']) is not int or item['stationary'] not in (0,1)):
                return None
            if item['stationary'] and (item['state'] not in STATIONARY or
                    not isfinite(item['velocity_mps']) or abs(item['velocity_mps']) > .001):
                return None
            if raw['healthy'] and not isfinite(item['velocity_mps']):
                return None
        if (bool(raw['stationary']) != all(c['stationary'] for c in columns) or
                bool(raw['in_flight']) != any(c['state'] in {'MOVING','BRAKING'} for c in columns) or
                bool(raw['failure']) != any(c['state']=='FAILURE' for c in columns) or
                raw['healthy'] and raw['physical_fault'] or
                raw['fenced'] and raw['lease_valid'] or
                raw['acknowledged'] and not (
                    raw['fenced'] and raw['stationary'] and raw['healthy'] and
                    not (raw['pending'] or raw['in_flight'] or raw['failure']))):
            return None
    except (KeyError, TypeError, ValueError, OverflowError):
        return None
    return raw


class Continuation:
    def __init__(self):
        self.was_active = False

    def evaluate(self, *, context_valid, context_age_ns, status, expected_epoch,
                 outstanding, navigation_healthy, contact_clear):
        """No lease renewal, motion or rearm is implied by a decision."""
        if (not navigation_healthy or not contact_clear or status is None or
                not status['healthy'] or status['failure'] or status['physical_fault']):
            self.was_active = True
            return 'CRITICAL_ABORT'
        if not context_valid:
            self.was_active |= bool(outstanding or status['pending'] or status['in_flight'] or
                                    not status['stationary'])
        if self.was_active:
            if context_age_ns > FRAME_LIMIT_NS:
                return 'CRITICAL_ABORT'
            return 'ACTIVE_OUTAGE_HOLD' if status['in_flight'] or outstanding else 'CONTROLLED_HOLD'
        if context_valid:
            if any(c['state']=='HELD' for c in status['columns'].values()):
                return 'CONTROLLED_HOLD'
            return 'VALID_CONTEXT'
        if (status['epoch'] == expected_epoch and status['stationary'] and
                status['fenced'] and status['acknowledged'] and not status['lease_valid']):
            return 'STATIONARY_DEGRADED_UNVERIFIED'
        return 'CRITICAL_ABORT' if context_age_ns > FRAME_LIMIT_NS else 'AWAIT_FENCE'
