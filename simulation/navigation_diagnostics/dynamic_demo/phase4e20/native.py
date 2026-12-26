"""Read and verify current native fence evidence for dispatch-disabled runs."""
import json
from math import isfinite
from pathlib import Path
import sys
import time
from collections import deque

HERE = Path(__file__).resolve().parent
sys.path.append(str(HERE.parent/'phase4e9'))
sys.path.append(str(HERE.parent/'phase4e11'))
from continuation import Continuation, native_status
from startup import Startup


class DiagnosticFence:
    def __init__(self, folder, clock=time.monotonic_ns):
        self.folder=folder
        self.clock=clock
        self.samples=deque(maxlen=8)
        self.startup=Startup()
        self.warmed=False
        self.boot=None
        self.policy=Continuation()

    def read(self, now_ns, sim_s):
        try:
            row=json.loads((self.folder/'native-status.json').read_text())
            now_ns=max(now_ns,self.clock())
            if self.boot is None:
                self.boot=row['boot']
            if ((self.folder/'request').exists() or row['request_id'] != 0 or
                    row['epoch'] != 1 or not row['fenced'] or row['lease_valid'] or
                    row['pending'] or row['in_flight'] or row['failure'] or
                    not row['healthy'] or not row['stationary'] or not row['acknowledged'] or
                    any(x['state']!='WAITING' for x in row['columns'].values())):
                return None
            if self.samples and (row['boot']!=self.boot or row['sequence']<self.samples[-1]['sequence']):
                return None
            if not self.samples or row['sequence']>self.samples[-1]['sequence']:
                self.samples.append(row)
            if not 0<=now_ns-row['sample_wall_ns']<=400_000_000:
                return None
            for candidate in reversed(self.samples):
                verified=native_status(candidate,now_ns,sim_s,self.boot)
                if verified is not None:
                    if self.startup.ready(verified):
                        self.warmed=True
                    return verified
        except (OSError,ValueError,TypeError,KeyError,AttributeError):
            return None
        return None


class MissionFence(DiagnosticFence):
    """Read boot-bound native status; only the adapter authors requests."""
    def read(self, now_ns, sim_s, *, independent=False):
        row=None
        reason='native_status_missing_or_malformed'
        try:
            row=json.loads((self.folder/'native-status.json').read_text())
            now_ns=max(now_ns,self.clock())
            if self.boot is None:
                self.boot=row['boot']
            previous=self.samples[-1] if self.samples else None
            if row['boot']!=self.boot:
                reason='native_boot_mismatch'
            elif not 0<=now_ns-row['sample_wall_ns']<=400_000_000:
                reason='native_wall_age_outside_0_to_400_ms'
            elif previous and any(row[k]<previous[k] for k in
                                  ('sequence','epoch','request_id','sim_s','sample_wall_ns')):
                reason='native_observation_regressed'
            elif previous and row['sequence']==previous['sequence'] and row!=previous:
                reason='native_sequence_reused_with_changed_payload'
            elif native_status(row,now_ns,row['sim_s'],self.boot) is None:
                reason='native_status_schema_or_physical_consistency'
            else:
                if not previous or row['sequence']>previous['sequence']:
                    self.samples.append(row)
                # Native authority proof has its own monotonic receipt bound
                # and sequence. Never use this snapshot as a ROS projection.
                if independent and self.warmed:
                    self.rejection=None
                    return row
                fields=('epoch','request_id','lease_valid','failure','healthy','physical_fault',
                        'stationary','pending','in_flight','acknowledged','fenced','columns')
                reason='native_ros_sim_delta_outside_minus_15_to_100_ms'
                for candidate in reversed(self.samples):
                    if any(candidate[k]!=row[k] for k in fields):
                        break
                    verified=native_status(candidate,now_ns,sim_s,self.boot)
                    if verified is not None:
                        if not self.warmed and self.startup.ready(verified):
                            self.warmed=True
                        self.rejection=None
                        return verified
        except (OSError,ValueError,TypeError,KeyError,AttributeError):
            pass
        self.rejection=dict(predicate=reason,native=row,wall_ns=now_ns,ros_sim_s=sim_s)
        return None


def mailbox_status(payload, state):
    """Correlate a mailbox request with the native authority, without ROS TF."""
    fields=payload.split()
    if len(fields)!=7:
        return False,'mailbox_field_count'
    try:
        boot,epoch,request,op,column,wall,sim=fields
        epoch,request,column,wall=int(epoch),int(request),int(column),int(wall)
        if min(epoch, request, wall)<=0 or not isfinite(float(sim)):
            return False,'mailbox_invalid_numbers'
    except (ValueError,OverflowError):
        return False,'mailbox_invalid_numbers'
    if (op,column) not in {('open',0),('renew',0),('fence',0),
                            ('outbound',3),('outbound',4),('outbound',7)}:
        return False,'mailbox_unapproved_operation'
    if state is None:
        return False,'mailbox_native_state_unverified'
    if boot!=state['boot']:
        return False,'mailbox_boot_mismatch'
    if epoch>state['epoch'] or (request>state['request_id'] and epoch!=state['epoch']):
        return False,'mailbox_unacknowledged_epoch_mismatch'
    return request>state['request_id'],None


def fence_ack_status(payload, state):
    """Require a fresh caller-validated native sample for this exact fence ID."""
    fields=payload.split()
    if len(fields)!=7:
        return False,'mailbox_field_count'
    try:
        boot,epoch,request,operation,column,wall,sim=fields
        epoch,request,column,wall=int(epoch),int(request),int(column),int(wall)
        if operation!='fence' or column!=0 or min(epoch,request,wall)<=0 or not isfinite(float(sim)):
            return False,'mailbox_invalid_fence'
    except (ValueError,OverflowError):
        return False,'mailbox_invalid_fence'
    if state is None:
        return False,'native_status_not_fresh'
    if boot!=state['boot']:
        return False,'native_boot_mismatch'
    if state['request_id']<request:
        return False,'awaiting_fence_request_consumption'
    if state['request_id']>request:
        return False,'fence_request_superseded'
    if state['epoch']<epoch:
        return False,'native_fence_epoch_regressed'
    if state['failure'] or state['physical_fault'] or not state['healthy']:
        return False,'native_physical_health_failed'
    stationary=all(c['stationary'] and c['state'] in ('WAITING','SUCCESS')
                    for c in state['columns'].values())
    if (not state['fenced'] or not state['acknowledged'] or not state['stationary'] or
            state['lease_valid'] or state['pending'] or state['in_flight'] or not stationary):
        return False,'native_fence_not_settled'
    return True,None


def publish(folder,status,id,column,operation,sim_s,wall_ns):
    temporary=folder/'request.pending'
    temporary.write_text(f"{status['boot']} {status['epoch']} {id} {operation} {column} {wall_ns} {sim_s:.9f}\n")
    temporary.replace(folder/'request')
