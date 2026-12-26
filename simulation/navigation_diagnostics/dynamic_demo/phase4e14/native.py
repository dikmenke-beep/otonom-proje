"""Read and verify current native fence evidence for dispatch-disabled runs."""
import json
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
