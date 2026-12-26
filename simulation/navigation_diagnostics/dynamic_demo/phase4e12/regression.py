import json
from pathlib import Path
import tempfile
import sys
from native import DiagnosticFence

def main(output):
    with tempfile.TemporaryDirectory() as temp:
        p=Path(temp)
        f=DiagnosticFence(p)
        raw=dict(boot='boot',epoch=1,sequence=10,sim_s=1.,sample_wall_ns=1_000_000_000,
                 request_id=0,fenced=1,acknowledged=1,stationary=1,healthy=1,failure=0,
                 pending=0,in_flight=0,lease_valid=0,physical_fault='',
                 columns={n:dict(state='WAITING',velocity_mps=0.,stationary=1) for n in ('3','4','7')})
        def read(**changes):
            (p/'native-status.json').write_text(json.dumps(raw | changes))
            return f.read(1_010_000_000,1.)
        status=read()
        def decide(s,context=False,healthy=True):
            return f.policy.evaluate(context_valid=context,context_age_ns=620_000_000,
                status=s,expected_epoch=1,outstanding=False,navigation_healthy=healthy,contact_clear=True)
        recovered=decide(status,True)
        good=decide(status)
        (p/'request').touch()
        mailbox=read()
        (p/'request').unlink()
        checks=dict(stationary=good=='STATIONARY_DEGRADED_UNVERIFIED',recovered=recovered=='VALID_CONTEXT',
                    pending_mailbox_inhibits=mailbox is None,stale=read(sample_wall_ns=600_000_000) is None,
                    wrong_boot=read(boot='another',sequence=11) is None,
                    invalid_lease=read(lease_valid=1) is None,physical_failure=read(failure=1) is None,
                    navigation_guard=decide(status,healthy=False)=='CRITICAL_ABORT')
    report=dict(passed=all(checks.values()),checks=checks)
    output.write_text(json.dumps(report,indent=2)+'\n')
    print(report)
    raise SystemExit(not report['passed'])

if __name__=='__main__':
    main(Path(sys.argv[1]))
