"""Reconstruct the prior failure and exercise the bounded evidence interface."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
from time import monotonic
import sys

from evidence import Evidence
from runtime_safety import FrameFreshness, frame_outage, stale_heartbeat, common_transform_time

ROOT=Path(__file__).resolve().parents[1]


def rows(folder,name):
    with (folder/name).open() as f:
        return [json.loads(line) for line in f]


def main(output):
    source=ROOT/'phase4e5_evidence'/'g1-g2-diagnostic'
    abort=rows(source,'frame-outage.json')[0]
    h=abort['heartbeat']
    end=abort['supervisor_wall_ns']
    last=h['last_valid']
    begin=last['validated_wall_ns']
    def select(name,stamp):
        return [r for r in rows(source,name) if begin-300_000_000<=r[stamp]<=end]
    clock=[r for r in select('ros-index.jsonl','receipt_ns') if r['topic']=='/clock']
    frames=select('frame-validation.jsonl','wall_ns')
    ticks=[dict(source_sim_s=r['source_sim_s'],callback_wall_ns=r['receipt_ns']) for r in clock]
    gaps=[(b['receipt_ns']-a['receipt_ns'],b['source_sim_s']-a['source_sim_s']) for a,b in zip(clock,clock[1:])]
    worst=max(gaps,default=(0,0))
    analysis=dict(last=last,termination_wall_ns=end,heartbeat=h,clock=ticks,
        max_local_clock_gap_wall_s=worst[0]/1e9,corresponding_source_step_sim_s=worst[1],
        terminal_invalid_interval_wall_s=(end-begin)/1e9,
        events=[r for r in frames if not r['valid']],
        limitation='Archived indices timestamp callback entry rather than DDS publication or delivery. Native middleware and host scheduler traces are unavailable.')
    (output/'prior-timeline.json').write_text(json.dumps(analysis,indent=2)+'\n')
    gate=FrameFreshness()
    gate.validate(last,begin)
    entered=Event()
    release=Event()
    def slow_serializer(msg):
        entered.set()
        if not release.wait(2):
            raise RuntimeError('stress release not received')
        return msg
    with TemporaryDirectory(dir=output) as temp:
        writer=Evidence(Path(temp),slow_serializer)
        writer.submit('ros-index.jsonl',{'topic':'synthetic'},b'test')
        assert entered.wait(1)
        start=monotonic()
        for _ in range(100):
            writer.submit('frame-validation.jsonl',{'valid':True})
        enqueue=monotonic()-start
        release.set()
        writer.close()
    tests=dict(
        unchanged_accepted_registration=json.loads((ROOT/'phase4e5_evidence'/'offline-gate.json').read_text())['passed'],
        unchanged_native_suspension_gate=json.loads((ROOT/'phase4e2_evidence'/'heartbeat-fault'/'gate-summary.json').read_text())['passed'],
        captured_outage_still_rejects=frame_outage(end,last),
        captured_stale_clock=not 0<=h['wall_ns']-h['clock_receipt_ns']<=250_000_000,
        just_under_limit_valid=not frame_outage(begin+499_000_000,last),
        invalid_does_not_refresh=not gate.validate(None,end) and gate.last['validated_wall_ns']==begin,
        repeated_observation_does_not_refresh=not gate.validate(last,end),
        delayed_native_rejected=common_transform_time(17.9,17.77,17.9,{'odom':(17.9,0),'map':(17.9,0)}) is None,
        delayed_tf_rejected=common_transform_time(17.9,17.9,17.9,{'odom':(17.77,0),'map':(17.9,0)}) is None,
        stale_heartbeat_rejected=stale_heartbeat(h['wall_ns']+1_001_000_000,h),
        blocked_serialization_does_not_block_producer=enqueue<.05)
    result=dict(passed=all(tests.values()),checks=tests,blocked_writer_enqueue_wall_s=enqueue)
    (output/'offline-gate.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result))
    print('Archive clock gap, sim source step',worst[0]/1e9,worst[1])
    raise SystemExit(not result['passed'])


if __name__=='__main__':
    main(Path(sys.argv[1]))
