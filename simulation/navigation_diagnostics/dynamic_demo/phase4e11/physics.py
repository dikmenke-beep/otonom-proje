"""One headless physics test of the new protocol with obstacle dispatch only."""
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from uuid import uuid4
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'phase4d'))
from run_test import prepare_world, PACKAGE
from startup import Startup
from handshake import loaded_library


def atomic(path,text):
    tmp=path.with_suffix('.pending')
    tmp.write_text(text)
    tmp.replace(path)


def test(folder):
    folder.mkdir(exist_ok=False)
    world=prepare_world(folder,'combined')
    root=ET.parse(world)
    world_elem=root.find('world')
    world_elem.find("./include[name='burger']/pose").text='-2.0 -0.5 0.01 0 0 0'
    plugin=world_elem.find("./plugin[@filename='libcolumn_motion.so']")
    ET.SubElement(plugin,'status_path').text=str(folder/'native-status.json')
    ET.SubElement(plugin,'diagnostics_path').text=str(folder/'freshness.jsonl')
    box=ET.fromstring("""<model name="test_block"><static>true</static>
      <pose>1.0 -1.7 0.25 0 0 0</pose><link name="link"><collision name="box">
      <geometry><box><size>0.12 0.12 0.40</size></box></geometry>
      </collision></link></model>""")
    world_elem.append(box)
    root.write(world,encoding='utf-8',xml_declaration=True)
    env=os.environ | dict(GZ_PARTITION='phase4e9-'+uuid4().hex,
        GZ_SIM_RESOURCE_PATH=str(PACKAGE/'models'),
        GZ_SIM_SYSTEM_PLUGIN_PATH=str(HERE/'build'),LIBGL_ALWAYS_SOFTWARE='1',
        GALLIUM_DRIVER='llvmpipe',LP_NUM_THREADS='2')
    status_path=folder/'native-status.json'
    requests=folder/'request'
    atomic(requests,'persisted-previous-boot 1 9999 outbound 3 1 0\n')
    write_id=0
    healthy_status=None
    with (folder/'gazebo.log').open('w') as log,(folder/'fixture.jsonl').open('w',buffering=1) as trace:
        p=subprocess.Popen(['gz','sim','-r','-s','-v2',str(world)],env=env,stdout=log,
                           stderr=subprocess.STDOUT,start_new_session=True)
        def poll():
            if p.poll() is not None:
                raise RuntimeError(f'Gazebo exited {p.returncode}')
            if status_path.exists():
                s=json.loads(status_path.read_text())
                if 0<=time.monotonic_ns()-s['sample_wall_ns']<=400_000_000:
                    return s
            return None

        def wait(predicate, timeout=8):
            until=time.monotonic()+timeout
            while time.monotonic()<until:
                s=poll()
                if s and predicate(s):
                    trace.write(json.dumps(dict(kind='observed',status=s))+'\n')
                    return s
                time.sleep(.004)
            raise RuntimeError('Native observation predicate timed out')

        def send(s,op,epoch=None,command_id=None,age_ns=0):
            nonlocal write_id
            if command_id is None:
                write_id+=1
                command_id=write_id
            wall=time.monotonic_ns()-age_ns
            generation=s['epoch'] if epoch is None else epoch
            atomic(requests,f"{s['boot']} {generation} {command_id} {op} 3 {wall} {s['sim_s']:.9f}\n")
            trace.write(json.dumps(dict(kind='sent',op=op,id=command_id,epoch=generation,
                                        wall_ns=wall,sim_s=s['sim_s']))+'\n')
            return command_id

        def ack(command_id,result):
            return wait(lambda s:s['request_id']==command_id and s['result']==result)

        def hold_lease(seconds, until_failure=False):
            deadline=time.monotonic()+(60 if until_failure else max(8,seconds*5))
            beginning=poll()['sim_s']
            while time.monotonic()<deadline:
                s=wait(lambda s:True,1)
                if s['failure']:
                    if until_failure:
                        return s
                    raise RuntimeError('Native fault before test contact')
                if not s['lease_valid']:
                    raise RuntimeError('Native lease expired during a committed motion interval')
                if not until_failure and s['sim_s']-beginning>=seconds:
                    return s
                send(s,'renew')
                time.sleep(.050)
            raise RuntimeError('Motion sequence timed out')

        try:
            s=wait(lambda s:s['acknowledged'] and s['healthy'] and s['stationary'],25)
            assert s['epoch']==1 and s['request_id']==0 and s['columns']['3']['state']=='WAITING'
            stale_boot_rejected=True
            library=(HERE/'build'/'libcolumn_motion.so').resolve()
            mapping=loaded_library(p.pid,library)
            assert mapping is not None
            (folder/'loaded-library.json').write_text(json.dumps(mapping,indent=2)+'\n')
            readiness=Startup()
            s=wait(readiness.ready)
            (folder/'startup-window.json').write_text(json.dumps(readiness.samples)+'\n')
            s=ack(send(s,'open'),'opened')
            stale=send(s,'outbound',age_ns=300_000_000)
            s=ack(stale,'stale_request')
            assert s['stationary'] and not s['in_flight']
            hold_lease(.35)
            s=poll()
            moving=ack(send(s,'outbound'),'accepted')
            assert moving['in_flight'] and not moving['acknowledged']
            # Repeat the accepted ID with a distinct mailbox payload.
            duplicate=send(moving,'outbound',command_id=moving['request_id'])
            ack(duplicate,'obsolete')
            hold_lease(.45)
            before=poll()
            held=wait(lambda s:s['acknowledged'] and s['columns']['3']['state']=='HELD',12)
            assert held['epoch']==before['epoch']+1 and not held['lease_valid']
            wrong_id=send(held,'outbound',epoch=1,command_id=900)
            time.sleep(.05)
            assert poll()['request_id']!=wrong_id and poll()['acknowledged']
            assert poll()['columns']['3']['state']=='HELD'
            s=ack(send(poll(),'open'),'opened')
            send(s,'outbound',epoch=1,command_id=901)
            time.sleep(.035)
            assert not poll()['in_flight'] and poll()['request_id']!=901
            hold_lease(.35)
            s=poll()
            assert s['columns']['3']['state']=='HELD' and not s['in_flight']
            s=ack(send(s,'rearm'),'accepted')
            assert s['in_flight']
            failed=hold_lease(1,until_failure=True)
            assert failed['columns']['3']['state']=='FAILURE'
            s=ack(send(failed,'fence'),'fencing')
            assert s['fenced'] and s['failure'] and not s['acknowledged']
            ack(send(s,'open'),'not_ready')
            time.sleep(.04)
            assert poll()['failure'] and not poll()['lease_valid']
            healthy_status=dict(stationary_startup=True,stale_boot_rejected=stale_boot_rejected,
                stale_current_epoch_rejected=True,duplicate_rejected=True,
                heartbeat_fence_and_stationary_hold=True,old_epoch_rejected=True,
                explicit_rearm_only=True,failure_fence_cannot_ack=True)
        finally:
            if p.poll() is None:
                os.killpg(p.pid,signal.SIGINT)
            try:
                p.wait(timeout=7)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid,signal.SIGKILL)
                p.wait()
            (folder/'shutdown.txt').write_text(str(p.returncode)+'\n')
    with (folder/'events-3.csv').open() as stream:
        events=list(csv.DictReader(stream))
    with (folder/'tracking-3.csv').open() as stream:
        motion=list(csv.DictReader(stream))
    with (folder/'contacts.csv').open() as stream:
        contacts=[r for r in csv.DictReader(stream) if 'test_block' in r['collision']+r['other']]
    assert len(events)==5,events
    first, brake, held_event, rearm, fault=events
    brake_s, stop_s=float(brake['sim_s']),float(held_event['sim_s'])
    distance=lambda stamp:float(min(motion,key=lambda r:abs(float(r['sim_s'])-stamp))['progress_m'])
    stopped=distance(stop_s)-distance(brake_s)
    duration=stop_s-brake_s
    checks=healthy_status | dict(
        native_expiry_brake=brake['reason']=='adapter_lease_expired',
        stopping_budget=0<duration<=.403 and 0<stopped<=.0162,
        contact_latch=bool(contacts) and 'contact:' in fault['reason'],
        stopped_process=p.returncode==0)
    result=dict(passed=all(checks.values()),checks=checks,distance_m=stopped,duration_sim_s=duration,
                native_events=events,contacts=contacts[:6])
    (folder/'physics-gate.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))
    if not result['passed']:
        raise SystemExit(1)


if __name__=='__main__':
    test(Path(sys.argv[1]).resolve())
