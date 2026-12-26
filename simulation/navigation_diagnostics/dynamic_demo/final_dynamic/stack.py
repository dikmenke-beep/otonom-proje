"""Run the stationary, isolated integration stack and retain its logs."""
import argparse
import json
import shutil
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from uuid import uuid4
from xml.etree import ElementTree as ET

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
APPROVED=HERE.parent/'phase4e1'
PHASE4E2=HERE.parent/'phase4e2'
sys.path.append(str(HERE.parent/'phase4e20'))
sys.path.append(str(HERE.parent/'phase4e6'))
from runtime_safety import frame_outage, stale_heartbeat
from native import MissionFence, mailbox_status, fence_ack_status
from cadence import Cadence
from policy import preflight_ready
from handshake import loaded_library
LIBRARY=(HERE.parent/'phase4e11'/'build'/'libcolumn_motion.so').resolve()
sys.path.append(str(APPROVED))
from resources import GIB, atomic_json, sample, cpu_busy
PHASE4D=HERE.parent/'phase4d'
sys.path.insert(0,str(PHASE4D))
from run_test import prepare_world


def integrity(folder,label):
    files=('phase15j/project.sha256','dynamic_demo/phase4b_evidence/controller.sha256',
           'dynamic_demo/phase4d_evidence/phase4d-controller.sha256',
           'dynamic_demo/phase4e2_evidence/live-first/derived-controller.sha256',
           'dynamic_demo/phase4e9_evidence/live-tested-controller.sha256',
           'dynamic_demo/phase4e9_evidence/offline-corrected-controller.sha256',
           'dynamic_demo/phase4e11_evidence/instrumented.sha256')
    with (folder/f'integrity-{label}.txt').open('w') as output:
        for entry in files:
            subprocess.run(['sha256sum','-c',entry],cwd=ROOT,stdout=output,check=True)


def motion_safety_proof(heartbeat,status,wall_ns,navigation_healthy):
    """Fresh native proof for authorized motion or its stationary lease handoff."""
    safety_stamp=heartbeat.get('active_safety_wall_ns')
    if not (heartbeat.get('active_safety_ok') and heartbeat.get('motion_ack') is not None and
            type(safety_stamp) is int and 0<=wall_ns-safety_stamp<=400_000_000 and
            status and status.get('epoch')==heartbeat.get('motion_epoch') and
            status.get('request_id')==heartbeat.get('motion_ack') and status.get('healthy') and
            not status.get('failure') and not status.get('physical_fault') and
            status.get('lease_valid') and not status.get('fenced') and navigation_healthy and
            heartbeat.get('motion_column') in (3,4,7) and heartbeat.get('motion_goal')):
        return False
    states=status['columns'].values()
    if heartbeat.get('motion_phase')=='moving':
        return bool(status['in_flight'] and not status['pending'])
    if heartbeat.get('motion_phase')=='lease_open':
        return bool(not status['in_flight'] and not status['pending'] and status['stationary'] and
                    status['result'] in ('opened','renewed') and
                    all(c['stationary'] and c['state'] in ('WAITING','SUCCESS') for c in states))
    return False


def verify_overlays(folder,children):
    pids=sample(folder,children)['process_groups']['nav']['pids']
    required={
        'planner_server':(str(ROOT/'phase11c/overlay/lib/libnav2_navfn_planner.so'),),
        'controller_serv':(str(ROOT/'phase14c/overlay/lib/libphase14c_dwb_diagnostic.so'),
                           '/opt/ros/jazzy/lib/libdwb_core.so')}
    evidence={}
    for name,libraries in required.items():
        matches=[pid for pid in pids if Path(f'/proc/{pid}/comm').read_text().strip()==name]
        if len(matches)!=1:
            raise RuntimeError(f'Expected one {name}, found {matches}')
        mappings=Path(f'/proc/{matches[0]}/maps').read_text().splitlines()
        for library in libraries:
            if not any(line.endswith(' '+library) for line in mappings):
                raise RuntimeError(f'Expected runtime mapping {library}')
        if name=='planner_server' and any(line.endswith(' /opt/ros/jazzy/lib/libnav2_navfn_planner.so')
                                          for line in mappings):
            raise RuntimeError('Stock NavFn also mapped')
        evidence[name]=dict(pid=matches[0],libraries=libraries)
    atomic_json(folder/'runtime-overlays.json',evidence)


def tail_tracking(folder, number):
    path=folder/f'tracking-{number}.csv'
    if not path.exists():
        return None
    with path.open('rb') as file:
        file.seek(max(0,path.stat().st_size-1024))
        data=file.read().splitlines()
    return data[-2].decode() if len(data)>=2 else None


def run(folder):
    parent=folder.parent
    if not json.loads((parent/'offline-gate.json').read_text())['passed']:
        raise RuntimeError('Python integration regression gate did not pass')
    stationary=HERE.parent/'phase4e14_evidence'/'stationary-gate.json'
    if not json.loads(stationary.read_text())['passed']:
        raise RuntimeError('Accepted stationary evidence missing')
    if not json.loads((HERE.parent/'phase4e11_evidence'/'native-physics'/'physics-gate.json').read_text())['passed']:
        raise RuntimeError('Accepted native physics evidence missing')
    if shutil.disk_usage(parent).free<2*GIB:
        raise RuntimeError('Less than 2 GiB free for validation evidence')
    folder.mkdir(parents=True,exist_ok=False)
    integrity(folder,'before')
    sdf=prepare_world(folder,'combined')
    xml=ET.parse(sdf)
    xml.find("./world/include[name='burger']/pose").text='-2.0 -0.5 0.01 0 0 0'
    plugin=xml.find("./world/plugin[@filename='libcolumn_motion.so']")
    ET.SubElement(plugin,'status_path').text=str(folder/'native-status.json')
    ET.SubElement(plugin,'diagnostics_path').text=str(folder/'freshness.jsonl')
    xml.write(sdf,encoding='utf-8',xml_declaration=True)
    package=Path('/opt/ros/jazzy/share/turtlebot3_gazebo')
    env=os.environ | dict(TURTLEBOT3_MODEL='burger',LIBGL_ALWAYS_SOFTWARE='1',GALLIUM_DRIVER='llvmpipe',
        LP_NUM_THREADS='2',ROS_LOG_DIR=str(folder/'ros'),ROS_DOMAIN_ID=os.getenv('PHASE4E_ROS_DOMAIN','187'),
        ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',GZ_PARTITION='final-dynamic-'+uuid4().hex,
        GZ_SIM_RESOURCE_PATH=str(package/'models'),GZ_SIM_SYSTEM_PLUGIN_PATH=str(LIBRARY.parent),
        NAVFN208_OUTPUT_ROOT=str(folder),PHASE4E_OUTPUT=str(folder),PYTHONDONTWRITEBYTECODE='1')
    children={}
    def launch(name,*command):
        with (folder/f'{name}.log').open('w') as output:
            children[name]=subprocess.Popen(command,cwd=folder,env=env,stdout=output,
                                           stderr=subprocess.STDOUT,start_new_session=True)
    telemetry=(folder/'resources.jsonl').open('x',buffering=1)
    poll_journal=(folder/'native-polls.csv').open('x',buffering=65536)
    poll_journal.write('poll_wall_ns,native_wall_ns,sequence,warmed\n')
    try:
        launch('gazebo','gz','sim','-r','-s','-v2',str(sdf))
        launch('bridge','ros2','run','ros_gz_bridge','parameter_bridge','--ros-args','-p',
               f'config_file:={package}/params/turtlebot3_burger_bridge.yaml')
        launch('description','ros2','launch','turtlebot3_gazebo','robot_state_publisher.launch.py','use_sim_time:=true')
        launch('slam','ros2','launch','slam_toolbox','online_async_launch.py',
               f'slam_params_file:={ROOT.parent}/slam_config.yaml','use_sim_time:=true')
        launch('nav','ros2','launch',str(HERE/'nav_speed_009/navigation.launch.py'),
               '--launch-prefix',f'python3 -B {APPROVED}/nav_prefix.py',
               '--launch-prefix-filter','planner_server|controller_server')
        adapter_command=['python3','-B','-u',str(HERE/'adapter.py'),str(folder)]
        launch('adapter',*adapter_command)
        launch('evidence','nice','-n','3','python3','-B','-u',
               str(ROOT/'phase15j/record_evidence.py'))
        deadline=time.monotonic()+125
        mission=None
        ready_sample=None
        ready_heartbeat=None
        checked_overlays=False
        monitor_at=0.
        previous=None
        contact_offset=0
        uninterrupted_since=None
        fence=MissionFence(folder)
        decision_previous=None
        mapping_written=False
        preflight_previous=None
        native_poll=Cadence(20_000_000)
        regular_poll=Cadence(100_000_000)
        s=None
        fence_recovery=None
        fence_confirmed_payload=None
        while True:
            tick_ns=time.monotonic_ns()
            now=tick_ns/1e9
            if native_poll.take(tick_ns):
                if (folder/'startup.ready').is_file():
                    native_heartbeat=json.loads((folder/'heartbeat.json').read_text())
                    s=fence.read(time.monotonic_ns(),native_heartbeat['sim_s'],
                                 independent=mission is not None)
                    detail=f"{s['sample_wall_ns']},{s['sequence']}" if s else ','
                    poll_journal.write(f'{tick_ns},{detail},{int(fence.warmed)}\n')
            if not regular_poll.take(tick_ns):
                time.sleep(max(0.,(native_poll.due_ns-time.monotonic_ns())/1e9))
                continue
            for name, process in children.items():
                code=process.poll()
                if code is not None and name not in ('mission','adapter'):
                    raise RuntimeError(f'{name} exited with {code}')
            if now>=monitor_at:
                current=sample(folder,children)
                telemetry.write(json.dumps(current)+'\n')
                if current['vcpus']!=4 or current['disk_free_bytes']<GIB or current['memory_available_kib']<512*1024:
                    raise RuntimeError('VM resource guard tripped')
                if current['memory_full_avg10'] is not None and current['memory_full_avg10']>=1:
                    raise RuntimeError('Full memory pressure threshold exceeded')
                monitor_at=now+1
                previous=current
            contacts=folder/'contacts.csv'
            if contacts.exists():
                with contacts.open() as f:
                    f.seek(contact_offset)
                    for line in f:
                        if not line.endswith('\n'):
                            break
                        contact_offset+=len(line)
                        if line.startswith('iteration,'):
                            continue
                        if not ('/model/ground_plane/' in line and '/model/burger/' in line and
                                any(name in line for name in ('wheel_left','wheel_right','caster'))):
                            raise RuntimeError('Unexpected physics contact: '+line.strip())
            for name in ('nav','slam','description'):
                if (folder/f'{name}.log').exists():
                    with (folder/f'{name}.log').open() as log:
                        log.seek(max(0,(folder/f'{name}.log').stat().st_size-65536))
                        if 'process has died' in log.read():
                            raise RuntimeError(f'{name} child died')
            ready=(folder/'startup.ready').is_file()
            if ready and not checked_overlays:
                verify_overlays(folder,children)
                checked_overlays=True
            if children['adapter'].poll() is not None:
                raise RuntimeError(f"Adapter exited {children['adapter'].returncode}")
            if ready:
                heartbeat=json.loads((folder/'heartbeat.json').read_text())
                wall_ns=time.monotonic_ns()
                if stale_heartbeat(wall_ns,heartbeat):
                    raise RuntimeError('Live evidence, LiDAR or clock watchdog tripped')
                if s is not None and not 0<=wall_ns-s['sample_wall_ns']<=400_000_000:
                    s=None
                if not mapping_written:
                    mapping=loaded_library(children['gazebo'].pid,LIBRARY)
                    if mapping is None or mapping['sha256']!='301c10d2ddd47ec40c98cc50a65f842be9cfbc6cf6770be33f02856a311b1a12':
                        raise RuntimeError('Validated native library mapping not established')
                    atomic_json(folder/'loaded-library.json',mapping)
                    mapping_written=True
                health=heartbeat.get('lifecycle_health',{})
                required=json.loads((folder/'startup.ready').read_text())['lifecycle']
                nav_healthy=set(health)==set(required) and all(
                    v[1]=='active' and 0<=wall_ns-v[0]<=500_000_000 for v in health.values()
                ) and 0<=wall_ns-heartbeat['odom_receipt_ns']<=400_000_000
                last=heartbeat['last_valid']
                age=wall_ns-last['validated_wall_ns'] if last else 500_000_001
                context=heartbeat['context_ok'] and not frame_outage(wall_ns,last)
                mailbox_present=(folder/'request').exists()
                # Before authority exists, a missing proof defers launch within
                # the original deadline. After launch the watchdog is unchanged.
                if mission is None and mailbox_present:
                    raise RuntimeError('Unexpected native command before authorization')
                if s and (s['failure'] or s['physical_fault']):
                    raise RuntimeError('Native physical fault')
                if s:
                    states=[s['columns'][str(n)]['state'] for n in (3,4,7)]
                    if any(state not in ('WAITING','MOVING','BRAKING','HELD','SUCCESS') for state in states):
                        raise RuntimeError('Unknown native column state')
                    active=sum(state in ('MOVING','BRAKING','HELD') for state in states)
                    if active>1:
                        raise RuntimeError('Native controller reports simultaneous column motion')
                    if mission is None and any(state!='WAITING' for state in states):
                        raise RuntimeError('Dynamic columns not stationary before mission start')
                launch_ready=((folder/'evidence.ready').is_file() and
                              preflight_ready(context,s,nav_healthy,mailbox_present,fence.warmed))
                if mission is None and launch_ready!=preflight_previous:
                    with (folder/'preflight-events.jsonl').open('a') as stream:
                        stream.write(json.dumps(dict(wall_ns=wall_ns,sim_s=heartbeat['sim_s'],
                            ready=launch_ready,context=context,nav_healthy=nav_healthy,
                            reason=heartbeat['reason'],native=s))+'\n')
                    preflight_previous=launch_ready
                if mission is None and not launch_ready:
                    uninterrupted_since=now
                if mission is not None:
                    outstanding=False
                    if mailbox_present:
                        payload=(folder/'request').read_text()
                        fields=payload.split()
                        is_fence_request=len(fields)==7 and fields[3]=='fence'
                        if is_fence_request and payload!=fence_confirmed_payload:
                            request_id=int(fields[2])
                            if fence_recovery is None or fence_recovery['payload']!=payload:
                                if (heartbeat.get('motion_outage_wall_ns') is not None or
                                    any(v not in ('WAITING','SUCCESS') for v in heartbeat.get('states',{}).values())):
                                    raise RuntimeError('Fence recovery requested during or after active-motion safety outage')
                                fence_recovery=dict(payload=payload,request_id=request_id,
                                    started_ns=wall_ns,deadline_ns=wall_ns+1_000_000_000)
                            # A fence request closes authority. Wait briefly for a *new*
                            # native publication carrying this exact request ID; do not
                            # let stale status, TF projection, or evidence processing
                            # stand in for the native acknowledgement.
                            if wall_ns>fence_recovery['deadline_ns']:
                                raise RuntimeError('Timed out waiting for fresh native fence acknowledgement')
                            if heartbeat.get('motion_outage_wall_ns') is not None or any(
                                v not in ('WAITING','SUCCESS') for v in heartbeat.get('states',{}).values()):
                                raise RuntimeError('Active motion observed during stationary fence recovery')
                            confirmed,reason=fence_ack_status(payload,s)
                            if not confirmed:
                                if reason in ('native_physical_health_failed','native_boot_mismatch',
                                               'fence_request_superseded','native_fence_epoch_regressed',
                                               'mailbox_field_count','mailbox_invalid_fence'):
                                    raise RuntimeError('Native fence recovery rejected: '+reason)
                                outstanding=True
                                with (folder/'fence-recovery.jsonl').open('a') as events:
                                    events.write(json.dumps(dict(result='waiting',reason=reason,
                                        request_id=request_id,wall_ns=wall_ns,
                                        native_sequence=s['sequence'] if s else None,
                                        native_sample_wall_ns=s['sample_wall_ns'] if s else None))+'\n')
                                time.sleep(.005)
                                continue
                            with (folder/'fence-recovery.jsonl').open('a') as events:
                                events.write(json.dumps(dict(result='fresh_acknowledged',
                                    request_id=request_id,sequence=s['sequence'],
                                    sample_wall_ns=s['sample_wall_ns'],observed_wall_ns=wall_ns,
                                    epoch=s['epoch'],columns=s['columns']))+'\n')
                            fence_recovery=None
                            fence_confirmed_payload=payload
                        outstanding,rejection=mailbox_status(payload,s)
                        if rejection:
                            atomic_json(folder/'native-rejection.json',dict(predicate=rejection,
                                payload=payload,native=s,native_read=fence.rejection,heartbeat=heartbeat))
                            raise RuntimeError('Unverified native command mailbox: '+rejection)
                    proof=motion_safety_proof(heartbeat,s,wall_ns,nav_healthy)
                    episode=heartbeat.get('motion_outage_wall_ns')
                    if episode is not None:
                        fence.policy.was_active=True
                        context=False
                        age=max(age if not heartbeat['context_ok'] else 0,wall_ns-episode)
                    action=fence.policy.evaluate(context_valid=context or bool(proof) and episode is None,
                        context_age_ns=age,status=s,expected_epoch=s['epoch'] if s else -1,
                        outstanding=outstanding,navigation_healthy=nav_healthy,contact_clear=True)
                    if action=='VALID_CONTEXT' and not context and proof:
                        action='ACTIVE_PROJECTION_ONLY'
                    if action!=decision_previous:
                        with (folder/'continuation-events.jsonl').open('a') as transitions:
                            transitions.write(json.dumps(dict(mode=action,wall_ns=wall_ns,context_age_ns=age,
                                reason=heartbeat['reason'],native=s,navigation_healthy=nav_healthy,
                                active_safety=bool(proof),outstanding=outstanding))+'\n')
                        decision_previous=action
                    if action=='CRITICAL_ABORT':
                        atomic_json(folder/'native-rejection.json',dict(
                            predicate='continuation_critical_abort',native=s,
                            native_read=fence.rejection,heartbeat=heartbeat,
                            navigation_healthy=nav_healthy,context_age_ns=age,
                            outstanding=outstanding,was_active=fence.policy.was_active))
                        raise RuntimeError('Conditional supervisor failed closed. See continuation-events.jsonl')
                if 'FAILURE' in heartbeat['states'].values():
                    raise RuntimeError('Latched obstacle failure')
                if ready_sample is None:
                    ready_sample=previous
                    ready_heartbeat=heartbeat
                    uninterrupted_since=now
                elapsed=(heartbeat['wall_ns']-ready_heartbeat['wall_ns'])/1e9
                if mission is None and elapsed>=30 and launch_ready:
                    rtf=(heartbeat['sim_s']-ready_heartbeat['sim_s'])/elapsed
                    if rtf<.25 or heartbeat['scan_count']-ready_heartbeat['scan_count']<10 or cpu_busy(ready_sample,previous)>=95:
                        raise RuntimeError('Stationary mission preflight outside baseline timing/resource gates')
                    if now-uninterrupted_since<2:
                        continue
                    atomic_json(folder/'mission-authorized.json',dict(preflight_rtf=rtf))
                    launch('mission','python3','-B','-u',str(APPROVED/'mission_entry.py'),'--execute-autonomous',str(folder))
                    mission=children['mission']
                    deadline=now+2650
                if mission is not None and mission.poll() is not None:
                    if mission.returncode:
                        raise RuntimeError(f'Mission exited {mission.returncode}')
                    break
            if now>deadline:
                raise RuntimeError('Phase 4E.1 supervisor deadline exceeded')
            time.sleep(max(0.,(native_poll.due_ns-time.monotonic_ns())/1e9))
    except BaseException as exc:
        atomic_json(folder/'supervisor-abort.json',dict(reason=str(exc), wall_ns=time.monotonic_ns()))
        raise
    finally:
        # Revoke dispatch before closing the physics server. On a critical
        # fault, stop the navigation process groups while Gazebo can brake.
        for key in ('mission','adapter'):
            process=children.get(key)
            if process and process.poll() is None:
                os.killpg(process.pid,signal.SIGINT)
        (folder/'adapter-lease').unlink(missing_ok=True)
        nav=children.get('nav')
        if nav and nav.poll() is None:
            # Let ROS launch coordinate child teardown while clock/TF still run.
            nav.send_signal(signal.SIGINT)
        if children.get('gazebo') and children['gazebo'].poll() is None:
            until=time.monotonic()+2.5
            while time.monotonic()<until:
                recent=[tail_tracking(folder,n) for n in (3,4,7)]
                if all(row is None or row.split(',')[2] not in ('MOVING','BRAKING') for row in recent):
                    break
                time.sleep(.025)
        if nav and nav.poll() is None:
            try:
                nav.wait(timeout=6)
            except subprocess.TimeoutExpired:
                os.killpg(nav.pid,signal.SIGINT)
        for p in children.values():
            if p.poll() is None:
                os.killpg(p.pid,signal.SIGINT)
        deadline=time.monotonic()+8
        for p in children.values():
            try:
                p.wait(timeout=max(.1,deadline-time.monotonic()))
            except subprocess.TimeoutExpired:
                os.killpg(p.pid,signal.SIGTERM)
        for p in children.values():
            try:
                p.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid,signal.SIGKILL)
                p.wait()
        telemetry.close()
        poll_journal.close()
        (folder/'shutdown.txt').write_text('\n'.join(f'{k} {p.returncode}' for k,p in children.items())+'\n')
        remaining=sample(folder,children)['process_groups']
        atomic_json(folder/'post-shutdown-processes.json',remaining)
        integrity(folder,'after')
        if any(data['pids'] for data in remaining.values()):
            raise RuntimeError('Owned process group remains active after cleanup')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('evidence',type=Path)
    p.add_argument('--full',action='store_true',required=True)
    args=p.parse_args()
    run(args.evidence.resolve())
