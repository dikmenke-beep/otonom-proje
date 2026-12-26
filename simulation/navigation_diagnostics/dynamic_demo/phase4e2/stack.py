"""Run the stationary, isolated integration stack and retain its logs."""
import argparse
import csv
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
sys.path.append(str(APPROVED))
from resources import GIB, atomic_json, sample, cpu_busy
PHASE4D=HERE.parent/'phase4d'
sys.path.insert(0,str(PHASE4D))
from run_test import prepare_world


def integrity(folder,label):
    files=('phase15j/project.sha256','dynamic_demo/phase4b_evidence/controller.sha256',
           'dynamic_demo/phase4d_evidence/phase4d-controller.sha256')
    with (folder/f'integrity-{label}.txt').open('w') as output:
        for entry in files:
            subprocess.run(['sha256sum','-c',entry],cwd=ROOT,stdout=output,check=True)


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


def inject_fault(folder, adapter, fault):
    path=folder/'tracking-3.csv'
    if not path.exists():
        return fault
    with path.open() as stream:
        rows=list(csv.DictReader(stream))
    if not rows:
        return fault
    last=rows[-1]
    if fault is None and last['state']=='MOVING' and float(last['joint_mps'])>=.079:
        adapter.send_signal(signal.SIGSTOP)
        wall=time.monotonic_ns()
        lease=(folder/'adapter-lease').read_text().split()
        fault=dict(signal='SIGSTOP',wall_ns=wall,last_physics_sim_s=float(last['sim_s']),
                   lease_wall_ns=int(lease[0]),lease_sim_s=float(lease[1]))
        atomic_json(folder/'fault-injected.json',fault)
    if fault is not None and last['state']=='HELD':
        request=folder/'request'
        if not (folder/'fault-requested').exists():
            pending=request.with_suffix('.pending')
            pending.write_text('2 4 outbound\n')
            pending.replace(request)
            (folder/'fault-requested').touch()
        if ',4,outbound,adapter_lease_expired' in (folder/'commands.csv').read_text():
            adapter.kill()
    return fault


def run(folder, autonomous=False):
    parent=folder.parent
    while not parent.exists():
        parent=parent.parent
    if autonomous:
        from check_preflight import check
        fixture=folder.parent/'heartbeat-fault'
        if not check(fixture)['passed']:
            raise RuntimeError('Heartbeat fault injection did not pass')
    if shutil.disk_usage(parent).free<2*GIB:
        raise RuntimeError('Less than 2 GiB free for validation evidence')
    folder.mkdir(parents=True,exist_ok=False)
    integrity(folder,'before')
    sdf=prepare_world(folder,'combined')
    xml=ET.parse(sdf)
    xml.find("./world/include[name='burger']/pose").text='-2.0 -0.5 0.01 0 0 0'
    plugin=xml.find("./world/plugin[@filename='libcolumn_motion.so']")
    ET.SubElement(plugin,'lease_path').text=str(folder/'adapter-lease')
    xml.write(sdf,encoding='utf-8',xml_declaration=True)
    package=Path('/opt/ros/jazzy/share/turtlebot3_gazebo')
    env=os.environ | dict(TURTLEBOT3_MODEL='burger',LIBGL_ALWAYS_SOFTWARE='1',GALLIUM_DRIVER='llvmpipe',
        LP_NUM_THREADS='2',ROS_LOG_DIR=str(folder/'ros'),ROS_DOMAIN_ID=os.getenv('PHASE4E_ROS_DOMAIN','187'),
        ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',GZ_PARTITION='phase4e1-'+uuid4().hex,
        GZ_SIM_RESOURCE_PATH=str(package/'models'),GZ_SIM_SYSTEM_PLUGIN_PATH=str(HERE/'build'),
        NAVFN208_OUTPUT_ROOT=str(folder),PHASE4E_OUTPUT=str(folder),PYTHONDONTWRITEBYTECODE='1')
    children={}
    def launch(name,*command):
        with (folder/f'{name}.log').open('w') as output:
            children[name]=subprocess.Popen(command,cwd=folder,env=env,stdout=output,
                                           stderr=subprocess.STDOUT,start_new_session=True)
    telemetry=(folder/'resources.jsonl').open('x',buffering=1)
    try:
        launch('gazebo','gz','sim','-r','-s','-v2',str(sdf))
        launch('bridge','ros2','run','ros_gz_bridge','parameter_bridge','--ros-args','-p',
               f'config_file:={package}/params/turtlebot3_burger_bridge.yaml')
        launch('description','ros2','launch','turtlebot3_gazebo','robot_state_publisher.launch.py','use_sim_time:=true')
        launch('slam','ros2','launch','slam_toolbox','online_async_launch.py',
               f'slam_params_file:={ROOT.parent}/slam_config.yaml','use_sim_time:=true')
        launch('nav','ros2','launch',str(ROOT.parent/'tb3_nav2_trial/navigation.launch.py'),
               '--launch-prefix',f'python3 -B {APPROVED}/nav_prefix.py',
               '--launch-prefix-filter','planner_server|controller_server')
        adapter_command=['python3','-B','-u',str(HERE/'adapter.py'),str(folder)]
        if not autonomous:
            adapter_command.append('--stationary-fixtures')
        launch('adapter',*adapter_command)
        deadline=time.monotonic()+125
        mission=None
        ready_sample=None
        ready_heartbeat=None
        checked_overlays=False
        monitor_at=0.
        previous=None
        fault=None
        contact_offset=0
        last_valid=time.monotonic()
        while True:
            now=time.monotonic()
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
            if not autonomous and (folder/'startup.ready').exists():
                fault=inject_fault(folder,children['adapter'],fault)
            ready=(folder/'startup.ready').is_file()
            if ready and not checked_overlays:
                verify_overlays(folder,children)
                checked_overlays=True
            if children['adapter'].poll() is not None:
                if autonomous or (children['adapter'].returncode and not fault):
                    raise RuntimeError(f"Adapter exited {children['adapter'].returncode}")
                telemetry.write(json.dumps(sample(folder,children))+'\n')
                break
            if ready and autonomous:
                heartbeat=json.loads((folder/'heartbeat.json').read_text())
                wall_ns=time.monotonic_ns()
                if (wall_ns-heartbeat['wall_ns']>1_000_000_000 or
                    wall_ns-heartbeat['scan_receipt_ns']>2_500_000_000 or
                    wall_ns-heartbeat['clock_receipt_ns']>1_000_000_000):
                    raise RuntimeError('Live evidence, LiDAR or clock watchdog tripped')
                if heartbeat['context_ok']:
                    last_valid=now
                if mission is not None and now-last_valid>.50:
                    raise RuntimeError('Required common-frame context unavailable for over 500 ms')
                if 'FAILURE' in heartbeat['states'].values():
                    raise RuntimeError('Latched obstacle failure')
                if ready_sample is None:
                    ready_sample=previous
                    ready_heartbeat=heartbeat
                elapsed=(heartbeat['wall_ns']-ready_heartbeat['wall_ns'])/1e9
                if mission is None and elapsed>=30:
                    rtf=(heartbeat['sim_s']-ready_heartbeat['sim_s'])/elapsed
                    if rtf<.25 or heartbeat['scan_count']-ready_heartbeat['scan_count']<10 or cpu_busy(ready_sample,previous)>=95:
                        raise RuntimeError('Stationary mission preflight outside baseline timing/resource gates')
                    if not heartbeat['context_ok']:
                        time.sleep(.1)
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
            time.sleep(.1)
    finally:
        # Revoke dispatch before closing the physics server. On a critical
        # fault, stop the navigation process groups while Gazebo can brake.
        for key in ('mission','nav','adapter'):
            process=children.get(key)
            if process and process.poll() is None:
                os.killpg(process.pid,signal.SIGINT)
        (folder/'adapter-lease').unlink(missing_ok=True)
        if autonomous and children.get('gazebo') and children['gazebo'].poll() is None:
            until=time.monotonic()+2.5
            while time.monotonic()<until:
                recent=[tail_tracking(folder,n) for n in (3,4,7)]
                if all(row is None or row.split(',')[2] not in ('MOVING','BRAKING') for row in recent):
                    break
                time.sleep(.025)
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
        (folder/'shutdown.txt').write_text('\n'.join(f'{k} {p.returncode}' for k,p in children.items())+'\n')
        remaining=sample(folder,children)['process_groups']
        atomic_json(folder/'post-shutdown-processes.json',remaining)
        integrity(folder,'after')
        if any(data['pids'] for data in remaining.values()):
            raise RuntimeError('Owned process group remains active after cleanup')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('evidence',type=Path)
    modes=p.add_mutually_exclusive_group()
    modes.add_argument('--prepare-only',action='store_true')
    modes.add_argument('--execute-autonomous',action='store_true')
    args=p.parse_args()
    if args.prepare_only:
        print('Prepared: Gazebo + bridge + description + online SLAM + Nav2 + adapter; stationary preflight precedes any mission.')
    else:
        run(args.evidence.resolve(),args.execute_autonomous)
