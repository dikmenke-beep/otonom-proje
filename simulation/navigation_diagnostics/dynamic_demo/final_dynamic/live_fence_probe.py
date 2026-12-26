"""Live isolated check of fresh native status and exact fence acknowledgement."""
import json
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
sys.path.insert(0,str(HERE.parent/'phase4d'))
from run_test import prepare_world
sys.path.insert(0,str(HERE.parent/'phase4e20'))
from native import MissionFence, fence_ack_status, publish


def run(folder):
    folder=Path(folder).resolve()
    folder.mkdir(parents=True,exist_ok=False)
    sdf=prepare_world(folder,'combined')
    tree=ET.parse(sdf)
    plugin=tree.find("./world/plugin[@filename='libcolumn_motion.so']")
    ET.SubElement(plugin,'status_path').text=str(folder/'native-status.json')
    ET.SubElement(plugin,'diagnostics_path').text=str(folder/'freshness.jsonl')
    tree.write(sdf,encoding='utf-8',xml_declaration=True)
    package=Path('/opt/ros/jazzy/share/turtlebot3_gazebo')
    library=(HERE.parent/'phase4e11/build').resolve()
    env=os.environ|dict(TURTLEBOT3_MODEL='burger',LIBGL_ALWAYS_SOFTWARE='1',GALLIUM_DRIVER='llvmpipe',
        LP_NUM_THREADS='2',GZ_PARTITION='fence-probe-'+uuid4().hex,
        GZ_SIM_RESOURCE_PATH=str(package/'models'),GZ_SIM_SYSTEM_PLUGIN_PATH=str(library))
    log=(folder/'gazebo.log').open('w')
    process=subprocess.Popen(['gz','sim','-r','-s','-v2',str(sdf)],cwd=folder,env=env,
                             stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    journal=(folder/'native-fence-observations.jsonl').open('w',buffering=1)
    fence=MissionFence(folder)
    payload=None
    deadline=time.monotonic()+30
    result='TIMEOUT'
    try:
        while time.monotonic()<deadline:
            if process.poll() is not None:
                raise RuntimeError(f'Gazebo exited {process.returncode}')
            try:
                raw=json.loads((folder/'native-status.json').read_text())
            except (OSError,ValueError):
                time.sleep(.01); continue
            now=time.monotonic_ns()
            status=fence.read(now,raw['sim_s'])
            if status and fence.warmed and payload is None:
                if not (status['fenced'] and status['acknowledged'] and status['stationary'] and
                        status['healthy'] and not status['lease_valid'] and not status['pending'] and
                        not status['in_flight'] and not status['failure'] and
                        all(c['state']=='WAITING' and c['stationary'] for c in status['columns'].values())):
                    raise RuntimeError('Initial native fenced stationary state was not verified')
                rid=status['request_id']+1
                publish(folder,status,rid,0,'fence',status['sim_s'],now)
                payload=(folder/'request').read_text()
                journal.write(json.dumps(dict(event='fence_request',request=payload,
                    sample_sequence=status['sequence'],sample_wall_ns=status['sample_wall_ns']))+'\n')
            elif payload is not None:
                status=fence.read(now,raw['sim_s'],independent=True)
                age=now-status['sample_wall_ns'] if status else None
                accepted,reason=fence_ack_status(payload,status) if status and age is not None and 0<=age<=400_000_000 else (False,'native_status_not_fresh')
                journal.write(json.dumps(dict(event='status_check',wall_ns=now,
                    native_sequence=status['sequence'] if status else None,
                    native_sample_wall_ns=status['sample_wall_ns'] if status else None,
                    age_ns=age,request_id=status['request_id'] if status else None,
                    epoch=status['epoch'] if status else None,result=status['result'] if status else None,
                    fenced=status['fenced'] if status else None,acknowledged=status['acknowledged'] if status else None,
                    stationary=status['stationary'] if status else None,accepted=accepted,reason=reason))+'\n')
                if accepted:
                    result='PASS'
                    break
            time.sleep(.01)
        if result!='PASS':
            raise RuntimeError('Fresh exact fence acknowledgement was not observed before timeout')
        (folder/'result.json').write_text(json.dumps(dict(result=result,request=payload,
            controller_library=str(library/'libcolumn_motion.so')))+'\n')
        return result
    finally:
        journal.close()
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try: process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                process.terminate()
                try: process.wait(timeout=3)
                except subprocess.TimeoutExpired: process.kill(); process.wait()
        log.close()
        (folder/'shutdown.txt').write_text(f'gazebo {process.returncode}\n')


if __name__=='__main__':
    print(run(sys.argv[1]))
