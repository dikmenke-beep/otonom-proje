"""One isolated handshake, with synchronized native decision evidence."""
import hashlib
import json
import os
from pathlib import Path
import re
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


def atomic(path, text):
    temp=path.with_suffix('.pending')
    temp.write_text(text)
    temp.replace(path)


def loaded_library(process_group, expected):
    for process in Path('/proc').iterdir():
        if not process.name.isdecimal():
            continue
        pid=int(process.name)
        try:
            if os.getpgid(pid)!=process_group:
                continue
            maps=(process/'maps').read_text()
            entries=[r for r in maps.splitlines() if 'libcolumn_motion.so' in r]
            if not entries:
                continue
            paths={Path(row.split(maxsplit=5)[5]).resolve(strict=True) for row in entries}
            if paths!={expected}:
                raise RuntimeError(f'Unexpected mapped native controller: {paths}')
            mapped_inode={int(r.split()[4]) for r in entries}
            if mapped_inode!={expected.stat().st_ino}:
                raise RuntimeError('Mapped inode differs from expected library')
            notes=subprocess.check_output(['readelf','-n',str(expected)],text=True)
            return dict(pid=pid,executable=os.readlink(process/'exe'),absolute_path=str(expected),
                        inode=expected.stat().st_ino,
                        sha256=hashlib.sha256(expected.read_bytes()).hexdigest(),
                        build_id=re.search(r'Build ID: ([0-9a-f]+)',notes)[1],mappings=entries)
        except (FileNotFoundError,ProcessLookupError,PermissionError):
            continue
    return None


def run(folder, library, warm=False):
    folder.mkdir()
    sdf=prepare_world(folder,'combined')
    tree=ET.parse(sdf)
    tree.find("./world/include[name='burger']/pose").text='-2.0 -0.5 0.01 0 0 0'
    plugin=tree.find("./world/plugin[@filename='libcolumn_motion.so']")
    for field,name in (('status_path','native-status.json'),('diagnostics_path','freshness.jsonl')):
        ET.SubElement(plugin,field).text=str(folder/name)
    tree.write(sdf,encoding='utf-8',xml_declaration=True)
    status=folder/'native-status.json'
    requests=folder/'request'
    trace=folder/'client.jsonl'
    env=os.environ | dict(GZ_PARTITION='phase4e11-'+uuid4().hex,
        GZ_SIM_RESOURCE_PATH=str(PACKAGE/'models'),GZ_SIM_SYSTEM_PLUGIN_PATH=str(library.parent),
        LIBGL_ALWAYS_SOFTWARE='1',GALLIUM_DRIVER='llvmpipe',LP_NUM_THREADS='2')
    clock=time.get_clock_info('monotonic')
    (folder/'environment.json').write_text(json.dumps(dict(
        clock=clock.implementation,python_clock_resolution_s=clock.resolution,
        plugin_filename=plugin.attrib['filename'],resource_path=env['GZ_SIM_RESOURCE_PATH'],
        plugin_path=env['GZ_SIM_SYSTEM_PLUGIN_PATH'],LD_LIBRARY_PATH=env.get('LD_LIBRARY_PATH'),
        LD_PRELOAD=env.get('LD_PRELOAD'), cwd=os.getcwd()),indent=2)+'\n')
    atomic(requests,'persisted-previous-boot 1 9999 outbound 3 1 0\n')
    with (folder/'gazebo.log').open('w') as log,trace.open('w',buffering=1) as journal:
        p=subprocess.Popen(['gz','sim','-r','-s','-v2',str(sdf)],env=env,stdout=log,
                           stderr=subprocess.STDOUT,start_new_session=True)

        def record(**fields):
            journal.write(json.dumps(fields)+'\n')

        def wait(observe,timeout=15):
            deadline=time.monotonic()+timeout
            while time.monotonic()<deadline:
                if p.poll() is not None:
                    raise RuntimeError(f'Gazebo exited {p.returncode}')
                result=observe()
                if result:
                    return result
                time.sleep(.003)
            raise RuntimeError('Missing expected handshake observation')

        def current():
            if status.exists():
                state=json.loads(status.read_text())
                if 0<=time.monotonic_ns()-state['sample_wall_ns']<=400_000_000:
                    return state
            return None

        def until(pred):
            def valid():
                s=current()
                return s if s and pred(s) else None
            sample=wait(valid)
            record(kind='observed',status=sample)
            return sample

        def send(state,id,operation='open',offset=0):
            sampled=time.monotonic_ns()
            direct=time.clock_gettime_ns(time.CLOCK_MONOTONIC)
            stamp=sampled+offset
            request=f"{state['boot']} {state['epoch']} {id} {operation} 3 {stamp} {state['sim_s']:.9f}\n"
            atomic(requests,request)
            record(kind='published',id=id,operation=operation,raw_request=request.strip(),
                   python_monotonic_ns=sampled,python_direct_clock_ns=direct,
                   publication_complete_ns=time.monotonic_ns())

        try:
            first=until(lambda s:s['acknowledged'] and s['healthy'] and s['stationary'])
            if warm:
                readiness=Startup()
                first=until(readiness.ready)
                (folder/'startup-window.json').write_text(json.dumps(readiness.samples)+'\n')
            send(first,1)
            opened=until(lambda s:s['request_id']==1)
            mapping=wait(lambda:loaded_library(p.pid,library))
            (folder/'loaded-library.json').write_text(json.dumps(mapping,indent=2)+'\n')
            if opened['result']=='opened':
                send(opened,2,'fence')
                until(lambda s:s['fenced'] and s['acknowledged'] and not s['lease_valid'])
            stale=current()
            send(stale,3,offset=-300_000_000)
            old=until(lambda s:s['request_id']==3)
            send(old,4,offset=300_000_000)
            future=until(lambda s:s['request_id']==4)
            assert old['result']==future['result']=='stale_request'
            verdict=dict(passed=opened['result']=='opened',first_open=opened['result'],
                         stale=old['result'],future=future['result'],loaded=mapping)
            (folder/'handshake-result.json').write_text(json.dumps(verdict,indent=2)+'\n')
        finally:
            if p.poll() is None:
                os.killpg(p.pid,signal.SIGINT)
            try:
                p.wait(timeout=7)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid,signal.SIGKILL)
                p.wait()
            (folder/'shutdown.txt').write_text(str(p.returncode)+'\n')
    return verdict


if __name__=='__main__':
    result=run(Path(sys.argv[1]).resolve(),Path(sys.argv[2]).resolve(strict=True),'--warm' in sys.argv[3:])
    print(json.dumps(result,indent=2))
    raise SystemExit(not result['passed'])
