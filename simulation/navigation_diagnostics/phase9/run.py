import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import time

base = Path(__file__).resolve().parent
home = Path.home()
STACK = ('gazebo', 'slam', 'nav')
NAMES = {'gz', 'gazebo', 'ros2', 'parameter_bridg', 'controller_serv', 'planner_server',
         'bt_navigator', 'collision_monit', 'async_slam_tool', 'rviz2', 'ruby',
         'robot_state_pub', 'lifecycle_manag', '_ros2_daemon'}


def verify_idle():
    active = subprocess.check_output(['ps', '-eo', 'stat=,comm='], text=True)
    conflicts = [line for line in active.splitlines()
                 if line.split()[1] in NAMES and not line.split()[0].startswith('Z')]
    if conflicts:
        raise RuntimeError(f'Conflicting processes: {conflicts}')


def proc_ticks(proc):
    fields = Path(f'/proc/{proc.pid}/stat').read_text().rsplit(')', 1)[1].split()
    return int(fields[11]) + int(fields[12])


def cpu_sample(processes):
    fields = Path('/proc/stat').read_text().splitlines()[0].split()
    rec = processes.get('recorder')
    return [time.monotonic_ns(), *map(int, fields[1:9]), proc_ticks(processes['probe']),
            proc_ticks(rec) if rec else '']


def stop_group(proc):
    for sig, timeout in ((signal.SIGINT, 10), (signal.SIGTERM, 4), (signal.SIGKILL, 3)):
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            return
        try:
            proc.wait(timeout)
        except subprocess.TimeoutExpired:
            continue
        try:
            os.killpg(proc.pid, 0)
        except ProcessLookupError:
            return


def run():
    verify_idle()
    folder = base
    env = os.environ | dict(TURTLEBOT3_MODEL='burger', DISPLAY=':0', LIBGL_ALWAYS_SOFTWARE='1',
                            GALLIUM_DRIVER='llvmpipe', ROS_LOG_DIR=str(folder/'ros'),
                            ROS_DOMAIN_ID='79', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                            GZ_PARTITION='tb3-phase9-79', PYTHONDONTWRITEBYTECODE='1')
    processes = {}

    def start(name, *args):
        with (folder/f'{name}.log').open('x') as out:
            processes[name] = subprocess.Popen(args, stdout=out, stderr=subprocess.STDOUT,
                                               cwd=folder, env=env, start_new_session=True)

    def health():
        for name, proc in processes.items():
            if name != 'mission' and proc.poll() is not None:
                raise RuntimeError(f'{name} exited with {proc.returncode}')
            if name in STACK and 'process has died' in (folder/f'{name}.log').read_text():
                raise RuntimeError(f'{name} child exited')

    def rows(name):
        file = folder / name
        return list(csv.DictReader(file.open())) if file.exists() else []

    try:
        print('Launching stationary preflight', flush=True)
        start('gazebo', 'ros2', 'launch', str(home/'turtlebot3_world_optimized.launch.py'),
              'gui:=false', 'use_sim_time:=true', 'x_pose:=-2.0', 'y_pose:=-0.5')
        start('slam', 'ros2', 'launch', 'slam_toolbox', 'online_async_launch.py',
              f'slam_params_file:={home}/slam_config.yaml', 'use_sim_time:=true')
        start('nav', 'ros2', 'launch', str(home/'tb3_nav2_trial/navigation.launch.py'))
        start('probe', 'python3', '-B', '-u', str(base/'observe.py'))
        start('recorder', 'python3', '-B', '-u', str(base/'record.py'))
        deadline = time.monotonic() + 85
        while True:
            health()
            if ('Managed nodes are active' in (folder/'nav.log').read_text()
                    and len(rows('scan.csv')) >= 3 and len(rows('gazebo-stats.csv')) >= 3
                    and (folder/'recorder.ready').exists() and (folder/'clock.ready').exists()):
                break
            if time.monotonic() > deadline:
                raise RuntimeError('Preflight readiness timeout')
            time.sleep(0.5)
        def memory():
            fields = dict(line.split(':',1) for line in Path(f"/proc/{processes['recorder'].pid}/status").read_text().splitlines())
            return {key: int(fields[key].split()[0]) for key in ('VmRSS','VmHWM')}

        def validated_events():
            with (folder/'events.jsonl').open() as file:
                entries = [json.loads(line) for line in file if line.endswith('\n')]
            grids = [e for e in entries if e['kind'] == 'grid' and e['raw']]
            patches = [e for e in entries if e['kind'] == 'update']
            if not grids or not patches:
                raise RuntimeError('Recorder did not collect both raw grid and update')
            binary_size = (folder/'cells.bin').stat().st_size
            for e in (*grids,*patches):
                if e['size'] != e['width']*e['height'] or e['offset']+e['size'] > binary_size:
                    raise RuntimeError('Recorded costmap payload size is inconsistent')
            if (folder/'recorder.log').stat().st_size:
                raise RuntimeError('Recorder emitted unexpected diagnostics during preflight')
            return len(grids), len(patches)

        def measure():
            first = cpu_sample(processes)
            first_mem = memory() if 'recorder' in processes else None
            start_wall = first[0] / 1e9
            for second in range(1, 31):
                time.sleep(max(0.0, start_wall + second - time.monotonic()))
                health()
            last = cpu_sample(processes)
            last_mem = memory() if first_mem else None
            time.sleep(3)
            health()
            scans = [int(row['monotonic_ns']) for row in rows('scan.csv')
                     if first[0] <= int(row['monotonic_ns']) <= last[0]]
            stats = [row for row in rows('gazebo-stats.csv')
                     if first[0] <= int(row['monotonic_ns']) <= last[0]]
            gap = max((b-a)/1e9 for a,b in zip([first[0],*scans],[*scans,last[0]]))
            rtf = (int(stats[-1]['simulation_ns'])-int(stats[0]['simulation_ns'])) / (int(stats[-1]['monotonic_ns'])-int(stats[0]['monotonic_ns'])) if len(stats) >= 2 else 0
            rec_cpu = (100*(last[-1]-first[-1])/os.sysconf('SC_CLK_TCK')/((last[0]-first[0])/1e9)) if first_mem else None
            result = dict(scan_count=len(scans), max_scan_gap_s=gap, rtf=rtf,
                          recorder_cpu_pct_one_vcpu=rec_cpu, recorder_memory_kib=last_mem)
            result['timing_healthy'] = len(scans)>=10 and gap<2.5 and rtf>=0.25
            result['recorder_healthy'] = not first_mem or (rec_cpu<30 and last_mem['VmRSS']-first_mem['VmRSS']<=64*1024 and last_mem['VmHWM']<=256*1024)
            print('Stationary preflight:', json.dumps(result), flush=True)
            return result

        preflight = measure()
        if preflight['timing_healthy'] and preflight['recorder_healthy']:
            grids, patches = validated_events()
            print(f'Live recorder validation: {grids} raw grids and {patches} updates', flush=True)
        else:
            print('Disabling optional recorder before dispatch and checking stationary timing again', flush=True)
            stop_group(processes.pop('recorder'))
            preflight = measure()
            if not preflight['timing_healthy']:
                raise RuntimeError('Stationary scan or simulation timing remained unstable. No goals sent.')
        print('Preflight passed. Starting the single five-goal mission.', flush=True)
        start('mission', 'python3', '-B', '-u', str(base/'run_five_goals.py'))
        process = processes['mission']
        with (folder/'cpu.csv').open('x', newline='', buffering=1) as out:
            writer = csv.writer(out)
            writer.writerow('monotonic_ns user nice system idle iowait irq softirq steal probe_ticks recorder_ticks'.split())
            deadline = time.monotonic() + 1690
            while process.poll() is None:
                health()
                writer.writerow(cpu_sample(processes))
                if time.monotonic() > deadline:
                    raise RuntimeError('Mission exceeded supervisor timeout')
                time.sleep(2)
            writer.writerow(cpu_sample(processes))
        print(f'Mission exit status {process.returncode}', flush=True)
        time.sleep(2)
    finally:
        for name, proc in reversed(list(processes.items())):
            stop_group(proc)
        verify_idle()
        print('All test processes stopped', flush=True)


if __name__ == '__main__':
    subprocess.run(['sha256sum', '-c', str(base/'project.sha256')], check=True)
    run()
    subprocess.run(['sha256sum', '-c', str(base/'project.sha256')], check=True)
