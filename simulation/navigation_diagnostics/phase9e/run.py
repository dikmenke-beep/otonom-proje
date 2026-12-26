import csv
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
                            GZ_PARTITION='tb3-phase9e-79', PYTHONDONTWRITEBYTECODE='1')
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
        start('nav', 'ros2', 'launch', str(home/'tb3_nav2_trial/navigation.launch.py'),
              '--launch-prefix', f'python3 -B {base/"planner_debug.py"}',
              '--launch-prefix-filter', 'planner_server')
        start('probe', 'python3', '-B', '-u', str(base/'observe.py'))
        deadline = time.monotonic() + 80
        while True:
            health()
            scans = rows('scan.csv')
            stats = rows('gazebo-stats.csv')
            if ('Managed nodes are active' in (folder/'nav.log').read_text()
                    and len(scans) >= 3 and len(stats) >= 3
                    and int(stats[-1]['simulation_ns']) > int(stats[0]['simulation_ns'])
                    and '[NavFn] Array is 200 x 200' in (folder/'nav.log').read_text()
                    and (folder/'startup.ready').exists()):
                break
            if time.monotonic() > deadline:
                raise RuntimeError(f'Test {label} readiness timeout')
            time.sleep(0.5)
        first = cpu_sample(processes)
        initial = first[0]/1e9
        for second in range(1,31):
            time.sleep(max(0,initial+second-time.monotonic()))
            health()
        last = cpu_sample(processes)
        time.sleep(2.5)
        health()
        scan = [int(r['monotonic_ns']) for r in rows('scan.csv') if first[0] <= int(r['monotonic_ns']) <= last[0]]
        stats = [r for r in rows('gazebo-stats.csv') if first[0] <= int(r['monotonic_ns']) <= last[0]]
        rtf = (int(stats[-1]['simulation_ns'])-int(stats[0]['simulation_ns'])) / (int(stats[-1]['monotonic_ns'])-int(stats[0]['monotonic_ns'])) if len(stats)>=2 else 0
        gap = max((b-a)/1e9 for a,b in zip([first[0],*scan],[*scan,last[0]]))
        deltas = [b-a for a,b in zip(first[1:9],last[1:9])]
        busy = 100*sum(deltas[i] for i in (0,1,2,5,6))/sum(deltas)
        probe_cpu = 100*(last[-2]-first[-2])/os.sysconf('SC_CLK_TCK')/((last[0]-first[0])/1e9)
        print(f'Preflight: RTF {rtf:.3f}, scan gap {gap:.3f}s, guest CPU {busy:.1f}%, probe CPU {probe_cpu:.1f}% of one vCPU, {len(scan)} scans',flush=True)
        if rtf<.25 or gap>=2.5 or len(scan)<10:
            raise RuntimeError('Stationary timing unstable. No goal sent.')
        print('Preflight passed; invoking stock Goal 1 mission once',flush=True)
        start('mission','python3','-B','-u',str(home/'tb3_nav2_trial/mission.py'),'--goal-1-only')
        mission = processes['mission']
        with (folder/'cpu.csv').open('x',newline='',buffering=1) as out:
            writer=csv.writer(out)
            writer.writerow('monotonic_ns user nice system idle iowait irq softirq steal probe_ticks recorder_ticks'.split())
            deadline=time.monotonic()+430
            while mission.poll() is None:
                health()
                writer.writerow(cpu_sample(processes))
                if time.monotonic()>deadline:
                    raise RuntimeError('Mission supervisor timeout')
                time.sleep(2)
            writer.writerow(cpu_sample(processes))
        print(f'Mission exit {mission.returncode}',flush=True)
        time.sleep(2.5)
    finally:
        for name, proc in reversed(list(processes.items())):
            stop_group(proc)
        verify_idle()
        print('All test processes stopped', flush=True)


if __name__ == '__main__':
    subprocess.run(['sha256sum', '-c', str(base/'project.sha256')], check=True)
    run()
    subprocess.run(['sha256sum', '-c', str(base/'project.sha256')], check=True)
