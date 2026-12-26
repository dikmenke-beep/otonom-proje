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


def run(label, recorder):
    verify_idle()
    folder = base / label
    folder.mkdir()
    env = os.environ | dict(TURTLEBOT3_MODEL='burger', DISPLAY=':0', LIBGL_ALWAYS_SOFTWARE='1',
                            GALLIUM_DRIVER='llvmpipe', ROS_LOG_DIR=str(folder/'ros'),
                            ROS_DOMAIN_ID='79', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                            GZ_PARTITION='tb3-phase9d-79', PYTHONDONTWRITEBYTECODE='1')
    processes = {}

    def start(name, *args):
        with (folder/f'{name}.log').open('x') as out:
            processes[name] = subprocess.Popen(args, stdout=out, stderr=subprocess.STDOUT,
                                               cwd=folder, env=env, start_new_session=True)

    def health():
        for name, proc in processes.items():
            if proc.poll() is not None:
                raise RuntimeError(f'Test {label}: {name} exited with {proc.returncode}')
            if name in STACK and 'process has died' in (folder/f'{name}.log').read_text():
                raise RuntimeError(f'Test {label}: {name} child exited')

    def rows(name):
        file = folder / name
        return list(csv.DictReader(file.open())) if file.exists() else []

    try:
        print(f'Test {label} starting', flush=True)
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
                    and '[NavFn] Array is 200 x 200' in (folder/'nav.log').read_text()):
                break
            if time.monotonic() > deadline:
                raise RuntimeError(f'Test {label} readiness timeout')
            time.sleep(0.5)
        for _ in range(15):
            time.sleep(1)
            health()
        groups = {p.pid: name for name,p in processes.items()}
        known = set()

        def process_sample(timestamp, writer):
            for entry in Path('/proc').iterdir():
                if not entry.name.isdecimal():
                    continue
                try:
                    raw = (entry/'stat').read_text()
                    comm, fields = raw.split('(',1)[1].rsplit(')',1)
                    fields = fields.split()
                    group = groups.get(int(fields[2]))
                    pid = int(entry.name)
                    if group and (comm != 'ros2' or pid in groups):
                        writer.writerow((timestamp,pid,group,comm,int(fields[11])+int(fields[12])))
                        known.add(pid)
                except (OSError,ValueError,IndexError):
                    continue

        with (folder/'cpu.csv').open('x', newline='', buffering=1) as out, \
             (folder/'process-cpu.csv').open('x',newline='',buffering=1) as proc_out:
            proc_writer=csv.writer(proc_out)
            proc_writer.writerow(('monotonic_ns','pid','group','command','ticks'))
            writer = csv.writer(out)
            writer.writerow('monotonic_ns user nice system idle iowait irq softirq steal probe_ticks recorder_ticks'.split())
            first = cpu_sample(processes)
            writer.writerow(first)
            process_sample(first[0],proc_writer)
            start_wall = first[0] / 1e9
            print(f'Test {label} recording 60 wall seconds', flush=True)
            for second in range(2, 61, 2):
                time.sleep(max(0.0, start_wall + second - time.monotonic()))
                health()
                sample=cpu_sample(processes)
                writer.writerow(sample)
                process_sample(sample[0],proc_writer)
        time.sleep(2)
        print(f'Test {label} measurement complete', flush=True)
    finally:
        for name, proc in reversed(list(processes.items())):
            stop_group(proc)
        verify_idle()
        print(f'Test {label} cleaned up', flush=True)


if __name__ == '__main__':
    subprocess.run(['sha256sum', '-c', str(base/'project.sha256')], check=True)
    run('stationary', recorder=False)
    subprocess.run(['sha256sum', '-c', str(base/'project.sha256')], check=True)
