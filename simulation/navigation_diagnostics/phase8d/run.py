import csv
import os
from pathlib import Path
import signal
import subprocess
import time

home = Path.home()
here = Path.cwd()
processes = {}
names = {'gz', 'gazebo', 'ros2', 'parameter_bridg', 'controller_serv',
         'planner_server', 'bt_navigator', 'collision_monit', 'async_slam_tool',
         'rviz2', 'ruby', '_ros2_daemon'}
active = subprocess.check_output(['ps', '-eo', 'stat=,comm='], text=True)
assert subprocess.run(['sha256sum', '-c', 'project.sha256']).returncode == 0
assert not any(line.split()[1] in names and not line.split()[0].startswith('Z')
               for line in active.splitlines()), 'Conflicting process detected'
os.environ.update(TURTLEBOT3_MODEL='burger', DISPLAY=':0', LIBGL_ALWAYS_SOFTWARE='1',
                  GALLIUM_DRIVER='llvmpipe', ROS_LOG_DIR=str(here/'ros'),
                  ROS_DOMAIN_ID='79', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                  GZ_PARTITION='tb3-phase8d-79', PYTHONDONTWRITEBYTECODE='1')


def start(name, *args):
    with open(f'{name}.log', 'x') as out:
        proc = subprocess.Popen(args, stdout=out, stderr=subprocess.STDOUT, start_new_session=True)
    processes[name] = proc
    return proc


def health():
    for name, proc in processes.items():
        if name in {'gazebo', 'slam', 'nav'} and 'process has died' in Path(f'{name}.log').read_text():
            raise RuntimeError(f'{name} child process died')
        if name != 'mission' and proc.poll() is not None:
            raise RuntimeError(f'{name} exited with {proc.returncode}')


def cleanup():
    for name, proc in reversed(list(processes.items())):
        if proc.poll() is None:
            print(f'Stopping {name}', flush=True)
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGTERM)
                try:
                    proc.wait(4)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
        # Handle descendants left behind by a launch process that exited early.
        try:
            os.killpg(proc.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass


def cpu_row():
    fields = Path('/proc/stat').read_text().splitlines()[0].split()
    recorder = processes.get('recorder')
    stat = Path(f'/proc/{recorder.pid}/stat').read_text().rsplit(')', 1)[1].split()
    return [time.monotonic_ns(), *map(int, fields[1:9]), int(stat[11])+int(stat[12])]


try:
    start('gazebo', 'ros2', 'launch', str(home/'turtlebot3_world_optimized.launch.py'),
          'gui:=false', 'use_sim_time:=true', 'x_pose:=-2.0', 'y_pose:=-0.5')
    start('slam', 'ros2', 'launch', 'slam_toolbox', 'online_async_launch.py',
          f'slam_params_file:={home}/slam_config.yaml', 'use_sim_time:=true')
    start('nav', 'ros2', 'launch', str(home/'tb3_nav2_trial/navigation.launch.py'))
    start('recorder', 'python3', '-B', '-u', 'record.py')
    deadline = time.monotonic() + 85
    while not Path('recorder.ready').exists():
        health()
        if time.monotonic() > deadline:
            raise RuntimeError('Recorder readiness timeout')
        time.sleep(0.25)
    health()
    before = cpu_row()
    initial_size = Path('trace.csv').stat().st_size
    for _ in range(8):
        time.sleep(1)
        health()
    after = cpu_row()
    core_percent = 100 * (after[-1] - before[-1]) / os.sysconf('SC_CLK_TCK') / ((after[0] - before[0]) / 1e9)
    print(f'Recorder preflight: {core_percent:.2f}% of one vCPU over 8 wall seconds (optimization target 15%).', flush=True)
    if Path('trace.csv').stat().st_size <= initial_size:
        raise RuntimeError('Recorder failed preflight. No goals sent.')
    trace = Path('trace.csv')
    if not all(topic in trace.read_text() for topic in ('/clock,', '/odom,', '/tf,')):
        raise RuntimeError('Recorder is missing live input data')
    if 'Managed nodes are active' not in Path('nav.log').read_text():
        raise RuntimeError('Nav2 did not activate')
    endpoints = Path('topic_endpoints.json').read_text()
    if not all(name in endpoints for name in ('/cmd_vel_nav', '/cmd_vel', 'controller_server', 'collision_monitor')):
        raise RuntimeError('Velocity publisher discovery incomplete')
    print('Recorder ready. Starting the only mission invocation.', flush=True)
    mission = start('mission', 'python3', '-B', '-u', 'run_four_goals.py')
    with open('cpu.csv', 'x', newline='', buffering=1) as out:
        writer = csv.writer(out)
        writer.writerow('monotonic_ns user nice system idle iowait irq softirq steal recorder_ticks'.split())
        deadline = time.monotonic() + 1370
        while mission.poll() is None:
            health()
            writer.writerow(cpu_row())
            if time.time() - Path('trace.csv').stat().st_mtime > 12:
                raise RuntimeError('Diagnostic trace stopped updating')
            if time.monotonic() > deadline:
                raise RuntimeError('Mission supervisor timeout')
            time.sleep(2)
        writer.writerow(cpu_row())
    print(f'Mission exited {mission.returncode}', flush=True)
    time.sleep(1)
finally:
    cleanup()
