import csv
import json
import math
import re
import tempfile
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
    if 'PASS stock and diagnostic behavior equivalence' not in (folder.parent/'phase14c/offline-checks.txt').read_text():
        raise RuntimeError('DWB offline equivalence gate did not pass. No launch.')
    if not (folder/'offline-passed.ready').is_file():
        raise RuntimeError('Required offline validation did not pass. No launch.')
    if any((folder/f'{name}.log').exists() for name in ('gazebo', 'slam', 'nav', 'mission')):
        raise RuntimeError('Phase 15D already attempted. No additional launch.')
    env = os.environ | dict(TURTLEBOT3_MODEL='burger', DISPLAY=':0', LIBGL_ALWAYS_SOFTWARE='1',
                            GALLIUM_DRIVER='llvmpipe', ROS_LOG_DIR=str(folder/'ros'),
                            ROS_DOMAIN_ID='90', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                            GZ_PARTITION='tb3-phase15j-90', PYTHONDONTWRITEBYTECODE='1',
                            NAVFN208_OUTPUT_ROOT=str(folder))
    processes = {}

    def start(name, *args):
        if name in ('rviz', 'gazebo_gui'):
            args = ('nice', '-n', '10', *args)
        elif name == 'evidence':
            args = ('nice', '-n', '3', *args)

        with (folder/f'{name}.log').open('x') as out:
            processes[name] = subprocess.Popen(args, stdout=out, stderr=subprocess.STDOUT,
                                               cwd=folder, env=(
        env | dict(
            LP_NUM_THREADS='1' if name in ('rviz', 'gazebo_gui') else '2',
            QT_QPA_PLATFORM='xcb'
        )
    ), start_new_session=True)

    def health():
        for name, proc in processes.items():
            if name != 'mission' and proc.poll() is not None:
                raise RuntimeError(f'{name} exited with {proc.returncode}')
            if name in STACK and 'process has died' in (folder/f'{name}.log').read_text():
                raise RuntimeError(f'{name} child exited')

    def verify_runtime():
        overlay = str(base.parent/'phase11c/overlay/lib/libnav2_navfn_planner.so')
        stock = '/opt/ros/jazzy/lib/libnav2_navfn_planner.so'
        planners = [line.split(None, 2) for line in subprocess.check_output(
            ['ps', '-eo', 'pid=,pgid=,comm='], text=True).splitlines()]
        matches = [int(pid) for pid, group, comm in planners
                   if group == str(processes['nav'].pid) and comm == 'planner_server']
        if len(matches) != 1:
            raise RuntimeError(f'Expected one experiment planner, found {matches}')
        pid, = matches
        maps = Path(f'/proc/{pid}/maps').read_text().splitlines()
        libraries = [line for line in maps if 'libnav2_navfn_planner.so' in line]
        if not any(line.endswith(' ' + overlay) for line in libraries) or any(
                stock in line for line in libraries):
            raise RuntimeError(f'Unexpected loaded NavFn mappings: {libraries}')
        controller = [int(candidate) for candidate, group, comm in planners
                      if group == str(processes['nav'].pid) and comm == 'controller_serv']
        if len(controller) != 1:
            raise RuntimeError(f'Expected one experiment controller, found {controller}')
        controller_pid, = controller
        controller_map = Path(f'/proc/{controller_pid}/maps').read_text().splitlines()
        diagnostic = str(base.parent/'phase14c/overlay/lib/libphase14c_dwb_diagnostic.so')
        controller_libraries = [line for line in controller_map if
                                'libphase14c_dwb_diagnostic.so' in line or 'libdwb_core.so' in line]
        if not any(line.endswith(' ' + diagnostic) for line in controller_libraries):
            raise RuntimeError('Controller diagnostic overlay was not loaded. No goal sent.')
        if not any(line.endswith(' /opt/ros/jazzy/lib/libdwb_core.so') for line in controller_libraries):
            raise RuntimeError('Controller does not use installed DWB. No goal sent.')
        (folder/'runtime-controller.txt').write_text(
            f'controller_server PID {controller_pid}\n' + '\n'.join(controller_libraries) + '\n')
        print(f'Runtime controller PID {controller_pid} mapped {diagnostic}', flush=True)
        live = json.loads((folder/'startup.ready').read_text())
        if not all(live.get(name) for name in ('clock', 'odom', 'map', 'tf')):
            raise RuntimeError(f'Missing live ROS data: {live}')
        log = (folder/'nav.log').read_text()
        capture = Path(re.search(r'NavFn diagnostic evidence directory: ([^\n]+)', log)[1].strip())
        with tempfile.NamedTemporaryFile(dir=capture) as probe:
            probe.write(b'phase15j writable')
            probe.flush()
        destination = folder/'capture'
        destination.symlink_to(capture, target_is_directory=True)
        (folder/'runtime-library.txt').write_text(
            f'planner_server PID {pid}\n' + '\n'.join(libraries) + '\n'
            + f'Capture directory writable: {capture}\n')
        print(f'Runtime planner PID {pid} mapped {overlay}', flush=True)
        return pid

    def resource_sample(pid):
        status = Path(f'/proc/{pid}/status').read_text()
        rss = int(re.search(r'^VmRSS:\s+(\d+)', status, re.MULTILINE)[1])
        available = int(re.search(r'^MemAvailable:\s+(\d+)',
                                 Path('/proc/meminfo').read_text(), re.MULTILINE)[1])
        pressure = {name: Path(f'/proc/pressure/{name}').read_text()
                    for name in ('cpu', 'memory')}
        fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
        return dict(monotonic_ns=time.monotonic_ns(), planner_ticks=int(fields[11])+int(fields[12]),
                    planner_rss_kib=rss, available_kib=available, pressure=pressure)

    def rows(name):
        file = folder / name
        return list(csv.DictReader(file.open())) if file.exists() else []

    def verify_capture():
        endpoints = json.loads((folder/'recorder.ready').read_text())
        expected = {'/cmd_vel_nav', '/cmd_vel', '/odom'}
        if set(endpoints) != expected or not all(endpoints.values()):
            raise RuntimeError('Missing command or odometry publisher. No goal sent.')
        samples = {topic: [] for topic in expected}
        records = rows('commands-odom.csv')
        now = time.monotonic_ns()
        for row in records:
            topic = row['topic']
            if topic not in samples:
                raise RuntimeError('Unexpected recorder topic. No goal sent.')
            received = int(row['monotonic_ns'])
            stamp = int(row['stamp_ns'])
            columns = ['linear_x', 'linear_y', 'angular_z']
            if topic == '/odom':
                columns += ['x', 'y', 'yaw']
            if received <= 0 or received > now or stamp < 0 or not all(
                    math.isfinite(float(row[column])) for column in columns):
                raise RuntimeError('Invalid recorder CSV row. No goal sent.')
            samples[topic].append((received, stamp))
        odometry = samples['/odom']
        recent = [stamp for received, stamp in odometry if now-received < 2_500_000_000]
        if len(recent) < 2 or recent[-1] <= recent[0]:
            raise RuntimeError('Recorder has no fresh advancing odometry. No goal sent.')
        result = {
            'stationary_samples': {topic: len(entries) for topic, entries in samples.items()},
            'latest_odom_wall_age_s': (now-odometry[-1][0])/1e9,
            'latest_odom_sim_stamp_ns': recent[-1],
            'verified_publishers': endpoints,
        }
        (folder/'recorder-preflight.json').write_text(json.dumps(result, indent=2))
        print(f'Recorder healthy: {result["stationary_samples"]}, '
              f'latest odom age {result["latest_odom_wall_age_s"]:.3f}s', flush=True)

    try:
        print('Launching stationary preflight', flush=True)
        start('gazebo', 'ros2', 'launch', str(home/'turtlebot3_world_optimized.launch.py'),
              'gui:=false', 'use_sim_time:=true', 'x_pose:=-2.0', 'y_pose:=-0.5')
        start('slam', 'ros2', 'launch', 'slam_toolbox', 'online_async_launch.py',
              f'slam_params_file:={home}/slam_config.yaml', 'use_sim_time:=true')
        start('nav', 'ros2', 'launch', str(home/'tb3_nav2_trial/navigation.launch.py'),
              '--launch-prefix', f'python3 -B {base/"planner_prefix.py"}',
              '--launch-prefix-filter', 'planner_server|controller_server')
        start('probe', 'python3', '-B', '-u', str(base/'observe.py'))
        start('evidence', 'python3', '-B', '-u',
              str(base/'record_evidence.py'))

        deadline = time.monotonic() + 80
        while True:
            health()
            scans = rows('scan.csv')
            stats = rows('gazebo-stats.csv')
            if ('Managed nodes are active' in (folder/'nav.log').read_text()
                    and len(scans) >= 3 and len(stats) >= 3
                    and int(stats[-1]['simulation_ns']) > int(stats[0]['simulation_ns'])
                    and 'NavFn diagnostic evidence directory:' in (folder/'nav.log').read_text()
                    and (folder/'startup.ready').exists()
                    and (folder/'recorder.ready').exists()):
                break
            if time.monotonic() > deadline:
                raise RuntimeError('Phase 15G readiness timeout')
            time.sleep(0.5)
        pid = verify_runtime()

        print("Starting RViz", flush=True)

        start('rviz', 'rviz2', '-d',
              str(base/'live.rviz'),
              '--ros-args', '-p', 'use_sim_time:=true')

        time.sleep(45)
        health()

        print("Starting minimal Gazebo GUI", flush=True)

        start('gazebo_gui', 'gz', 'sim', '-g', '-v2',
              '--render-engine-gui', 'ogre',
              '--gui-config',
              str(base.parent/'minimal_gazebo.config'))

        time.sleep(10)

        subprocess.run([
            'gz', 'service', '-s', '/world/default/control',
            '--reqtype', 'gz.msgs.WorldControl',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', '5000',
            '--req', 'pause: false'
        ], env=env, check=True, timeout=10)

        time.sleep(15)
        health()

        resources = [resource_sample(pid)]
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
        resources.append(resource_sample(pid))
        (folder/'resources.json').write_text(json.dumps(resources, indent=2))
        print(f'Preflight memory available {resources[-1]["available_kib"]/1024:.0f} MiB, '
              f'planner RSS {resources[-1]["planner_rss_kib"]/1024:.1f} MiB', flush=True)
        memory_full = float(re.search(r'^full avg10=([\d.]+)',
                                    resources[-1]['pressure']['memory'], re.MULTILINE)[1])
        if min(sample['available_kib'] for sample in resources) < 512*1024 or memory_full >= 1.0 or busy >= 95:
            raise RuntimeError('Unexpected resource pressure. No goal sent.')
        if rtf<.25 or gap>=2.5 or len(scan)<10:
            raise RuntimeError('Stationary timing unstable. No goal sent.')
        verify_capture()
        if not (folder/'evidence.ready').exists():
            raise RuntimeError(
                'Evidence recorder not ready. No goal sent.'
            )

        print('Preflight passed; invoking the full autonomous mission once',flush=True)
        start('mission','python3','-B','-u',str(base/'mission_full.py'))
        mission = processes['mission']
        with (folder/'cpu.csv').open('x',newline='',buffering=1) as out:
            writer=csv.writer(out)
            writer.writerow('monotonic_ns user nice system idle iowait irq softirq steal probe_ticks recorder_ticks'.split())
            deadline=time.monotonic()+2650
            while mission.poll() is None:
                health()
                writer.writerow(cpu_sample(processes))
                resources.append(resource_sample(pid))
                if time.monotonic()>deadline:
                    raise RuntimeError('Mission supervisor timeout')
                time.sleep(2)
            writer.writerow(cpu_sample(processes))
        print(f'Mission exit {mission.returncode}',flush=True)
        resources.append(resource_sample(pid))
        (folder/'resources.json').write_text(json.dumps(resources, indent=2))
    finally:
        for name, proc in reversed(list(processes.items())):
            stop_group(proc)
        verify_idle()
        print('All test processes stopped', flush=True)


if __name__ == '__main__':
    subprocess.run(['sha256sum', '-c', str(base/'project.sha256')], check=True)
    try:
        run()
    finally:
        subprocess.run(['sha256sum', '-c', str(base/'project.sha256')], check=True)
