"""Move the dynamic Gazebo columns with the set_pose service.

Can be used on its own to test a column:
    python3 columns.py 4          # move column 4 to its end point
    python3 columns.py 4 --back   # move it back to its start point
"""
import argparse
import math
import subprocess
import threading
import time

WORLD = 'default'
SPEED = 0.25      # m/s, column speed
STEP = 0.2        # s, time between pose updates

# World coordinates (same frame as the SDF and mission GOALS).
# goal  = mission goal label during which the column moves
# delay = seconds after that goal is sent before the column starts moving
COLUMNS = {
    3: dict(model='dynamic_column_3', goal='3', delay=0.0,
            start=(1.10, -1.10), end=(0.91, -2.22)),   # crossing: G2 -> G3
    4: dict(model='dynamic_column_4', goal='5', delay=0.0,
            start=(0.00, 1.10), end=(0.55, 1.95)),     # move and stop: G4 -> G5, closes the wall gap
    7: dict(model='dynamic_column_7', goal='7', delay=0.0,
            start=(-1.10, 1.10), end=(-1.10, 0.50)),    # close the 7-8 gap: G6 -> G7
}


def set_pose(model, x, y):
    request = f'name: "{model}", position: {{x: {x:.4f}, y: {y:.4f}, z: 0.0}}'
    result = subprocess.run(
        ['gz', 'service', '-s', f'/world/{WORLD}/set_pose',
         '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
         '--timeout', '1000', '--req', request],
        capture_output=True, text=True, timeout=5)
    return 'data: true' in result.stdout


def move(number, back=False, log=print):
    column = COLUMNS[number]
    a, b = (column['end'], column['start']) if back else (column['start'], column['end'])
    distance = math.dist(a, b)
    duration = distance / SPEED
    log(f'[columns] column {number} moving {a} -> {b} ({distance:.2f} m, {duration:.1f} s)')
    began = time.monotonic()
    failures = 0
    while True:
        t = min(1.0, (time.monotonic() - began) / duration)
        x = a[0] + (b[0] - a[0]) * t
        y = a[1] + (b[1] - a[1]) * t
        if not set_pose(column['model'], x, y):
            failures += 1
        if t >= 1.0:
            break
        time.sleep(STEP)
    if failures:
        log(f'[columns] column {number}: {failures} set_pose calls failed')
    log(f'[columns] column {number} arrived at {b}')


def trigger(goal_label, log=print):
    """Start, in the background, every column that belongs to this goal."""
    threads = []
    for number, column in COLUMNS.items():
        if column['goal'] != goal_label:
            continue

        def run(number=number, delay=column['delay']):
            time.sleep(delay)
            move(number, log=log)

        thread = threading.Thread(target=run, daemon=True)
        thread.start()
        threads.append(thread)
    return threads


def reset(log=print):
    for number, column in COLUMNS.items():
        ok = set_pose(column['model'], *column['start'])
        log(f'[columns] column {number} reset to start: {"ok" if ok else "FAILED"}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('column', type=int, choices=sorted(COLUMNS), nargs='?')
    parser.add_argument('--back', action='store_true', help='move back to the start point')
    parser.add_argument('--reset', action='store_true', help='put every column at its start')
    options = parser.parse_args()
    if options.reset:
        reset()
    elif options.column:
        move(options.column, back=options.back)
    else:
        parser.print_help()
