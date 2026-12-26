"""Phase 15J mission (START -> G1..G7 -> START) with moving columns.

The navigation logic is the validated Phase 15J mission, imported unchanged.
This file only adds: moving the columns at the right goal, retrying a goal
that fails, and a short summary at the end.
"""
import argparse
import importlib.util
from pathlib import Path
import sys
import time

import rclpy

import columns

MISSION = Path.home() / 'navigation_diagnostics/phase15j/mission.py'
RETRIES = 2

spec = importlib.util.spec_from_file_location('phase15j_mission', MISSION)
mission = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mission)


def log(text):
    print(text, flush=True)


class DynamicMission(mission.Mission):
    move_columns = True

    def __init__(self, node):
        super().__init__(node)
        self.summary = []

    def navigate(self, label, x, y, yaw):
        clock = self.latest.get('/clock')
        if clock is not None:
            log(f'[dynamic] goal {label} start sim_s={clock.clock.sec + clock.clock.nanosec * 1e-9:.2f}')
        if self.move_columns:
            columns.trigger(label, log=log)
        began = time.monotonic()
        for attempt in range(1, RETRIES + 2):
            try:
                super().navigate(label, x, y, yaw)
                self.summary.append((label, 'OK', attempt, time.monotonic() - began))
                return
            except RuntimeError as exc:
                log(f'[dynamic] goal {label} attempt {attempt} failed: {exc}')
                self.cancel()
                self.active_goal = None
                if attempt > RETRIES:
                    self.summary.append((label, 'FAILED', attempt, time.monotonic() - began))
                    raise
                log(f'[dynamic] retrying goal {label} in 3 s')
                deadline = time.monotonic() + 3
                while time.monotonic() < deadline:
                    rclpy.spin_once(self.node, timeout_sec=0.1)

    def print_summary(self):
        log('========== DYNAMIC MISSION SUMMARY ==========')
        for label, state, attempts, duration in self.summary:
            moving = [n for n, c in columns.COLUMNS.items() if c['goal'] == label]
            note = f'  (column {moving[0]} moved)' if moving and self.move_columns else ''
            log(f'Goal {label:5s} {state:6s} attempts {attempts}  {duration:6.1f} s{note}')
        log('=============================================')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--static', action='store_true',
                        help='do not move the columns (baseline run)')
    options = parser.parse_args()
    DynamicMission.move_columns = not options.static
    rclpy.init()
    node = rclpy.create_node('tb3_dynamic_mission')
    run = DynamicMission(node)
    code = 1
    try:
        run.run(goal_1_only=False)
        log('Mission succeeded and returned to START')
        code = 0
    except (RuntimeError, KeyboardInterrupt) as exc:
        log(f'Mission stopped: {exc}')
    finally:
        run.print_summary()
        if rclpy.ok():
            run.cancel()
            node.destroy_node()
            rclpy.shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
