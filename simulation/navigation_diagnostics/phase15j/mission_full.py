"""Record diagnostics around the validated mission entry point."""
import importlib.util
import json
from pathlib import Path
import time

import rclpy
from nav2_msgs.srv import GetCostmap
from rosidl_runtime_py.convert import message_to_ordereddict

mission_path = Path("/home/rosuser/navigation_diagnostics/phase15j/mission.py")
spec = importlib.util.spec_from_file_location("validated_mission", mission_path)
mission = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mission)


def event(label, phase, **fields):
    with Path("goal-windows.jsonl").open("a") as log:
        log.write(json.dumps(dict(goal=label, phase=phase,
                                  monotonic_ns=time.monotonic_ns(),
                                  wall_ns=time.time_ns(), **fields)) + "\n")


class TimedMission(mission.Mission):
    def save_progress_evidence(self, label):
        folder = Path(f'goal-{label}-progress-failure')
        folder.mkdir(exist_ok=False)
        path = self.latest.get('/plan')
        if path is not None:
            data = message_to_ordereddict(path)
            data['receipt_monotonic_s'] = self.received['/plan']
            (folder/'last-plan.json').write_text(json.dumps(data))
        local = self.node.create_client(GetCostmap, '/local_costmap/get_costmap')
        clients = {'global': self.costmap, 'local': local}
        deadline = time.monotonic() + 2.0
        requests = {}
        while time.monotonic() < deadline:
            for key, client in clients.items():
                if key not in requests and client.service_is_ready():
                    requests[key] = client.call_async(GetCostmap.Request())
            if len(requests) == len(clients) and all(f.done() for f in requests.values()):
                break
            rclpy.spin_once(self.node, timeout_sec=0.05)
        for name, future in requests.items():
            if not future.done():
                continue
            grid = future.result().map
            data = message_to_ordereddict(grid.metadata)
            data.update(header=message_to_ordereddict(grid.header),
                        captured_monotonic_ns=time.monotonic_ns(), timing='after progress abort')
            (folder/f'{name}.json').write_text(json.dumps(data))
            (folder/f'{name}.bin').write_bytes(bytes(grid.data))

    def navigate(self, label, x, y, yaw):
        temporary = Path("active-goal.tmp")
        temporary.write_text(("8" if label == "START" else label) + "\n")
        temporary.replace("active-goal")
        event(label, "begin", target_x=x, target_y=y)
        try:
            super().navigate(label, x, y, yaw)
        except RuntimeError:
            if self.active_goal is None and self.result and self.result.done():
                if self.result.result().result.error_code == 105:
                    try:
                        self.save_progress_evidence(label)
                    except Exception as exc:
                        print(f'Costmap evidence capture failed: {exc}', flush=True)
            raise
        finally:
            event(label, "end")


mission.Mission = TimedMission

if __name__ == "__main__":
    raise SystemExit(mission.main())
