"""Run the first three protected Phase 15J goals through the stock mission client."""
import importlib.util
from pathlib import Path
import sys

import rclpy

HERE=Path(__file__).resolve().parent
sys.path.append(str(HERE.parent/'phase4e1'))
from mission_events import observed_mission_class


def main(folder):
    if Path.cwd()!=folder or not (folder/'mission-authorized.json').is_file():
        raise SystemExit('Missing supervised diagnostic authorization')
    spec=importlib.util.spec_from_file_location('timed_baseline',HERE.parents[1]/'phase15j'/'mission_full.py')
    timed=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(timed)
    timed.mission.GOALS=timed.mission.GOALS[:3]
    assert [int(x[0]) for x in timed.mission.GOALS]==[1,2,3]
    rclpy.init(args=[])
    node=rclpy.create_node('tb3_numbered_mission')
    mission=observed_mission_class(timed.TimedMission,folder)(node)
    try:
        mission.run(False)
        print('Diagnostic G1, G2 and G3 succeeded',flush=True)
        return 0
    except (RuntimeError,KeyboardInterrupt) as exc:
        print(f'Diagnostic interrupted: {exc}',flush=True)
        return 1
    finally:
        if rclpy.ok():
            mission.cancel()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__=='__main__':
    if len(sys.argv)!=3 or sys.argv[1]!='--execute-autonomous':
        raise SystemExit('Use the supervised diagnostic launcher')
    raise SystemExit(main(Path(sys.argv[2]).resolve()))
