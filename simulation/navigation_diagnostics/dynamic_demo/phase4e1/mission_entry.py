"""Phase 15J's mission with the separate Phase 4E.1 action event feed."""
import importlib.util
from pathlib import Path
import sys

from mission_events import observed_mission_class

HERE=Path(__file__).resolve().parent


def run(folder):
    spec=importlib.util.spec_from_file_location('baseline_timed_mission',HERE.parents[1]/'phase15j/mission_full.py')
    timed=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(timed)
    timed.mission.Mission=observed_mission_class(timed.TimedMission,folder)
    sys.argv=[sys.argv[0]]
    return timed.mission.main()


if __name__=='__main__':
    if len(sys.argv)!=3 or sys.argv[1]!='--execute-autonomous':
        raise SystemExit('This mission entry requires an explicitly authorized supervisor launch.')
    folder=Path(sys.argv[2]).resolve()
    if (not (folder/'mission-authorized.json').is_file() or not (folder/'startup.ready').is_file()
            or Path.cwd()!=folder):
        raise SystemExit('Missing supervisor authorization, readiness, or evidence directory.')
    raise SystemExit(run(folder))
