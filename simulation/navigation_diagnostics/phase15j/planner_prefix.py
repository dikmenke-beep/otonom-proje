"""Select each overlay only in its corresponding Nav2 process."""
import os
from pathlib import Path
import sys

root = Path(__file__).resolve().parent
executable = Path(sys.argv[1]).resolve()
if executable == Path("/opt/ros/jazzy/lib/nav2_controller/controller_server"):
    prior = os.environ.get("AMENT_PREFIX_PATH", "")
    os.environ["AMENT_PREFIX_PATH"] = str(root.parent / "phase14c" / "overlay") + (":" + prior if prior else "")
    os.environ["PHASE14C_DWB_OUTPUT"] = str(root)
    os.execv(executable, sys.argv[1:])
if executable == Path("/opt/ros/jazzy/lib/nav2_planner/planner_server"):
    wrapper = root.parent / "phase11c/planner_recovery.py"
    os.execv(sys.executable, [sys.executable, "-B", str(wrapper), *sys.argv[1:],
                             "--ros-args", "--log-level", "navfn_stagnation:=debug"])
raise SystemExit(f"Unexpected process for diagnostic prefix: {executable}")
