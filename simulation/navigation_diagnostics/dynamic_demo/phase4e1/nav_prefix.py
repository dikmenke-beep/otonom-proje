"""Use the validated process-specific overlays and isolated output paths."""
import os
from pathlib import Path
import sys

root=Path(__file__).resolve().parents[1].parent
exe=Path(sys.argv[1]).resolve()
if exe==Path('/opt/ros/jazzy/lib/nav2_controller/controller_server'):
    prior=os.getenv('AMENT_PREFIX_PATH','')
    os.environ['AMENT_PREFIX_PATH']=str(root/'phase14c/overlay')+(':'+prior if prior else '')
    os.environ['PHASE14C_DWB_OUTPUT']=os.environ['PHASE4E_OUTPUT']
    os.execv(exe,sys.argv[1:])
if exe==Path('/opt/ros/jazzy/lib/nav2_planner/planner_server'):
    os.execv(sys.executable,[sys.executable,'-B',str(root/'phase11c/planner_recovery.py'),
                             *sys.argv[1:],'--ros-args','--log-level','navfn_stagnation:=debug'])
raise SystemExit(f'Unexpected diagnostic prefix target {exe}')
