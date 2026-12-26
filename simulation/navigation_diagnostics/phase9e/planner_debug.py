import os
from pathlib import Path
import sys

argv = sys.argv[1:]
assert Path(argv[0]).name == 'planner_server', argv[0]
argv.extend(['--ros-args','--log-level','rclcpp:=debug'])
Path('planner-argv.txt').write_text('\n'.join(argv)+'\n')
os.execv(argv[0],argv)
