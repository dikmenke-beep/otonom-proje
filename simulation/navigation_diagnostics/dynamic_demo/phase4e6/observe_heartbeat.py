"""Record periodic atomic heartbeat publications without touching ROS or Gazebo."""
import json
from pathlib import Path
import sys
import time


def monitor(folder):
    path=folder/'heartbeat.json'
    last=None
    with (folder/'heartbeat-observed.jsonl').open('x',buffering=8192) as stream:
        while not (folder/'shutdown.txt').exists():
            try:
                heartbeat=json.loads(path.read_text())
            except FileNotFoundError:
                pass
            else:
                if heartbeat['wall_ns']!=last:
                    last=heartbeat['wall_ns']
                    stream.write(json.dumps(dict(observed_wall_ns=time.monotonic_ns(),heartbeat=heartbeat))+'\n')
            time.sleep(.02)


if __name__=='__main__':
    monitor(Path(sys.argv[1]))
