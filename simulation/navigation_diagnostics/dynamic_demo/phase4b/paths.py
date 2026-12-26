"""Extract baseline global plans and identify the test reference for each leg."""
import json
from pathlib import Path
import sys

import numpy as np
from nav_msgs.msg import Path as PathMessage
from rclpy.serialization import deserialize_message

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'phase4a1'))
from geometry import intersects, point_segment


def extract():
    baseline = HERE.parents[1] / 'phase15j'
    windows = [json.loads(line) for line in (baseline/'goal-windows.jsonl').read_text().splitlines()]
    columns = json.loads((HERE.parent/'obstacle_config.json').read_text())['columns']
    references = {}
    for number, column in columns.items():
        goal = column['goal']
        begin, end = (windows[i]['monotonic_ns'] for i in ((goal-1)*2, (goal-1)*2+1))
        start, target = map(np.asarray, (column['start'], column['end']))
        records = []
        with (baseline/'evidence/index.jsonl').open() as index, (baseline/'evidence/messages.cdr').open('rb') as binary:
            for line in index:
                row = json.loads(line)
                if row['topic'] != '/plan' or not begin <= row['monotonic_ns'] < end:
                    continue
                binary.seek(row['offset'])
                message = deserialize_message(binary.read(row['length']), PathMessage)
                # The baseline's map origin corresponds to its world spawn.
                xy = np.array([(p.pose.position.x-2, p.pose.position.y-.5) for p in message.poses])
                if len(xy) < 2:
                    continue
                records.append(dict(record=row, crossings=int(intersects(start,target,xy[:-1],xy[1:]).sum()),
                                    endpoint_distance_m=float(point_segment(target,xy[:-1],xy[1:]).min()),
                                    xy=xy.tolist()))
        if not records or records[0]['crossings']!=1:
            raise RuntimeError(f'First reference plan for column {number} does not cross the prescribed sweep')
        references[number] = records
    return references


if __name__=='__main__':
    Path(sys.argv[1]).write_text(json.dumps(extract()))
