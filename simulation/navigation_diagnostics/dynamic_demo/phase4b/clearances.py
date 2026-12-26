"""Recheck swept and terminal clearances using the measured endpoints."""
import json
from pathlib import Path
import sys
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent/'phase4a1'))
from geometry import connectivity, movement, reconstruct

CONFIG = json.loads((HERE.parent/'obstacle_config.json').read_text())['columns']
INITIAL = {n: item['start'] for n,item in CONFIG.items()}
INITIAL.update(one_one=(-1.1,-1.1), one_two=(-1.1,0), two_one=(0,-1.1),
               two_two=(0,0), three_two=(1.1,0), three_three=(1.1,1.1))


def check(summary, walls, windows):
    positions = dict(INITIAL)
    sweeps = []
    actual_config = {n: dict(item) for n,item in CONFIG.items()}
    for entry in summary['movements']:
        n = str(entry['column'])
        endpoint = entry['final_xyz'][:2]
        if entry['action']=='outbound':
            actual_config[n]['end'] = endpoint
        swept = movement(f'{n}_{entry["action"]}', np.array(positions[n]), np.array(endpoint), walls,
                         {name: np.array(value) for name,value in positions.items() if name!=n})
        assert swept['minimum_clearance_m'] > 0
        sweeps.append(swept)
        positions[n] = endpoint
    # Evaluate the final measured return pose as the home pose during the 7 sweep.
    initial = dict(INITIAL, **{'4': positions['4']})
    reachable = connectivity(walls,initial,windows,positions['3'],actual_config)
    assert all(not state['inaccessible'] for state in reachable['scenarios'].values())
    return dict(sweeps=sweeps, connectivity=reachable, final_passage_m=summary['final_passage_m'])


if __name__=='__main__':
    _,walls = reconstruct()
    windows = [json.loads(line) for line in (HERE.parents[1]/'phase15j/goal-windows.jsonl').read_text().splitlines()]
    for name in sys.argv[1:]:
        folder = Path(name)
        summary = json.loads((folder/'summary.json').read_text())
        report = check(summary,walls,windows)
        (folder/'measured_clearances.json').write_text(json.dumps(report,indent=2)+'\n')
