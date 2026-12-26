"""Read-only event journal and conservative causal evidence check."""
from dataclasses import dataclass
import json
from pathlib import Path


class Journal:
    def __init__(self, directory):
        self.file=(Path(directory)/'live-events.jsonl').open('x')

    def record(self, kind, sim_ns, goal_uuid, payload):
        self.file.write(json.dumps(dict(kind=kind,sim_ns=sim_ns,goal_uuid=goal_uuid,payload=payload))+'\n')
        self.file.flush()

    def close(self):
        self.file.close()


@dataclass(frozen=True)
class PathRecord:
    sim_ns: int
    goal_uuid: str
    # Adapter rasterizes the remaining path plus footprint in a common,
    # immutable evaluation grid; coordinates and transform stamp are logged.
    footprint_cells: frozenset[tuple[int,int]]


def assess(original, motion_start_ns, matched_scan_ns, marking_ns, newly_lethal_cells, subsequent):
    if original.goal_uuid!=subsequent.goal_uuid:
        return 'different_goal'
    if not original.sim_ns<=motion_start_ns<matched_scan_ns<=marking_ns<subsequent.sim_ns:
        return 'no_causal_order'
    blocked=original.footprint_cells & newly_lethal_cells
    if not blocked:
        return 'no_new_obstruction_on_original_path'
    if subsequent.footprint_cells & blocked:
        return 'subsequent_path_still_blocked'
    return 'candidate_obstacle_driven_replan'
