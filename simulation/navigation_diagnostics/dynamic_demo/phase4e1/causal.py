"""Independent causal observation in immutable world cells."""
from dataclasses import dataclass
from math import atan2, cos, sin, floor, hypot

from live_evidence import PathRecord, assess

STEP=.05


def cell(x,y):
    return floor(x/STEP),floor(y/STEP)


def footprint(points):
    occupied=set()
    for a,b in zip(points,points[1:]):
        n=max(1,int(hypot(b[0]-a[0],b[1]-a[1])/.02)+1)
        for i in range(n+1):
            x=a[0]+(b[0]-a[0])*i/n
            y=a[1]+(b[1]-a[1])*i/n
            cx,cy=cell(x,y)
            for dx in range(-4,5):
                for dy in range(-4,5):
                    xx,yy=cx+dx,cy+dy
                    if hypot((xx+.5)*STEP-x,(yy+.5)*STEP-y)<=.15:
                        occupied.add((xx,yy))
    return frozenset(occupied)


@dataclass
class Trial:
    column: int
    goal_uuid: str
    original: PathRecord
    baseline_lethal: frozenset
    initial_center: tuple
    motion_ns: int | None = None
    scan_ns: int | None = None
    mark_ns: int | None = None
    blocked: frozenset = frozenset()
    candidate_plan: int | None = None
    followed_samples: int = 0
    candidate_path: tuple = ()
    route_origin: tuple = ()
    max_route_displacement_m: float = 0.
    last_native_sample_ns: int = -1


def find_scan_hit(scan, sensor, target, initial):
    x,y,heading=sensor
    # Match multiple returns near the moved cylinder's predicted surface.
    # Keep the original-cylinder footprint out of the detection condition.
    matches=0
    for index,r in enumerate(scan.ranges):
        if not scan.range_min<=r<=scan.range_max:
            continue
        angle=heading+scan.angle_min+index*scan.angle_increment
        point=(x+r*cos(angle),y+r*sin(angle))
        if abs(hypot(point[0]-target[0],point[1]-target[1])-.15)<=.035 and hypot(
                point[0]-initial[0],point[1]-initial[1])>.20:
            matches+=1
    return matches


def lethal_grid(grid,to_world):
    # Transform each full grid using that message's stamped origin (including
    # angle), not an index shared by rolling costmaps.
    native=hasattr(grid,'metadata')
    info=grid.metadata if native else grid.info
    pose=info.origin
    width=info.size_x if native else info.width
    lethal=254 if native else 100
    q=pose.orientation
    ang=atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    c,s=cos(ang),sin(ang)
    points=[]
    resolution=info.resolution
    for i,value in enumerate(grid.data):
        if value!=lethal:
            continue
        x=(i%width+.5)*resolution
        y=(i//width+.5)*resolution
        points.append((pose.position.x+c*x-s*y,pose.position.y+s*x+c*y))
    return frozenset(cell(x,y) for x,y in to_world(points))


def make_candidate(trial, new_plan_ns, goal, path):
    if None in (trial.motion_ns,trial.scan_ns,trial.mark_ns):
        return None
    following=PathRecord(new_plan_ns,goal,footprint(path))
    return assess(trial.original,trial.motion_ns,trial.scan_ns,trial.mark_ns,trial.blocked,following)
