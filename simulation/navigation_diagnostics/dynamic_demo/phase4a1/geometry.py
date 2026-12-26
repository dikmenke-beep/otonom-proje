"""Reconstruct the collision surfaces and evaluate swept upright cylinders."""
import csv
import json
import subprocess
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from scipy.ndimage import label
from scipy.optimize import brentq
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
PACKAGE = Path('/opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_world')
RADIUS = 0.15
HEIGHT = 0.50
LIFT = 0.002
MARGIN = 0.05


def clip(points, z, sign):
    output = []
    for a, b in zip(points, np.roll(points, -1, axis=0)):
        inside_a, inside_b = sign*(a[2]-z) >= 0, sign*(b[2]-z) >= 0
        if inside_a:
            output.append(a)
        if inside_a != inside_b:
            output.append(a + (b-a)*(z-a[2])/(b[2]-a[2]))
    return np.asarray(output)


def reconstruct():
    source = ET.parse(PACKAGE / 'model.sdf')
    world = ET.parse(HERE.parent / 'dynamic_world.sdf')
    meshes, polygons = {}, {}
    for collision in source.findall('.//collision'):
        mesh = collision.find('geometry/mesh')
        if mesh is None:
            continue
        name = collision.get('name')
        other = world.find(f'.//collision[@name="{name}"]')
        assert other.findtext('pose') == collision.findtext('pose')
        assert other.findtext('geometry/mesh/scale') == mesh.findtext('scale')
        assert other.findtext('geometry/mesh/uri') == mesh.findtext('uri')
        pose = np.fromstring(collision.findtext('pose'), sep=' ')
        filename = PACKAGE / 'meshes' / mesh.findtext('uri').split('/')[-1]
        raw = subprocess.check_output([HERE / 'build/mesh_triangles', filename], text=True)
        triangles = np.fromstring(raw, sep=' ').reshape(-1, 3, 3)
        scale = np.fromstring(mesh.findtext('scale'), sep=' ')
        points = triangles.reshape(-1, 3) * scale
        triangles = (Rotation.from_euler('xyz', pose[3:]).apply(points) + pose[:3]).reshape(-1, 3, 3)
        meshes[name] = triangles
        sliced = [clip(clip(t, LIFT, 1), LIFT+HEIGHT, -1) for t in triangles]
        projected = [p[:, :2] for p in sliced if len(p)]
        # Each end / limb mesh is a convex, capped hexagonal prism. Its
        # cross-section includes the solid interior. The body is a wall shell.
        if filename.name == 'hexagon.dae':
            points = np.concatenate(projected)
            projected = [points[ConvexHull(points).vertices]]
        polygons[name] = projected
    assert len(meshes) == 6
    return meshes, polygons


def cross(a, b):
    return a[..., 0]*b[..., 1] - a[..., 1]*b[..., 0]


def point_segment(p, a, b):
    delta = b-a
    norm = np.sum(delta*delta, axis=-1)
    w = np.sum((p-a)*delta, axis=-1) / np.maximum(norm, 1e-30)
    return np.linalg.norm(p-a-np.clip(w, 0, 1)[..., None]*delta, axis=-1)


def intersects(a, b, c, d):
    ab, cd = b-a, d-c
    divisor = cross(ab, cd)
    valid = np.abs(divisor) > 1e-13
    divisor = np.where(valid, divisor, 1)
    t, u = cross(c-a, cd)/divisor, cross(c-a, ab)/divisor
    return valid & (t > 0) & (t < 1) & (u > 0) & (u < 1)


def clearance(a, b, polygons):
    a, b = np.asarray(a), np.asarray(b)
    out = np.full(np.broadcast_shapes(a.shape[:-1], b.shape[:-1]), np.inf)
    for polygon in polygons:
        signs = []
        for c, d in zip(polygon, np.roll(polygon, -1, axis=0)):
            gap = np.minimum.reduce(np.broadcast_arrays(point_segment(a, c, d), point_segment(b, c, d),
                                     point_segment(c, a, b), point_segment(d, a, b)))
            out = np.minimum(out, np.where(intersects(a, b, c, d), 0, gap))
            signs.append(cross(d-c, b-c))
        signed = np.asarray(signs)
        area = abs(np.sum(cross(polygon, np.roll(polygon, -1, axis=0)))) if len(polygon) else 0
        if area > 1e-10:
            inside = np.all(signed >= -1e-12, axis=0) | np.all(signed <= 1e-12, axis=0)
            out = np.where(inside, 0, out)
    return out


def recorded_paths():
    from nav_msgs.msg import Path as PathMessage
    from rclpy.serialization import deserialize_message

    baseline = ROOT / 'phase15j'
    with (baseline / 'goal-windows.jsonl').open() as file:
        windows = [json.loads(line) for line in file]
    start = windows[4]['monotonic_ns']
    end = windows[5]['monotonic_ns']
    paths = []
    with (baseline / 'evidence/index.jsonl').open() as index, (baseline / 'evidence/messages.cdr').open('rb') as data:
        for line in index:
            row = json.loads(line)
            if row['topic'] != '/plan' or not start <= row['monotonic_ns'] < end:
                continue
            data.seek(row['offset'])
            msg = deserialize_message(data.read(row['length']), PathMessage)
            # The baseline mission expresses its world offsets relative to the
            # live initial map pose (approximately 0, 0, 0), at this spawn.
            xy = np.asarray([(p.pose.position.x, p.pose.position.y) for p in msg.poses])
            paths.append((row, xy + (-2.0, -0.5)))
    return paths, windows


def movement(name, start, end, polys, others):
    wall = {key: float(clearance(start, end, polygon)-RADIUS) for key, polygon in polys.items()}
    cylinders = {key: float(point_segment(center, start, end)-2*RADIUS) for key, center in others.items()}
    return dict(name=name, start=list(start), end=list(end), wall_clearance_m=wall,
                cylinder_clearance_m=cylinders, minimum_clearance_m=min(*wall.values(), *cylinders.values()))


def connectivity(polys, columns, windows, selected, config):
    # Conservative four-neighbor grid for the actual mission's circular
    # footprint, with padding for the grid and a modest extra clearance.
    step, robot_radius = .025, .175
    xs = np.arange(-3.2, 3.201, step)
    ys = np.arange(-2.55, 2.551, step)
    x, y = np.meshgrid(xs, ys)
    points = np.stack((x, y), axis=-1)
    walls = np.minimum.reduce([clearance(points, points, shapes) for shapes in polys.values()])
    goals = {'SPAWN': (-2.0, -.5)}
    goals.update({w['goal']: (w['target_x'] - 2, w['target_y'] - .5)
                  for w in windows if w['phase'] == 'begin'})
    scenarios = {
        'baseline': {},
        '3_complete': {'3': selected},
        '3_full_sweep': {'3': [columns['3'], selected]},
        '4_outbound_or_return_full_sweep': {'3': selected, '4': [columns['4'], config['4']['end']]},
        '4_held': {'3': selected, '4': config['4']['end']},
        '7_full_sweep_4_returned': {'3': selected, '7': [columns['7'], config['7']['end']]},
        '7_held_4_returned': {'3': selected, '7': config['7']['end']},
    }
    report = {}
    for scenario, overrides in scenarios.items():
        free = walls >= robot_radius
        for name, original in columns.items():
            obstacle = np.asarray(overrides.get(name, original))
            if obstacle.ndim == 1:
                start = end = obstacle
            else:
                start, end = obstacle
            free &= point_segment(points, start, end) >= robot_radius + RADIUS
        regions, _ = label(free)
        goal_cells = {name: (round((pos[1]-ys[0])/step), round((pos[0]-xs[0])/step))
                      for name, pos in goals.items()}
        group = int(regions[goal_cells['SPAWN']])
        reachable = [name for name, cell in goal_cells.items() if group and regions[cell] == group]
        report[scenario] = dict(reachable=reachable, inaccessible=sorted(set(goals)-set(reachable)),
                                connected_grid_cells=int(np.sum(regions == group)) if group else 0)
    return dict(grid_m=step, robot_clearance_radius_m=robot_radius, goals=goals, scenarios=report,
                column_4_to_7_final_physical_gap_m=float(
                    np.linalg.norm(np.asarray(columns['4']) - config['7']['end'])-2*RADIUS),
                nominal_robot_diameter_m=0.30)


def failed_contact(polys):
    failed = HERE.parent / 'phase4a_evidence/final'
    with (failed / 'contacts.csv').open() as file:
        event = next(row for row in csv.DictReader(file) if 'dynamic_column_3' in row['collision'])
    with (failed / 'poses.csv').open() as file:
        rows = {int(row['iteration']): row for row in csv.DictReader(file)
                if row['kind'] == 'collision' and 'dynamic_column_3' in row['entity']}
    tick = int(event['iteration'])
    a, b = np.asarray([1.1,-1.1]), np.asarray([1.395,-2.056])
    axis = (b-a)/np.linalg.norm(b-a)
    selected = polys['right_hand']
    def gap(time):
        point = a + (time-2)*.08*axis
        return float(clearance(point, point, selected)-RADIUS)
    return dict(event=event, before_contact_pose=rows[tick-1], after_contact_pose=rows[tick],
                predicted_contact_sim_s=brentq(gap, 11, 13),
                predicted_gap_before_contact_m=gap((tick-1)/1000))


def main(output):
    meshes, polys = reconstruct()
    paths, windows = recorded_paths()
    record, path = paths[0]
    config = json.loads((HERE.parent / 'obstacle_config.json').read_text())['columns']
    columns = {'3': (1.1, -1.1), '4': (0, 1.1), '7': (-1.1, 1.1)}
    columns.update({name: pos for name, pos in [('one_one', (-1.1,-1.1)), ('one_two',(-1.1,0)),
                    ('two_one',(0,-1.1)), ('two_two',(0,0)), ('three_two',(1.1,0)), ('three_three',(1.1,1.1))]})
    a = np.array(columns['3'])
    old = np.array(config['3']['end'])
    x, y = np.meshgrid(np.arange(-0.60, 2.41, .01), np.arange(-2.50, 0.11, .01))
    targets = np.column_stack((x.ravel(), y.ravel()))
    crossed = np.zeros(len(targets), dtype=bool)
    path_distance = np.full(len(targets), np.inf)
    for c, d in zip(path[:-1], path[1:]):
        crossed |= intersects(a, targets, c, d)
        path_distance = np.minimum(path_distance, point_segment(targets, c, d))
    eligible = crossed & (path_distance >= .40)
    targets, distances = targets[eligible], path_distance[eligible]
    others = {key: np.asarray(value) for key, value in columns.items() if key != '3'}
    minima = np.full(len(targets), np.inf)
    for polygon in polys.values():
        minima = np.minimum(minima, clearance(a, targets, polygon)-RADIUS)
    for center in others.values():
        minima = np.minimum(minima, point_segment(center, a, targets)-2*RADIUS)
    candidates = []
    for i in np.argsort(minima)[::-1]:
        target = np.round(targets[i], 6)
        if any(np.linalg.norm(target - item['end']) < 0.08 for item in candidates):
            continue
        item = movement('candidate', a, target, polys, others)
        item['endpoint_path_clearance_m'] = float(distances[i])
        item['travel_m'] = float(np.linalg.norm(target - a))
        candidates.append(item)
        if len(candidates) == 12:
            break
    review = [movement('rejected_3', a, old, polys, others)]
    for number in ('4', '7'):
        start, end = (np.asarray(config[number][key]) for key in ('start', 'end'))
        stationary = {k: np.asarray(v) for k, v in columns.items() if k != number}
        review.append(movement(f'{number}_outbound', start, end, polys, stationary))
        if number == '4':
            review.append(movement('4_return', end, start, polys, stationary))
    output.mkdir(exist_ok=True)
    np.savetxt(output / 'g2_g3_first_plan_world.csv', path, delimiter=',', header='x,y', comments='')
    with (output / 'wall_triangles_world.csv').open('w') as file:
        writer = csv.writer(file)
        writer.writerow(['collision', 'triangle', 'vertex', 'x', 'y', 'z'])
        for name, triangles in meshes.items():
            for index, triangle in enumerate(triangles):
                for vertex, point in enumerate(triangle):
                    writer.writerow([name, index, vertex, *point])
    selected = np.array([.91, -2.22])
    selected_item = movement('selected', a, selected, polys, others)
    selected_item['endpoint_path_clearance_m'] = float(np.min(point_segment(selected, path[:-1], path[1:])))
    selected_item['crossings'] = []
    for c, d in zip(path[:-1], path[1:]):
        if intersects(a, selected, c, d):
            fraction = cross(c-a, d-c)/cross(selected-a, d-c)
            selected_item['crossings'].append((a + fraction*(selected-a)).tolist())
    for item in review[1:]:
        later_others = {key: np.asarray(value) for key, value in columns.items()}
        later_others['3'] = selected
        del later_others[item['name'][0]]
        item['with_column_3_at_selected_target'] = movement(item['name'], np.asarray(item['start']),
            np.asarray(item['end']), polys, later_others)
    result = dict(selected=selected_item, connectivity=connectivity(polys, columns, windows, selected, config),
                  failed_contact=failed_contact(polys), path_record=record, plans_in_window=len(paths), positive_clearance_candidates=int((minima>=MARGIN).sum()),
                  endpoint_grid_eligible=len(targets), screening_clearance_m=MARGIN, candidates=candidates, review=review,
                  mesh_bounds={name: [t.min(axis=(0,1)).tolist(),t.max(axis=(0,1)).tolist()] for name,t in meshes.items()})
    (output / 'geometry.json').write_text(json.dumps(result, indent=2)+'\n')
    for item in candidates + review:
        print(item['name'], item['end'], item['minimum_clearance_m'], item.get('endpoint_path_clearance_m'))


if __name__ == '__main__':
    main(Path(sys.argv[1]))
