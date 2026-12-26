"""Summarize recorded mission evidence without inferring an unobserved result."""
import csv
import itertools
import json
from math import dist
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

sys.path.append(str(Path(__file__).resolve().parents[1]/'phase4e1'))
from resources import cpu_busy


def main(folder):
    def json_rows(name):
        path=folder/name
        if path.exists():
            with path.open() as stream:
                for line in stream:
                    if line.endswith('\n'):
                        yield json.loads(line)

    def csv_rows(name):
        with (folder/name).open() as stream:
            yield from csv.DictReader(stream)

    action=list(json_rows('mission-events.jsonl'))
    goals={i:dict(status='UNVERIFIED') for i in range(1,9)}
    start=next((x['sim_s'] for x in action if x['kind']=='accepted'),None)
    last=max((x['sim_s'] for x in action),default=None)
    for event in action:
        goals[event['stage']].update(event)
        if event['kind']=='accepted':
            goals[event['stage']]['status']='ACCEPTED'
            goals[event['stage']]['accepted_s']=event['sim_s']

    obstacle={}
    endpoints={3:(.91,-2.22),4:(.5724,1.6779),7:(-1.1,.55)}
    for n,target in endpoints.items():
        events=list(csv_rows(f'events-{n}.csv'))
        obstacle[n]=dict(events=events,target=target,min_center_motion_m=None,min_center_parked_m=None,
                         endpoint_error_m=None,final_xy=None)
    previous=None
    travel=0.
    minimum_gap=None
    for _, group in itertools.groupby(csv_rows('poses.csv'),key=lambda r:r['iteration']):
        xy={}
        xy8=None
        robot=None
        for row in group:
            pos=(float(row['x']),float(row['y']))
            entity=row['entity']
            if row['kind']=='robot':
                robot=pos
                stamp=float(row['sim_s'])
            if row['kind']=='collision':
                for n in endpoints:
                    if f'/model/dynamic_column_{n}/' in entity:
                        xy[n]=pos
                if '/model/' in entity and '/one_two' in entity:
                    xy8=pos
        if robot is None:
            continue
        if start is not None and start<=stamp<=last:
            travel+=dist(previous,robot) if previous else 0.
            previous=robot
        for n,pos in xy.items():
            entry=obstacle[n]
            entry['final_xy']=pos
            entry['endpoint_error_m']=dist(pos,endpoints[n])
            active=next((e['state'] for e in reversed(entry['events']) if float(e['sim_s'])<=stamp),None)
            key=('min_center_motion_m' if active in ('MOVING','BRAKING','SETTLING') else
                 'min_center_parked_m' if active=='SUCCESS' else None)
            if key:
                val=dist(pos,robot)
                entry[key]=min(entry[key],val) if entry[key] is not None else val
        if xy8 and 7 in xy:
            minimum_gap=dist(xy8,xy[7])-.30

    sensors=[r for r in json_rows('ros-index.jsonl') if r['topic']=='/scan']
    native=list(json_rows('native-snapshots.jsonl'))
    readings=list(json_rows('resources.jsonl'))
    index=list(json_rows('adapter-events.jsonl'))
    authoritative={'command_write','controller_ack','physical_motion_observed','physical_lidar_candidate',
                   'new_lethal_obstruction','causal_classification','trial_result','safe_trigger_opportunity_missed',
                   'brake_write','column3_goal_handoff'}
    collisions=[r for r in csv_rows('contacts.csv') if not (
        'ground_plane' in r['collision']+r['other'] and
        any(w in r['collision']+r['other'] for w in ('wheel_left','wheel_right','caster')))]
    sdf=ET.parse(folder/'test_world.sdf')
    report=dict(goals=goals,obstacles=obstacle,commands=list(csv_rows('commands.csv')),final_7_8_gap_m=minimum_gap,
                travel_m_during_recorded_action_window=travel if start is not None else None,
                action_window_sim_s=last-start if start is not None else None,
                unintended_contacts=len(collisions),first_unintended_contact=next(iter(collisions),None),
                collision_cylinders=len(sdf.findall('.//collision/geometry/cylinder')),
                visual_cylinders=len(sdf.findall('.//visual/geometry/cylinder')),
                selected_events=[r for r in index if r['kind'] in authoritative],
                resources=dict(vcpus=readings[0]['vcpus'],
                    cpu_mean_pct=cpu_busy(readings[0],readings[-1]),
                    cpu_peak_sample_pct=max((cpu_busy(a,b) for a,b in zip(readings,readings[1:])),default=None),
                    min_memory_available_mib=min(r['memory_available_kib'] for r in readings)/1024,
                    peak_total_stack_rss_mib=max(sum(g['rss_kib'] for g in r['process_groups'].values())
                                                 for r in readings)/1024,
                    disk_initial_free_bytes=readings[0]['disk_free_bytes'],
                    disk_last_free_bytes=readings[-1]['disk_free_bytes'],
                    scans=len(sensors),
                    max_scan_gap_sim_s=max((b['source_sim_s']-a['source_sim_s'] for a,b in zip(sensors,sensors[1:])),default=None),
                    max_scan_gap_wall_s=max(((b['receipt_ns']-a['receipt_ns'])/1e9 for a,b in zip(sensors,sensors[1:])),default=None),
                    rtf=(native[-1]['native_stats_s']-native[0]['native_stats_s'])/
                        ((native[-1]['wall_ns']-native[0]['wall_ns'])/1e9) if len(native)>1 else None))
    (folder/'mission-summary.json').write_text(json.dumps(report,indent=2)+'\n')


if __name__=='__main__':
    main(Path(sys.argv[1]))
