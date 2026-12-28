"""Cross-check synchronized fleet GT after each individual trial passes."""
from contextlib import ExitStack
from itertools import zip_longest
import json
from math import hypot

from evaluation.verify import recompute
from vehicle_core.course import read_json, require
from vehicle_core.fleet import members
from vehicle_core.model import recorded_model, raw_pose, Pose, wrap
from vehicle_core.departure import DepartureQueue
from vehicle_core.protocol import NANO
from vehicle_core.traffic import check_sweeps


def check_recovery(rows, previous):
    """Check the synchronized peer hold, independently of the Nav2 action log."""
    active = [(name, row['retreat']) for name,row in rows.items() if row.get('retreat')]
    require(len(active)<=1, 'simultaneous fleet retreats')
    if not active:
        return
    name, req = active[0]
    peer = req['winner']
    row = rows[name]
    require(peer in rows and peer != name and req['owner']==name and row['phase']=='nav'
            and req.get('visit',0)==row.get('visit',0), 'invalid retreat participants or visit')
    require(0 <= row['stamp_ns'] - req['token'] < 45*NANO, 'retreat outside recovery window')
    prior = previous.get(name,{}).get('retreat')
    if prior:
        require(all(req[k]==prior[k] for k in ('winner','bay','token')), 'changed retreat assignment')
    if req['state']=='retreat':
        require(rows[peer].get('yielding') is True, 'passing vehicle released during retreat')
    elif req['state']=='hold':
        require(row.get('yielding') is True and not any(row['drive_vxyw']), 'refuge hold lost')
    else:
        require(req['state']=='resume', 'unknown recovery phase')


def verify_frames(streams, models, settings=None, departures=None, supply=None, traffic=None, clock=None):
    names = list(models)
    queue = None
    if settings:
        policy = settings[names[0]]['fleet'].get('shared_start')
        require(all(case['fleet'].get('shared_start') == policy for case in settings.values()), 'queue mismatch')
        if policy:
            queue = DepartureQueue(settings[names[0]], models)
    previous = {}
    count = 0
    radii = {name: max(hypot(*corner) for corner in model.footprint) for name, model in models.items()}
    for lines in zip_longest(*(streams[name] for name in names)):
        require(None not in lines, 'fleet trace lengths differ')
        rows = {name: json.loads(line) for name, line in zip(names, lines, strict=True)}
        require(len({row['stamp_ns'] for row in rows.values()}) == 1, 'fleet clock mismatch')
        if clock is not None:
            stamp=rows[names[0]]['stamp_ns']
            if not clock and any(row['phase']=='nav' for row in rows.values()):
                clock['start']=stamp
            if clock and 'end' not in clock and all(row['phase']=='done' and
                    row.get('visit',0)+1==row.get('visit_count',1) for row in rows.values()):
                clock['end']=stamp
        check_recovery(rows,previous)
        if supply is not None:
            from vehicle_core.supply import A, B
            b = rows[B]
            stamp = b["stamp_ns"]
            supply.setdefault("first",stamp)
            if rows[A]["dispatched"]:
                supply.setdefault("resume",stamp)
            if b["dispatched"]:
                if b.get("alternate"):
                    supply["alternate"] = True
                supply["dispatch"].setdefault(b["visit"], stamp)
            if b.get("arrival_sha256"):
                supply["arrival"][b["visit"]] = stamp
                if b["visit"] == 3:
                    supply["parked"] = models[B].envelope_pose(Pose(*settings[B]["map_from_world"]).compose(raw_pose(b)))
        moves = {}
        if queue:
            expected = queue.candidate(previous)
            actual = [name for name, row in rows.items() if row['reset']]
            require(actual == ([expected] if expected else []), 'shared departure order, timing or clearance mismatch')
            if expected:
                queue.advance()
                if departures is not None:
                    departures.append(dict(robot=expected, stamp_ns=rows[expected]['stamp_ns'],
                                           parking_xyz=previous[expected]['xyz'], start_xyz=rows[expected]['xyz']))
        for name, row in rows.items():
            if queue:
                released = name in queue.order[:queue.index]
                require(row['dispatched'] is released and (row['phase'] != 'idle') == released,
                        'shared start dispatch mismatch')
                if released:
                    require(not row['queued'], 'released robot still queued')
                if not released or row['reset']:
                    center = models[name].center(raw_pose(row))
                    case = settings[name]
                    target = queue.start if released else Pose(*case['map_from_world']).inverse().compose(
                        Pose(*case['fleet']['parking_center_map']))
                    require(hypot(center.x-target.x, center.y-target.y) <= .001
                            and abs(wrap(center.yaw-target.yaw)) <= .001
                            and abs(row['xyz'][2]-case['floor_z_m']) <= 1e-6
                            and not any(row['drive_vxyw']), 'invalid parking or release pose')
            elif row['phase'] not in ('idle', 'ready'):
                require(row['dispatched'] and all(item['phase'] != 'idle' for item in rows.values()),
                        f'{name} moved before fleet reset')
            before = previous.get(name, row)
            delta = (row['stamp_ns'] - before['stamp_ns']) / NANO
            if traffic is not None:
                stats = traffic.setdefault(name, dict(yield_ns=0, reservation_ns=0, retreats=0))
                elapsed = row['stamp_ns'] - before['stamp_ns']
                if before.get('yielding') and before['phase']=='nav':
                    stats['yield_ns'] += elapsed
                if before['phase']=='ready' and not before['dispatched'] and 'visit' in before:
                    stats['reservation_ns'] += elapsed
                if row.get('retreat') and row['retreat']['token']==row['stamp_ns']:
                    stats['retreats'] += 1
            speeds = [item['drive_vxyw'] for item in (before, row)]
            if 'physical' in row:
                speeds.append(row['measured_vxyw'])
            reach = delta * (max(hypot(*speed[:2]) for speed in speeds)
                             + radii[name] * max(abs(speed[2]) for speed in speeds))
            if row['reset'] and queue:
                before = row
            elif row['reset']:
                require(hypot(*(new-old for new, old in zip(row['xyz'][:2], before['xyz'][:2], strict=True))) <= (.00005 if 'physical' in row else 1e-6),
                        'fleet reset moved a staged robot')
            moves[name] = models[name].envelope_pose(raw_pose(before)), reach
        check_sweeps(moves, settings[names[0]].get('clearance_m', {}).get('vehicle', .01) if settings else .01)
        previous = rows
        count += 1
    require(count > 0, 'empty fleet evidence')
    require(not queue or queue.index == len(names), 'incomplete shared departures')
    return count


def recompute_fleet(root):
    names = members(root)
    results = {name: recompute(root / name) for name in names}
    if any(result['status'] != 'passed' for result in results.values()):
        return {'status': 'failed', 'robots': results}
    models, settings, departures = {}, {}, []
    with ExitStack() as stack:
        streams = {}
        for name in names:
            case = read_json(root / name / 'case.json')
            require(case['robot'] == name and case['fleet']['clock_owner'] == names[0]
                    and case['fleet']['roster'] == names, 'fleet member mismatch')
            if settings:
                first = settings[names[0]]
                require(all(case.get(key) == first.get(key) for key in (
                    'usd', 'map_yaml', 'map_from_world', 'floor_z_m', 'floor_clearance_m',
                    'physics_scene_prim', 'coverage', 'clearance_m', 'parked', 'registration_anchors')),
                    'fleet scene or registration mismatch')
            models[name] = recorded_model(case)
            settings[name] = case
            streams[name] = stack.enter_context((root / name / 'raw_gt.jsonl').open(encoding='utf-8'))
        supply = dict(arrival={}, dispatch={}) if any(s["fleet"].get("supply") for s in settings.values()) else None
        traffic, clock = {}, {}
        frames = verify_frames(streams, models, settings, departures, supply, traffic, clock)
        if supply is not None:
            from vehicle_core.supply import verify
            verify(read_json(root / "supply.json"), supply, settings, models)
    return {'status': 'passed', 'robots': results, 'synchronized_frames': frames, 'departures': departures, 'traffic': traffic,
            'elapsed_s': (clock['end']-clock['start'])/NANO if 'end' in clock else None}
