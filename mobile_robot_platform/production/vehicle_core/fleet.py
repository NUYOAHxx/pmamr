"""Prepare a common scene and one immutable task or ordered patrol per robot."""
import argparse
from copy import deepcopy
from pathlib import Path
import re

from vehicle_core.course import digest, load_case, prepare, read_json, require, vector, verify_run, write_json
from vehicle_core.traffic import assignment, schedule, validate_zones, overlap, parked_vehicles
from vehicle_core.course import finite
from vehicle_core.model import Pose


def shared_policy(data, robots):
    policy = data['shared_start']
    require(isinstance(policy, dict) and set(policy) == {'center_map', 'interval_s', 'min_distance_m', 'rule'},
            'invalid shared_start fields')
    vector(policy['center_map'], 3, 'shared start')
    require(policy['rule'] in ('time', 'distance', 'any', 'all'), 'invalid shared start rule')
    for key in ('interval_s', 'min_distance_m'):
        require(finite(policy[key], key) > 0, 'positive release thresholds required')
    require(policy['interval_s'] < 2400, 'interval exceeds queue timeout')
    return dict(policy, order=list(robots))


def prepare_fleet(config, root, *, common_settings=None):
    data = read_json(config)
    source = (config.parent / data['course']).resolve()
    common = read_json(source) if common_settings is None else deepcopy(common_settings)
    require('fleet' not in common and not root.exists(), 'use a single course template and a new run directory')
    robots = {row['robot']: row for row in data['robots']}
    require(len(robots) == len(data['robots']), 'duplicate robot')
    patrol = any("patrol" in robot for robot in robots.values())
    if patrol:
        require("shared_start" not in data and
                all(r.get("patrol") for r in robots.values()), "patrol requires separate starts and all routes")
    policy = shared_policy(data, robots) if 'shared_start' in data else None
    for robot in robots.values():
        if policy:
            require('start_center_map' not in robot, 'use parking_center_map with shared_start')
            vector(robot.get('parking_center_map'), 3, 'parking position')
            robot['start_center_map'] = policy['center_map']
        else:
            vector(robot['start_center_map'], 3, 'robot start')
    for task in data['tasks']:
        vector(task['goal_center_map'], 3, 'task goal')
    jobs = assignment({name: item['start_center_map'] for name, item in robots.items()}, data['tasks'])
    from vehicle_core.recovery import validate_bays
    zones = validate_zones(data.get('zones', {}), jobs)
    cases = {}
    for name, robot in robots.items():
        settings = deepcopy(common)
        settings.update(robot=name, vehicle=robot['vehicle'], start_center_map=robot['start_center_map'],
                        goal_center_map=jobs[name]['goal_center_map'])
        if patrol:
            settings['fleet'] = dict(patrol=robot['patrol'])
            if data.get('supply'):
                settings['fleet']['supply'] = True
                if "standby" in robot:
                    settings["fleet"]["standby"] = robot["standby"]
        if 'comparison' in jobs[name]:
            settings['comparison'] = jobs[name]['comparison']
        if 'navigation' in robot:
            settings['navigation'] = robot['navigation']
        if 'nav_tuning' in robot:
            settings['nav_tuning'] = robot['nav_tuning']
        if 'native_sensors' in robot:
            settings['native_sensors'] = robot['native_sensors']
        if policy:
            settings['fleet'] = dict(shared_start=policy, parking_center_map=robot['parking_center_map'])
        try:
            cases[name] = load_case(source, settings)
        except ValueError as exc:
            raise ValueError(f"{name}：{exc}") from exc
    if policy:
        parked = parked_vehicles(next(iter(cases.values())).settings)
        for index, (name, case) in enumerate(cases.items()):
            gap = max(.05, case.settings['clearance_m']['vehicle'])
            start = case.model.envelope_pose(case.model.base(case.start))
            require(not any(overlap(start, model.envelope_pose(base), gap) for model, base in parked.values()),
                    f'parked vehicle blocks shared start for {name}')
            for other in list(cases.values())[index+1:]:
                slot = Pose(*other.settings['fleet']['parking_center_map'])
                require(not overlap(start, other.model.envelope_pose(other.model.base(slot)), gap),
                        f'{other.robot} parking blocks departure of {name}')
                require(not overlap(other.model.envelope_pose(other.model.base(other.start)),
                                    case.model.envelope_pose(case.model.base(case.goal)), gap),
                        f'{name} destination blocks later departure')
    if data.get("supply"):
        from vehicle_core.supply import validate
        validate({n:c.settings for n,c in cases.items()}, {n:c.model for n,c in cases.items()})
    analysis = None
    require(type(data.get('auto_zones',False)) is bool,'auto_zones must be boolean')
    if data.get('auto_zones'):
        from vehicle_core.aisles import analyze,review
        reference = next(iter(cases.values()))
        analysis = analyze(reference.planning_grid,{k:c.model for k,c in cases.items()},
                           reference.settings['clearance_m'],zones)
        zones = validate_zones(analysis['zones'],jobs)
    dependencies = schedule(cases, jobs)
    bays = validate_bays(data.get('pullouts',{}),cases)
    leader = min(robots)
    for name, case in cases.items():
        case.settings.setdefault('fleet', {}).update(clock_owner=leader, roster=sorted(robots), task=jobs[name],
                                                     conflicts=dependencies[name], zones=zones,pullouts=bays)
    root.mkdir(mode=0o700)
    if analysis is not None:
        review(root,reference.planning_grid,analysis)
    for name, case in cases.items():
        prepare(source, root / name, case.settings)
    write_json(root / 'fleet.json', {name: digest(root / name / 'manifest.json') for name in sorted(cases)})
    return dependencies


def members(root):
    roster = read_json(root / 'fleet.json')
    require(2 <= len(roster) <= 9, 'invalid fleet size')
    for name, expected in roster.items():
        require(re.fullmatch('[a-z][a-z0-9_]*', name) and digest(root / name / 'manifest.json') == expected,
                'invalid fleet member or changed manifest')
    require({path.parent.name for path in root.glob('*/manifest.json')} == set(roster), 'fleet roster incomplete')
    return sorted(roster)


def load_fleet(root):
    cases = {name: verify_run(root / name) for name in members(root)}
    jobs = {name: case.settings['fleet']['task'] for name, case in cases.items()}
    dependencies = schedule(cases, jobs)
    reference = cases[min(cases)]
    from vehicle_core.recovery import validate_bays
    validate_bays(reference.settings["fleet"].get("pullouts",{}),cases)
    for name, case in cases.items():
        group = case.settings['fleet']
        require(('patrol' in group) == ('patrol' in reference.settings['fleet']), 'inconsistent patrol roster')
        require(group.get('pullouts',{}) == reference.settings['fleet'].get('pullouts',{}), 'pullout mismatch')
        require(group.get('roster') == sorted(cases), 'prepare a fresh fleet run with the current model roster')
        require(group.get('shared_start') == reference.settings['fleet'].get('shared_start'), 'queue mismatch')
        require(case.settings.get('parked', []) == reference.settings.get('parked', []), 'fleet parking mismatch')
        require(case.robot == name and group['clock_owner'] == min(cases) and group['conflicts'] == dependencies[name]
                and group['zones'] == reference.settings['fleet']['zones'],
                'inconsistent fleet dispatch')
        for key in ('usd', 'map_yaml', 'clearance_m', 'measurement_range_m', 'floor_z_m', 'floor_clearance_m','low_rtf',
                    'physics_scene_prim', 'map_from_world', 'coverage',
                    'registration_anchors'):
            require(case.settings[key] == reference.settings[key], f'fleet mismatch: {key}')
    if any(c.settings["fleet"].get("supply") for c in cases.values()):
        from vehicle_core.supply import validate
        validate({n:c.settings for n,c in cases.items()}, {n:c.model for n,c in cases.items()})
    return cases


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--run', type=Path, required=True)
    args = parser.parse_args()
    print(prepare_fleet(args.config.resolve(), args.run.resolve()))


if __name__ == '__main__':
    main()
