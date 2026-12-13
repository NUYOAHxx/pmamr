"""Recompute acceptance from the USD world samples and prepared case, without ROS or Isaac."""
import argparse
import json
from math import atan2, cos, degrees, hypot, pi, remainder, sin
from pathlib import Path

from vehicle_core.course import CASE_NAME, SETTLED_SECONDS, digest, read_json, require, under, verify_run, write_json
from vehicle_core.model import STOP, load_model
from vehicle_core.protocol import NANO, validate_sample


POSITION_LIMIT_M = 0.003
YAW_LIMIT_RAD = pi / 60


def center_in_map(sample, case):
    x, y, _ = sample['xyz']
    qx, qy, qz, qw = sample['xyzw']
    require(abs(sample['xyz'][2] - case['floor_z_m']) <= 1e-6 and max(abs(qx), abs(qy)) <= 1e-6,
            'raw GT is outside the planar case')
    world_angle = 2 * atan2(qz, qw)
    dx, dy, phi = case['map_from_world']
    ox, oy = (case['vehicle_model'][key] for key in ('center_x', 'center_y'))
    angle = world_angle + phi
    return (dx + cos(phi) * x - sin(phi) * y + ox * cos(angle) - oy * sin(angle),
            dy + sin(phi) * x + cos(phi) * y + ox * sin(angle) + oy * cos(angle), remainder(angle, 2 * pi))


def errors(actual, desired):
    return hypot(actual[0] - desired[0], actual[1] - desired[1]), abs(remainder(actual[2] - desired[2], 2 * pi))


def check_coverage(preflight, case, manifest):
    require(preflight['coverage_ok'] is True and preflight['query_backend'] == 'omni.physx'
            and preflight['physics_scene'] == case['physics_scene_prim'], 'PhysX preflight coverage is missing')
    require(preflight['dependencies_sha256'][case['usd']] == manifest['inputs_sha256']['usd'],
            'preflight was run against another USD')
    rules = case['coverage']
    colliders = preflight['colliders']
    require(set(colliders['floors']) == set(rules['floor_colliders']) and
            set(colliders['obstacles']) == set(rules['obstacle_roots']) and all(colliders['obstacles'].values()),
            'preflight does not cover each configured geometry group')
    targets = {anchor['prim']: anchor['map_xy'] for anchor in case['registration_anchors']}
    observations = {anchor['prim']: anchor['world_xyz'] for anchor in preflight['anchors']}
    require(targets.keys() == observations.keys(), 'registration anchor set differs')
    tx, ty, angle = case['map_from_world']
    for name, (x, y, _) in observations.items():
        map_x, map_y = targets[name]
        distance = hypot(tx + cos(angle) * x - sin(angle) * y - map_x,
                         ty + sin(angle) * x + cos(angle) * y - map_y)
        require(distance <= 0.002, f'raw registration anchor is out of tolerance: {name}')
    results = preflight['probes']
    overlaps = [probe['hits'] for probe in results if probe['probe'] == 'overlap']
    require(len(overlaps) == len(rules['overlap_probes']), 'missing overlap observations')
    for probe, hits in zip(rules['overlap_probes'], overlaps):
        expected = probe['expected_obstacle_root']
        require(any(under(hit, expected) for hit in hits) if expected else not hits, 'overlap probe failed')
    require({hit for group in overlaps for hit in group} == {hit for group in colliders['obstacles'].values() for hit in group},
            'not every reviewed collider was observed by the overlap probes')
    by_kind = {probe['probe']: probe for probe in results}
    for endpoint in ('start', 'goal'):
        require(not by_kind[endpoint]['hits'] and set(by_kind[f'floor_{endpoint}']['hits']) & set(rules['floor_colliders']),
                f'{endpoint} chassis or floor probe failed')
    ray = rules['ray_probe']
    lo, hi = ray['hit_distance_m']
    require(lo <= by_kind['ray']['distance_m'] <= hi and under(by_kind['ray']['hit'], ray['expected_obstacle_root']),
            'calibrated scan ray did not return a covered obstacle')


def check_motion(before, sample, dt, model):
    x, y, z = (a - b for a, b in zip(sample['xyz'], before['xyz']))
    old_yaw, new_yaw = (2 * atan2(*row['xyzw'][2:]) for row in (before, sample))
    angle = remainder(new_yaw - old_yaw, 2 * pi)
    max_speed = max(model.forward, model.reverse, model.lateral)
    require(hypot(x, y, z) <= max_speed * dt + 1e-6 and abs(angle) <= model.yaw_rate * dt + 1e-6,
            'raw GT pose jump exceeds the vehicle motion bounds')
    half = angle / 2
    average_heading = old_yaw + half
    scale = dt * (sin(half) / half if half else 1.)
    c, s = cos(average_heading), sin(average_heading)
    observed = ((c * x + s * y) / scale, (-s * x + c * y) / scale, angle / dt)
    old, target = before['drive_vxyw'], sample['drive_vxyw']
    expected = target if model.steering else [(a + b) / 2 for a, b in zip(old, target)]
    require(max(abs(a - b) for a, b in zip(observed, expected)) <= 1e-6 and
            max(abs(a - b) for a, b in zip(observed, sample['measured_vxyw'])) <= 1e-6,
            'raw GT motion is inconsistent with executed vehicle twist')
    require(hypot(target[0] - old[0], target[1] - old[1]) <= model.linear_accel * dt + 1e-7 and
            abs(target[2] - old[2]) <= model.angular_accel * dt + 1e-7, 'executed acceleration exceeds the vehicle limits')
    for i, wheel in enumerate(model.wheels):
        travel = sample['steer_rad'][i] - before['steer_rad'][i]
        require(abs(travel) <= wheel.steer_rate * dt + 1e-7 and abs(travel / dt - sample['steer_rad_s'][i]) <= 1e-6,
                f'raw steering travel or speed out of bounds for {wheel.name}')
        rate = sample['wheel_rad_s'][i] if model.steering else (before['wheel_rad_s'][i] + sample['wheel_rad_s'][i]) / 2
        require(abs(sample['wheel_position_rad'][i] - before['wheel_position_rad'][i] - rate * dt) <= 1e-6,
                f'raw wheel position inconsistent with executed speed for {wheel.name}')


def check_sequence(samples, trial, isaac, model):
    require(samples and samples[0]['seq'] == 1 and samples[-1]['seq'] == isaac['last_seq'], 'incomplete raw GT file')
    phases = []
    for index, sample in enumerate(samples):
        validate_sample(sample, model)
        require(not sample['current_hits'] and not sample['sweep_hits'], 'reported chassis or sweep contact')
        if index:
            before = samples[index - 1]
            dt = (sample['stamp_ns'] - before['stamp_ns']) / NANO
            require(sample['seq'] == before['seq'] + 1 and 0 < dt <= 0.05,
                    'raw GT samples have a sequence or simulation clock discontinuity')
            if not sample['reset']:
                check_motion(before, sample, dt, model)
        if not phases or sample['phase'] != phases[-1]:
            phases.append(sample['phase'])
    require(phases == ['idle', 'ready', 'nav', 'nav_stop', 'fine', 'settle', 'done'], 'raw control phases incomplete')
    require(any(sample['phase'] == 'nav' and sample['source_ns'] and hypot(*sample['drive_vxyw'][:2]) > 0
                for sample in samples), 'no executed translating Nav2 command in the raw samples')
    expected = [('ros_preflight', 'idle'), ('goals_cleared', 'idle'), ('reset_confirmed', 'ready'),
                ('goal_sent', 'ready'), ('nav', 'nav'), ('nav_stop', 'nav_stop'), ('nav_stopped', 'nav_stop'),
                ('fine', 'fine'), ('settle', 'settle'), ('done', 'done')]
    events = trial['events']
    require([row['kind'] for row in events] == [name for name, _ in expected], 'ROS trial events incomplete')
    last_seq = 0
    for row, (_, phase) in zip(events, expected):
        seq = row['seq']
        require(last_seq <= seq <= len(samples) and seq > 0, 'ROS event sequence is inconsistent')
        sample = samples[seq - 1]
        require(sample['stamp_ns'] == row['stamp_ns'] and sample['phase'] == phase, 'ROS event does not match raw GT')
        last_seq = seq
    reset = [sample for sample in samples if sample['reset']]
    require(len(reset) == 1 and reset[0]['seq'] == trial['reset_seq'] and
            events[1]['seq'] < reset[0]['seq'] <= events[2]['seq'] <= events[3]['seq'], 'reset and goal ordering failed')
    require(reset[0]['phase'] == 'ready' and tuple(reset[0]['drive_vxyw']) == STOP.vector
            and not any(reset[0]['steer_rad']) and not any(reset[0]['wheel_position_rad']),
            'reset did not return body and wheel joints to their stopped initial state')
    return reset[0]


def recompute(run):
    manifest = verify_run(run, verify_assets=False)
    case_hash = manifest['case_sha256']
    isaac = read_json(run / 'isaac_result.json')
    trial = read_json(run / 'ros_trial.json')
    require(isaac['case_sha256'] == trial['case_sha256'] == case_hash, 'evidence snapshots differ')
    if isaac['status'] != 'done' or trial['status'] != 'finished':
        return {'status': 'failed', 'isaac_fault': isaac.get('fault'), 'ros_fault': trial.get('fault'),
                'collision_count': isaac.get('collision_count'), 'case_sha256': case_hash}
    require(isaac['collision_count'] == 0 and trial['nav_status'] == 4 and trial['nav_error_code'] == 0,
            'runtime reported collision or no successful NavigateToPose result')
    require(trial['map_data_sha256'] == manifest['map_data_sha256'], 'live map differs from the prepared map')
    case = read_json(run / CASE_NAME)
    preflight = read_json(run / 'isaac_preflight.json')
    require(preflight['case_sha256'] == case_hash, 'preflight snapshot differs')
    check_coverage(preflight, case, manifest)
    if case['vehicle']['model'] == 'carter':
        from vehicle_core.carter import verify_asset_evidence
        require('carter' in preflight, 'missing official Carter asset preflight evidence')
        verify_asset_evidence(preflight['carter'], case['vehicle']['official_asset'], manifest['inputs_sha256'])
    with (run / 'raw_gt.jsonl').open(encoding='utf-8') as stream:
        samples = [json.loads(line) for line in stream]
    model = load_model(case['vehicle'])
    require(model.snapshot() == case['vehicle_model'], 'evidence vehicle model differs from the frozen snapshot')
    start = check_sequence(samples, trial, isaac, model)
    reset_xy, reset_yaw = errors(center_in_map(start, case), case['start_center_map'])
    require(reset_xy <= 0.001 and reset_yaw <= 0.001, 'independent reset check failed')
    settle_ns, stop_seq = trial['settle_phase_ns'], trial['settled_seq']
    require(trial['events'][-2]['seq'] <= stop_seq < trial['events'][-1]['seq'], 'stopped evidence is outside settle')
    window = [sample for sample in samples[:stop_seq] if sample['phase'] == 'settle' and sample['stamp_ns'] >= settle_ns]
    require(window and window[0]['stamp_ns'] == window[0]['phase_stamp_ns'] == settle_ns and
            window[-1]['stamp_ns'] - settle_ns >= SETTLED_SECONDS * NANO, 'raw stopped window is too short')
    centers = [center_in_map(sample, case) for sample in window]
    final = centers[-1]
    travel = [errors(center, final) for center in centers]
    require(all(tuple(sample['drive_vxyw']) == STOP.vector and not any(sample['steer_rad_s'])
                and not any(sample['wheel_rad_s']) for sample in window) and
            max(xy for xy, _ in travel) <= 1e-6 and max(angle for _, angle in travel) <= 1e-6,
            'raw USD window does not show a stopped vehicle')
    deviations = [errors(center, case['goal_center_map']) for center in centers]
    xy, angle = deviations[-1]
    max_xy, max_angle = max(item[0] for item in deviations), max(item[1] for item in deviations)
    passed = max_xy <= POSITION_LIMIT_M and max_angle <= YAW_LIMIT_RAD
    return {'status': 'passed' if passed else 'failed', 'case_sha256': case_hash, 'vehicle': model.name,
            'reason': None if passed else 'geometric centre or shortest yaw outside acceptance tolerance',
            'raw_sha256': digest(run / 'raw_gt.jsonl'), 'collision_count': isaac['collision_count'],
            'final_center_map': final, 'target_center_map': case['goal_center_map'],
            'position_error_m': xy, 'shortest_yaw_error_deg': degrees(angle),
            'max_position_error_m': max_xy, 'max_shortest_yaw_error_deg': degrees(max_angle),
            'position_limit_m': POSITION_LIMIT_M, 'yaw_limit_deg': degrees(YAW_LIMIT_RAD),
            'settled_samples': len(window), 'first_settled_seq': window[0]['seq'], 'last_settled_seq': stop_seq,
            'settled_seconds': (window[-1]['stamp_ns'] - settle_ns) / NANO}


def evaluate(run):
    try:
        return recompute(run)
    except (OSError, ValueError, ZeroDivisionError, TypeError, KeyError, IndexError) as exc:
        return {'status': 'invalid', 'reason': str(exc)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', required=True, type=Path)
    args = parser.parse_args()
    result = evaluate(args.run)
    if args.run.is_dir():
        write_json(args.run / 'evaluation.json', result)
    print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
    return {'passed': 0, 'failed': 1, 'invalid': 2}[result['status']]


if __name__ == '__main__':
    raise SystemExit(main())
