"""Recompute acceptance from the USD world samples and prepared case, without ROS or Isaac."""
import argparse
import json
from math import atan2, cos, degrees, hypot, pi, remainder, sin
from pathlib import Path

from vehicle_core.course import CASE_NAME, COMMAND_TIMEOUT, SETTLED_SECONDS, digest, read_json, require, under, verify_run, write_json
from vehicle_core.model import STOP, recorded_model, raw_pose
from vehicle_core.clearance import replay
from vehicle_core.traffic import check_sweeps, parking_boxes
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
    if 'floor_clearance_m' in case:
        from vehicle_core.clearance import floor_matches
        require(preflight.get('floor_clearance_m') == case['floor_clearance_m'], 'floor clearance mismatch')
        tops = preflight['colliders']['floor_tops_m']
        require(set(tops) == set(rules['floor_colliders']) and
                all(type(z) in (float, int) and floor_matches(z, case['floor_z_m'], case['floor_clearance_m'])
                    for z in tops.values()), 'floor elevation evidence mismatch')
    colliders = preflight['colliders']
    require(set(colliders['floors']) == set(rules['floor_colliders']) and
            set(colliders['obstacles']) == set(rules['obstacle_roots']) and all(colliders['obstacles'].values()),
            'preflight does not cover each configured geometry group')
    targets = {anchor['prim']: anchor['map_xy'] for anchor in case['registration_anchors']}
    observations = {anchor['prim']: anchor['world_xyz'] for anchor in preflight['anchors']}
    require(targets.keys() == observations.keys() and len(observations) == len(preflight['anchors']),
            'registration anchor set differs')
    for root, paths in colliders['obstacles'].items():
        require(isinstance(paths, list) and len(set(paths)) == len(paths) and all(under(p, root) for p in paths),
                'invalid collider group')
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
    require(len(results) == len(by_kind) + len(overlaps) - 1, 'duplicate preflight probe')
    endpoints = ['start', 'goal']
    if case.get('comparison',{}).get('adaptive_entry'):
        endpoints.extend(['gate','pivot','departure'])
        for i in range(1,len(case['comparison'].get('entry_options',[]))):
            endpoints.extend(label+str(i) for label in ('gate','pivot','departure'))
    if 'shared_start' in case.get('fleet', {}):
        endpoints.append('staging')
    for endpoint in endpoints:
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


def check_sequence(samples, trial, isaac, model, low_rtf=False, interrupted=False, bay=False, turning=False):
    require(samples and samples[0]['seq'] == 1 and samples[-1]['seq'] == isaac['last_seq'], 'incomplete raw GT file')
    phases = []
    for index, sample in enumerate(samples):
        validate_sample(sample, model)
        require(sample['current_hits'] == [] and sample['sweep_hits'] == [], 'missing or nonempty collision check')
        require(type(sample['reset']) is bool, 'invalid reset flag')
        if index:
            before = samples[index - 1]
            dt = (sample['stamp_ns'] - before['stamp_ns']) / NANO
            require(sample['seq'] == before['seq'] + 1 and 0 < dt <= 0.05,
                    'raw GT samples have a sequence or simulation clock discontinuity')
            if not sample['reset']:
                check_motion(before, sample, dt, model)
        if not phases or sample['phase'] != phases[-1]:
            phases.append(sample['phase'])
            phase_start = sample['stamp_ns']
            last_source = None
        if sample['phase'] != 'idle':
            require(sample['phase_stamp_ns'] == phase_start, 'phase timestamp mismatch')
        source = sample['source_ns']
        if sample['phase'] in ('nav','fine','insert','exit','turn','depart') and source is not None:
            require(type(source) is int and (last_source or phase_start) <= source <= sample['stamp_ns']
                    and sample['stamp_ns'] - source <= (.15 if low_rtf else COMMAND_TIMEOUT) * NANO,
                    'invalid or expired command source')
            if source == last_source:
                require(sample['demand_vxyw'] == before['demand_vxyw'] or not any(sample['demand_vxyw']),
                        'conflicting repeated drive command')
            last_source = source
        else:
            if sample['phase'] in ('nav','fine','insert','exit','turn','depart'):
                require(sample['stamp_ns'] - phase_start <= 2*NANO, 'missing initial command')
            require(source is None and last_source is None and not any(sample['demand_vxyw'])
                    and (sample['phase'] == 'nav_stop' or not any(sample['drive_vxyw'])),
                    'motion or command without control ownership')
    order = ['idle', 'ready', 'nav', 'nav_stop', 'fine', 'settle', 'done']
    if bay:
        order = order[:5]+['insert','settle','exit','done']
    if turning:
        order[-1:] = ['turn','depart','done']
    if interrupted:
        require(2 <= len(phases) < len(order) and phases == order[:len(phases)],
                'invalid interrupted control phases')
    else:
        require(phases == order, 'raw control phases incomplete')
        require(any(sample['phase'] == 'nav' and sample['source_ns'] and hypot(*sample['drive_vxyw'][:2]) > 0
                    for sample in samples), 'no executed translating Nav2 command in the raw samples')
    expected = [('ros_preflight', 'idle'), ('goals_cleared', 'idle'), ('reset_confirmed', 'ready'),
                ('goal_sent', 'ready'), ('nav', 'nav'), ('nav_stop', 'nav_stop'), ('nav_stopped', 'nav_stop'),
                ('fine', 'fine'), ('settle', 'settle'), ('done', 'done')]
    if bay:
        expected = expected[:8]+[(p,p) for p in ('insert','settle','exit','done')]
    if turning:
        expected[-1:] = [('turn','turn'),('depart','depart'),('done','done')]
    events = trial['events']
    if interrupted:
        require(4 <= len(events) < len(expected), 'missing goal or unexpected completion')
        expected = expected[:len(events)]
    require([row['kind'] for row in events] == [name for name, _ in expected], 'ROS trial events incomplete')
    last_seq = 0
    for row, (_, phase) in zip(events, expected):
        seq = row['seq']
        require(last_seq <= seq <= len(samples) and seq > 0, 'ROS event sequence is inconsistent')
        sample = samples[seq - 1]
        require(sample['stamp_ns'] == row['stamp_ns'] and sample['phase'] == phase, 'ROS event does not match raw GT')
        last_seq = seq
    if trial.get('series'):
        require(events[2]['stamp_ns'] <= trial['costmaps_cleared_ns'] < trial['post_clear_scan_ns']
                <= events[3]['stamp_ns'], 'no fresh scan between costmap reset and goal')
    reset = [sample for sample in samples if sample['reset']]
    require(len(reset) == 1 and reset[0]['seq'] == trial['reset_seq'] and
            events[1]['seq'] < reset[0]['seq'] <= events[2]['seq'] <= events[3]['seq'], 'reset and goal ordering failed')
    require(reset[0]['phase'] == 'ready' and tuple(reset[0]['drive_vxyw']) == STOP.vector
            and not any(reset[0]['steer_rad']) and not any(reset[0]['wheel_position_rad']),
            'reset did not return body and wheel joints to their stopped initial state')
    return reset[0]


def check_retreats(samples,trial,case):
    routes = {}
    for row in samples:
        req = row.get('retreat')
        if not req:
            continue
        require(row['phase']=='nav' and req['owner']==case['robot']
                and req['bay'] in case['fleet']['pullouts'][case['robot']], 'unapproved retreat')
        sequence = routes.setdefault(req['token'],[])
        if not sequence or sequence[-1]['retreat']['state']!=req['state']:
            sequence.append(row)
    logs = trial.get('retreats',[])
    require(len(logs)==len(routes),'missing retreat log')
    for log,(token,rows) in zip(logs,routes.items()):
        require([r['retreat']['state'] for r in rows]==['retreat','hold','resume']
                and token==log['token']==rows[0]['stamp_ns'] and log['cancelled'] is True
                and len({log['original_uuid'],log['detour_uuid'],log['resume_uuid']})==3
                and log['resume_ns']>=rows[-1]['stamp_ns'],'incomplete retreat handoff')
        hold = rows[1]
        require(all(r['retreat']['bay']==log['bay'] for r in rows)
                and errors(center_in_map(hold,case),log['bay'])[0]<.2
                and tuple(hold['drive_vxyw'])==STOP.vector,'missing measured pullout stop')


def interrupted_result(run, manifest, isaac, trial, result):
    from vehicle_core.protocol import TURN_PHASE, BAY_PHASE, NEXT_PHASE, TARGET_FAILURE_PHASE
    case = read_json(run / CASE_NAME)
    preflight = read_json(run / 'isaac_preflight.json')
    code = isaac['isolated_failure']
    require('comparison' in case and 'fleet' not in case and
            isaac['status'] == trial['status'] == 'failed' and trial.get('cancel_confirmed') is True
            and trial['map_data_sha256'] == manifest['map_data_sha256']
            and preflight['case_sha256'] == manifest['case_sha256'], 'unconfirmed independent trial stop')
    check_coverage(preflight, case, manifest)
    with (run/'raw_gt.jsonl').open(encoding='utf-8') as stream:
        samples = [json.loads(line) for line in stream]
    turning = case.get('comparison',{}).get('adaptive_entry',False)
    bay = bool(case.get('comparison',{}).get('entry_distance_m'))
    start = check_sequence(samples, trial, isaac, recorded_model(case),
                           case.get('low_rtf',False), interrupted=True,bay=bay,turning=turning)
    require(max(errors(center_in_map(start,case),case['start_center_map'])) <= .001,
            'failed trial reset mismatch')
    last = samples[-1]
    block = isaac.get('blocked')
    if code == 'blocked':
        require(isaac['collision_count'] == 1 and block and block['hits']
                and block['kind'] in ('static','fine_braking_static','peer')
                and block['phase'] in ('nav','nav_stop','fine','insert','settle','exit','turn','depart')
                and block['phase'] in (last['phase'], (TURN_PHASE if turning else BAY_PHASE if bay else NEXT_PHASE).get(last['phase']))
                and 0 < block['stamp_ns'] - last['stamp_ns'] <= .05*NANO,
                'missing collision interception evidence')
    else:
        require(code == trial.get('target_failure') and TARGET_FAILURE_PHASE.get(code) == last['phase']
                and not block and isaac['collision_count'] == 0, 'target failure evidence differs')
    if bay:
        result['bay'] = dict(failed_phase=block['phase'] if block else last['phase'])
        if last['phase'] in ('exit','turn','depart'):
            measured = next(s for s in samples if s['phase']=='exit')
            path = run/'arrival.json'
            require(measured['arrival_sha256']==digest(path),'missing pre-exit measurement')
            arrival = replay(case,recorded_model(case),measured,preflight['colliders']['obstacles'],read_json(path))
            result['bay'].update(exit_passed=False,pre_exit_front_mm=arrival['faces']['front']['gap_mm'])
    reason = isaac['fault'] if block else trial['fault']
    return dict(result, isolated_failure=code, reason=f'{code}: {reason}',
                raw_sha256=digest(run/'raw_gt.jsonl'))


def check_bay(samples,case,distance):
    from vehicle_core.model import Pose
    from vehicle_core.slot import entry, departure
    comp = case.get('comparison',{})
    plan = comp.get('entry_plan',{})
    require(bool(plan)==comp.get('adaptive_entry',False),'missing or unexpected entry plan')
    side = plan.get('lateral_m',0.)
    distance = plan.get('back_m',distance)
    turn = plan.get('turn_rad',0.)
    require(not plan or (abs(turn)==pi/2 and .08<=distance<=comp['entry_distance_m']
            and abs(side)<=2*distance and (not side or recorded_model(case).holonomic)), 'invalid entry geometry')
    length = hypot(distance,side)
    goal = Pose(*case['goal_center_map'])
    gate = entry(goal,distance,side)
    reference = (gate.x,gate.y,gate.yaw)
    for phase,sign in (('insert',1),('exit',-1)):
        rows = [s for s in samples if s['phase']==phase]
        require(rows and any(sign*r['drive_vxyw'][0]>0 for r in rows),'missing '+phase+' travel')
        require(not any(rows[0]['drive_vxyw']) and not any(rows[-1]['drive_vxyw']), 'bay transfer in motion')
        if phase=='insert':
            xy,angle = errors(center_in_map(rows[0],case),reference)
            require(xy<=.001 and angle<=.0006,'entrance not aligned')
        for r in rows:
            for vx,vy,w in (r['drive_vxyw'],r['demand_vxyw']):
                require(sign*vx>=-1e-8 and max(abs(vy*distance+vx*side)/length,abs(w))<1e-7,'non-straight bay motion')
            p = gate.inverse().compose(Pose(*center_in_map(r,case)))
            along = (p.x*distance-p.y*side)/length
            cross = (p.y*distance+p.x*side)/length
            require(abs(cross)<=.002 and abs(p.yaw)<=.0006 and -.002<=along<=length+.002,
                    'bay trajectory outside corridor')
    end = center_in_map(rows[-1],case)
    xy,angle = errors(end,reference)
    result = dict(entry_distance_m=distance,entry_lateral_m=side,exit_error_mm=xy*1000,
                  exit_yaw_deg=degrees(angle),exit_passed=xy<=POSITION_LIMIT_M and angle<=YAW_LIMIT_RAD)
    if turn:
        model = recorded_model(case)
        pivot, dest = departure(model,gate,turn)
        base = model.base(gate)
        span = model.envelope[2]-model.envelope[0]
        for phase in ('turn','depart'):
            rows = [r for r in samples if r['phase']==phase]
            require(rows and not any(rows[0]['drive_vxyw']) and not any(rows[-1]['drive_vxyw']),
                    'missing stopped '+phase+' transfer')
            for row in rows:
                center = Pose(*center_in_map(row,case))
                if phase=='turn':
                    p = base.inverse().compose(model.base(center))
                    require(hypot(p.x,p.y)<=.002 and -.0006<=p.yaw*(1 if turn>0 else -1)<=abs(turn)+.0006,
                            'rotation outside cleared arc')
                else:
                    p = pivot.inverse().compose(center)
                    require(-span-.002<=p.x<=.002 and abs(p.y)<=.002 and abs(p.yaw)<=.0006,
                            'departure outside cleared corridor')
                for vx,vy,w in (row['drive_vxyw'],row['demand_vxyw']):
                    require((hypot(vx,vy)<1e-7 and w*turn>=-1e-8 and abs(w)<=.300001)
                            if phase=='turn' else (vx<=1e-8 and max(abs(vy),abs(w))<1e-7),
                            'unauthorized '+phase+' motion')
            end = center_in_map(rows[-1],case)
            target = pivot if phase=='turn' else dest
            xy,angle = errors(end,(target.x,target.y,target.yaw))
            require(xy<=POSITION_LIMIT_M and angle<=.0006,phase+' incomplete')
            result[phase+'_error_mm'] = xy*1000
            result[phase+'_yaw_deg'] = degrees(angle)
        result.update(turn_passed=True,depart_passed=True)
    require(all(max(errors(center_in_map(r,case),end))<=1e-6 for r in samples if r['phase']=='done'),
            'motion after exit')
    return result


def recompute(run):
    manifest = verify_run(run, verify_assets=False)
    case_hash = manifest['case_sha256']
    isaac = read_json(run / 'isaac_result.json')
    trial = read_json(run / 'ros_trial.json')
    require(isaac['case_sha256'] == trial['case_sha256'] == case_hash, 'evidence snapshots differ')
    if isaac['status'] != 'done' or trial['status'] != 'finished':
        result = {'status': 'failed', 'isaac_fault': isaac.get('fault'), 'ros_fault': trial.get('fault'),
                'collision_count': isaac.get('collision_count'), 'case_sha256': case_hash,
                'blocked': isaac.get('blocked')}
        if isaac.get('isolated_failure'):
            return interrupted_result(run, manifest, isaac, trial, result)
        return result
    require(isaac['collision_count'] == 0 and trial['nav_status'] == 4 and trial['nav_error_code'] == 0,
            'runtime reported collision or no successful NavigateToPose result')
    require(trial['map_data_sha256'] == manifest['map_data_sha256'], 'live map differs from the prepared map')
    case = read_json(run / CASE_NAME)
    preflight = read_json(run / 'isaac_preflight.json')
    require(preflight['case_sha256'] == case_hash, 'preflight snapshot differs')
    check_coverage(preflight, case, manifest)
    if 'vehicle_prim' in preflight or preflight.get('runtime') == 'full_kit_extension':
        require(preflight['vehicle_prim'] == '/MRP_' + case['robot'] and preflight.get('sweep_telemetry') is True,
                'wrong USD vehicle or missing sweep coverage')
    if 'native_sensors' in case:
        native = run/'native'
        frames = read_json(native/'frames.json')
        spec = case['native_sensors']
        expected = {k for k in ('rgb','lidar') if spec.get(k)}
        require(read_json(native/'spec.json')==spec and len(frames)>=2,'native sensor configuration or frames missing')
        for index,frame in enumerate(frames):
            path = native/f'{index:06d}.npz'
            require(frame['file']==path.name and digest(path)==frame['sha256'] and set(frame['shapes'])==expected
                    and (not index or frame['read_sim_s']>frames[index-1]['read_sim_s']),
                    'native artifact changed or out of order')
    if case['vehicle']['model'] == 'carter':
        from vehicle_core.carter import verify_asset_evidence
        require('carter' in preflight, 'missing official Carter asset preflight evidence')
        verify_asset_evidence(preflight['carter'], case['vehicle']['official_asset'], manifest['inputs_sha256'])
    with (run / 'raw_gt.jsonl').open(encoding='utf-8') as stream:
        samples = [json.loads(line) for line in stream]
    model = recorded_model(case)
    distance = case.get('comparison',{}).get('entry_distance_m',0.)
    turning = case.get('comparison',{}).get('adaptive_entry',False)
    from vehicle_core.live_bay import replay as replay_gates
    gate_index = replay_gates(samples,case,trial)
    start = check_sequence(samples, trial, isaac, model, case.get('low_rtf', False),bay=bool(distance),turning=turning)
    for sample in samples:
        center_in_map(sample, case)
    check_retreats(samples,trial,case)
    if case.get('parked'):
        parked = parking_boxes(case)
        radius = max(hypot(*corner) for corner in model.footprint)
        before = samples[0]
        for sample in samples:
            delta = (sample['stamp_ns'] - before['stamp_ns']) / NANO
            speeds = [before['drive_vxyw'], sample['drive_vxyw']]
            reach = delta * (max(hypot(*speed[:2]) for speed in speeds)
                             + radius * max(abs(speed[2]) for speed in speeds))
            check_sweeps({**parked, case['robot']: (model.envelope_pose(raw_pose(before)), reach)},
                         case.get('clearance_m', {}).get('vehicle', .01))
            before = sample
    reset_xy, reset_yaw = errors(center_in_map(start, case), case['start_center_map'])
    require(reset_xy <= 0.001 and reset_yaw <= 0.001, 'independent reset check failed')
    settle_ns, stop_seq = trial['settle_phase_ns'], trial['settled_seq']
    last_event = -4 if turning else -2 if distance else -1
    require(trial['events'][last_event-1]['seq'] <= stop_seq < trial['events'][last_event]['seq'] and
            samples[stop_seq-1]['phase']=='settle', 'stopped evidence is outside settle')
    window = [sample for sample in samples[:stop_seq] if sample['phase'] == 'settle' and sample['stamp_ns'] >= settle_ns]
    require(window and window[0]['stamp_ns'] == window[0]['phase_stamp_ns'] == settle_ns and
            window[-1]['stamp_ns'] - settle_ns >= SETTLED_SECONDS * NANO, 'raw stopped window is too short')
    centers = [center_in_map(sample, case) for sample in window]
    final = centers[-1]
    stopped = next(row for row in samples if row['phase'] == ('exit' if distance else 'done'))
    after_stop = samples[stop_seq:stopped['seq']] if distance else samples[stop_seq:]
    require(all(max(errors(center_in_map(row, case), final)) <= 1e-6 and not any(row['steer_rad_s'])
                and not any(row['wheel_rad_s']) for row in after_stop),
            'vehicle moved after confirmed standstill')
    travel = [errors(center, final) for center in centers]
    require(all(tuple(sample['drive_vxyw']) == STOP.vector and not any(sample['steer_rad_s'])
                and not any(sample['wheel_rad_s']) for sample in window) and
            max(xy for xy, _ in travel) <= 1e-6 and max(angle for _, angle in travel) <= 1e-6,
            'raw USD window does not show a stopped vehicle')
    deviations = [errors(center, case['goal_center_map']) for center in centers]
    xy, angle = deviations[-1]
    max_xy, max_angle = max(item[0] for item in deviations), max(item[1] for item in deviations)
    passed = max_xy <= POSITION_LIMIT_M and max_angle <= YAW_LIMIT_RAD
    arrival = None
    if 'measurement_range_m' in case:
        path = run / 'arrival.json'
        require(stopped.get('arrival_sha256') == digest(path), 'arrival evidence missing or changed')
        require(tuple(stopped['drive_vxyw']) == STOP.vector and not any(stopped['wheel_rad_s'])
                and max(errors(center_in_map(stopped, case), final)) <= 1e-6, 'arrival measurement pose changed')
        arrival = replay(case, model, stopped, preflight['colliders']['obstacles'], read_json(path))
    reason = None if passed else 'geometric centre or shortest yaw outside acceptance tolerance'
    docking = None
    target = case.get('comparison', {}).get('target', {})
    if 'station_map' in target:
        from vehicle_core.workbench import docking_check
        require(arrival is not None, 'missing docking clearance')
        docking = docking_check(target, arrival)
        if not docking['within_tolerance']:
            passed = False
            reason = 'docking gap outside 3 mm' if docking['matched'] else 'requested machine not confirmed'
    bay_result = None
    if distance:
        bay_result = check_bay(samples,case,distance)
        if gate_index is not None:
            bay_result.update(gate_index=gate_index,gate_changes=len(trial.get('gate_changes',[])),
                              exit_changed=bool(trial.get('exit_change')),
                              executed_turn_rad=case['comparison']['entry_plan']['turn_rad'])
        bay_result['dock_passed'] = passed
        if not bay_result['exit_passed']:
            passed = False
            reason = 'exit failed to return to entry pose'
    from vehicle_core.telemetry import diagnostics
    analysis = diagnostics(samples, case, center_in_map, preflight['colliders'])
    require(analysis or not preflight.get('sweep_telemetry'), 'missing sweep measurements')
    return {'status': 'passed' if passed else 'failed', 'case_sha256': case_hash, 'vehicle': model.name,
            'diagnostics': analysis, 'bay':bay_result,
            'arrival': arrival,
            'reason': reason, 'docking': docking,
            'raw_sha256': digest(run / 'raw_gt.jsonl'), 'collision_count': isaac['collision_count'],
            'final_center_map': final, 'target_center_map': case['goal_center_map'],
            'position_error_m': xy, 'position_error_mm': xy * 1000, 'shortest_yaw_error_deg': degrees(angle),
            'max_position_error_m': max_xy, 'max_shortest_yaw_error_deg': degrees(max_angle),
            'position_limit_m': POSITION_LIMIT_M, 'yaw_limit_deg': degrees(YAW_LIMIT_RAD),
            'settled_samples': len(window), 'first_settled_seq': window[0]['seq'], 'last_settled_seq': stop_seq,
            'settled_seconds': (window[-1]['stamp_ns'] - settle_ns) / NANO}


def evaluate(run):
    try:
        if (run / 'fleet.json').is_file():
            from evaluation.fleet import recompute_fleet
            return recompute_fleet(run)
        return recompute(run)
    except (OSError, ValueError, ArithmeticError, TypeError, KeyError, IndexError, AttributeError, StopIteration) as exc:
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
