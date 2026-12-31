"""Recompute acceptance from the USD world samples and prepared case, without ROS or Isaac."""
import argparse
import json
from math import atan2, cos, degrees, hypot, isfinite, pi, remainder, sin
from pathlib import Path

from vehicle_core.course import ARRIVAL_CRITERION, direct_arrival, CASE_NAME, COMMAND_TIMEOUT, SETTLED_SECONDS, digest, read_json, require, under, verify_run, write_json
from vehicle_core.joint_drive import project, stationary
from vehicle_core.model import Pose, STOP, recorded_model, raw_pose
from vehicle_core.clearance import replay
from vehicle_core.traffic import check_sweeps, parking_boxes
from vehicle_core.protocol import NANO, validate_sample


from vehicle_core.nav_config import NATIVE_TARGET

POSITION_LIMIT_M = NATIVE_TARGET['goal_xy_m']
YAW_LIMIT_RAD = NATIVE_TARGET['goal_yaw_rad']
# Historic evidence and the separate departure manoeuvre keep their original limits.
LEGACY_XY_M, LEGACY_YAW_RAD = .003, pi / 60


def arrival_limits(case):
    if 'arrival_criterion' not in case:
        return LEGACY_XY_M, LEGACY_YAW_RAD
    require(case['arrival_criterion'] == ARRIVAL_CRITERION, 'unknown arrival criterion')
    from vehicle_core.nav_config import arrival_limits as limits, POINT_ARRIVAL
    profile = case.get('arrival_profile')
    require(profile is None or (profile == POINT_ARRIVAL and not case.get('precision_stop')),
            'invalid frozen arrival profile')
    return limits(profile)


def verify_supplier_visual(spec, evidence):
    if 'joints' in spec:
        require(isinstance(evidence,dict) and evidence.get('mode')=='physical'
                and evidence.get('joints')==spec['joints'] and evidence.get('sha256')==spec['sha256']
                and evidence.get('rotation')==spec['rotation'] and Path(evidence.get('body','')).name==spec['body']
                and isinstance(evidence.get('reference'),dict),'原车关节挂载证据缺失或不匹配')
        return
    require(isinstance(evidence, dict) and evidence.get('mode') == 'kinematic'
            and evidence.get('name') == Path(spec['path']).name
            and evidence.get('sha256') == spec['sha256']
            and evidence.get('rotation') == spec['rotation']
            and isinstance(evidence.get('parts'), int) and evidence['parts'] > 0,
            'missing or mismatched supplier vehicle visual evidence')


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
    for probe, hits in zip(rules['overlap_probes'], overlaps, strict=True):
        expected = probe['expected_obstacle_root']
        require(any(under(hit, expected) for hit in hits) if expected else not hits, 'overlap probe failed')
    require({hit for group in overlaps for hit in group} == {hit for group in colliders['obstacles'].values() for hit in group},
            'not every reviewed collider was observed by the overlap probes')
    by_kind = {probe['probe']: probe for probe in results}
    require(len(results) == len(by_kind) + len(overlaps) - 1, 'duplicate preflight probe')
    endpoints = ['start', 'goal']
    seen = {tuple(case.get('goal_center_map', []))}
    for index, visit in enumerate(case.get('fleet', {}).get('patrol', [])):
        key = tuple(visit['goal_center_map'])
        if key not in seen:
            endpoints.append(f'visit{index}')
            seen.add(key)
    if case.get("fleet",{}).get("standby"):
        endpoints.append("standby")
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
    x, y, z = (a - b for a, b in zip(sample['xyz'], before['xyz'], strict=True))
    old_yaw, new_yaw = (2 * atan2(*row['xyzw'][2:]) for row in (before, sample))
    angle = remainder(new_yaw - old_yaw, 2 * pi)
    max_speed = max(model.forward, model.reverse, model.lateral)
    physical = 'physical' in sample
    eps = .001*dt if physical else 1e-6
    require(hypot(x, y, z) <= max_speed * dt + eps and abs(angle) <= model.yaw_rate * dt + eps,
            'raw GT pose jump exceeds the vehicle motion bounds')
    half = angle / 2
    average_heading = old_yaw + half
    scale = dt * (sin(half) / half if half else 1.)
    c, s = cos(average_heading), sin(average_heading)
    observed = ((c * x + s * y) / scale, (-s * x + c * y) / scale, angle / dt)
    old, target = before['drive_vxyw'], sample['drive_vxyw']
    expected = target if model.steering else [(a + b) / 2 for a, b in zip(old, target, strict=True)]
    require((physical or max(abs(a - b) for a, b in zip(observed, expected, strict=True)) <= 1e-6) and
            max(abs(a - b) for a, b in zip(observed, sample['measured_vxyw'], strict=True)) <= 1e-6,
            'raw GT motion is inconsistent with executed vehicle twist')
    require(hypot(target[0] - old[0], target[1] - old[1]) <= model.linear_accel * dt + 1e-7 and
            abs(target[2] - old[2]) <= model.angular_accel * dt + 1e-7, 'executed acceleration exceeds the vehicle limits')
    for i, wheel in enumerate(model.wheels):
        travel = sample['steer_rad'][i] - before['steer_rad'][i]
        require(abs(travel) <= (wheel.steer_rate+(.005 if physical else 0)) * dt + 1e-7 and abs(travel / dt - sample['steer_rad_s'][i]) <= 1e-6,
                f'raw steering travel or speed out of bounds for {wheel.name}')
        rate = sample['wheel_rad_s'][i] if physical or model.steering else (before['wheel_rad_s'][i] + sample['wheel_rad_s'][i]) / 2
        require(abs(sample['wheel_position_rad'][i] - before['wheel_position_rad'][i] - rate * dt) <= 1e-6,
                f'raw wheel position inconsistent with executed speed for {wheel.name}')


def check_sequence(samples, trial, isaac, model, low_rtf=False, interrupted=False, bay=False, turning=False, visits=1, travel_policy=None):
    require(samples and samples[0]['seq'] == 1 and samples[-1]['seq'] == isaac['last_seq'], 'incomplete raw GT file')
    phases = []
    for index, sample in enumerate(samples):
        validate_sample(sample, model, travel_policy)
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
    if visits > 1:
        order += order[1:] * (visits-1)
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
    expected += ([('ready','ready')] + expected[3:]) * (visits-1)
    events = trial['events']
    if interrupted:
        require(4 <= len(events) < len(expected), 'missing goal or unexpected completion')
        expected = expected[:len(events)]
    require([row['kind'] for row in events] == [name for name, _ in expected], 'ROS trial events incomplete')
    last_seq = 0
    for row, (_, phase) in zip(events, expected, strict=True):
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
            and max(map(abs,reset[0]['steer_rad'])) <= (.005 if 'physical' in reset[0] else 0) and not any(reset[0]['wheel_position_rad']),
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
        if req['state']=='hold':
            require(errors(center_in_map(row,case),req['bay'])[0]<.2 and tuple(row['drive_vxyw'])==STOP.vector,
                    'vehicle left refuge before release')
        sequence = routes.setdefault(req['token'],[])
        if not sequence or sequence[-1]['retreat']['state']!=req['state']:
            sequence.append(row)
    logs = trial.get('retreats',[])
    require(len(logs)==len(routes),'missing retreat log')
    for log,(token,rows) in zip(logs,routes.items(), strict=True):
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
                           case.get('low_rtf',False), interrupted=True,bay=bay,turning=turning,
                           travel_policy=case.get('travel_policy'))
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
                  exit_yaw_deg=degrees(angle),exit_passed=xy<=LEGACY_XY_M and angle<=LEGACY_YAW_RAD)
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
            require(xy<=LEGACY_XY_M and angle<=.0006,phase+' incomplete')
            result[phase+'_error_mm'] = xy*1000
            result[phase+'_yaw_deg'] = degrees(angle)
        result.update(turn_passed=True,depart_passed=True)
    require(all(max(errors(center_in_map(r,case),end))<=1e-6 for r in samples if r['phase']=='done'),
            'motion after exit')
    return result


def verify_stop(run, samples, case, trial, model, preflight, distance, turning, filename):
    offset = samples[0]['seq']-1
    settle_ns, stop_seq = trial['settle_phase_ns'], trial['settled_seq']
    last_event = -4 if turning else -2 if distance else -1
    require(trial['events'][last_event-1]['seq'] <= stop_seq < trial['events'][last_event]['seq'] and
            samples[stop_seq-1-offset]['phase']=='settle', 'stopped evidence is outside settle')
    window = [sample for sample in samples[:stop_seq-offset] if sample['phase'] == 'settle' and sample['stamp_ns'] >= settle_ns]
    require(window and window[0]['stamp_ns'] == window[0]['phase_stamp_ns'] == settle_ns and
            window[-1]['stamp_ns'] - settle_ns >= SETTLED_SECONDS * NANO, 'raw stopped window is too short')
    centers = [center_in_map(sample, case) for sample in window]
    final = centers[-1]
    stopped = next(row for row in samples if row['phase'] == ('exit' if distance else 'done'))
    after_stop = samples[stop_seq:stopped['seq']] if distance else samples[stop_seq-offset:]
    noise = .0002 if 'physical' in stopped else 1e-6
    def still(row):
        return stationary(row) if 'physical' in row else not any(row['steer_rad_s']) and not any(row['wheel_rad_s'])
    require(all(max(errors(center_in_map(row, case), final)) <= noise and still(row) for row in after_stop),
            'vehicle moved after confirmed standstill')
    travel = [errors(center, final) for center in centers]
    require(all(tuple(sample['drive_vxyw']) == STOP.vector and still(sample) for sample in window) and
            max(xy for xy, _ in travel) <= noise and max(angle for _, angle in travel) <= noise,
            'raw USD window does not show a stopped vehicle')
    deviations = [errors(center, case['goal_center_map']) for center in centers]
    xy, angle = deviations[-1]
    max_xy, max_angle = max(item[0] for item in deviations), max(item[1] for item in deviations)
    xy_limit, yaw_limit = arrival_limits(case)
    passed = max_xy <= xy_limit and max_angle <= yaw_limit
    if case.get('precision_stop'):
        from vehicle_core.course import check_capture
        from vehicle_core.model import Pose
        from vehicle_core.slot import entry
        plan = case.get('comparison', {}).get('entry_plan', {})
        gate = entry(Pose(*case['goal_center_map']), plan.get('back_m', distance), plan.get('lateral_m', 0.))
        nav_stop = next(row for row in reversed(samples) if row['phase'] == 'nav_stop')
        check_capture(case, distance, *errors(center_in_map(nav_stop, case), (gate.x, gate.y, gate.yaw)))
    if direct_arrival(case, distance):
        # Check independent GT, not the trial process's reported verdict.
        nav_stop = next(row for row in reversed(samples) if row['phase'] == 'nav_stop')
        nav_xy, nav_yaw = errors(center_in_map(nav_stop, case), case['goal_center_map'])
        require(all(not any(row['drive_vxyw']) and not any(row['demand_vxyw'])
                    for row in samples if row['phase'] == 'fine'), 'unexpected correction after direct navigation')
        passed = passed and nav_xy <= xy_limit and nav_yaw <= yaw_limit
    arrival = None
    if 'measurement_range_m' in case:
        path = run / filename
        require(stopped.get('arrival_sha256') == digest(path), 'arrival evidence missing or changed')
        require(tuple(stopped['drive_vxyw']) == STOP.vector and still(stopped)
                and max(errors(center_in_map(stopped, case), final)) <= noise, 'arrival measurement pose changed')
        arrival = replay(case, model, stopped, preflight['colliders']['obstacles'], read_json(path))
    reason = None if passed else 'geometric centre or shortest yaw outside acceptance tolerance'
    docking = None
    target = case.get('comparison', {}).get('target', {})
    if 'station_map' in target:
        from vehicle_core.workbench import docking_check, interface_check
        require(arrival is not None, 'missing docking clearance')
        docking = docking_check(target, arrival)
        audit = interface_check(target, case['goal_center_map'], centers)
        docking['interface'] = audit
        if audit['status'] == 'failed':
            passed = False
            reason = 'station interface outside tolerance: ' + ', '.join(audit['exceeded'])
        if not docking['within_tolerance']:
            passed = False
            reason = f"docking gap outside {docking['gap_limit_mm']:g} mm" if docking['matched'] else 'requested machine not confirmed'
    return passed, reason, final, xy, angle, max_xy, max_angle, arrival, docking, window, settle_ns, stop_seq


def verify_patrol(run, samples, case, trial, model, preflight, case_hash, patrol):
    from vehicle_core.telemetry import diagnostics
    rows = trial['visits']
    require(len(rows) == len(patrol) and len({r['goal_uuid'] for r in rows}) == len(rows),
            'missing or repeated navigation result')
    segments = [[] for _ in patrol]
    index = 0
    for sample in samples:
        if sample['visit'] != index:
            require(sample['visit'] == index+1 and index+1 < len(patrol) and
                    segments[index] and segments[index][-1]['phase']=='done' and sample['phase']=='ready',
                    'out-of-order visit or unverified handoff')
            index += 1
        require(sample['visit_count']==len(patrol), 'changed route length')
        if sample['phase'] not in ('idle', 'ready'):
            require(sample['dispatched'] is True, 'patrol moved before destination release')
        segments[index].append(sample)
    results = []
    for i, (visit, segment, proof) in enumerate(zip(patrol,segments,rows, strict=True)):
        if any(s.get("alternate") for s in segment):
            require(i==3 and case["fleet"].get("standby") and
                    all(s.get("alternate") for s in segment if s["dispatched"]), "invalid standby dispatch")
            visit = case["fleet"]["standby"]
        comp = visit['comparison']
        require(segment and proof['index']==i and proof['target']==comp['target']['id'] and
                proof['nav_status']==4 and proof['nav_error_code']==0, 'missing successful navigation per visit')
        require(any(r['phase']=='nav' and r['source_ns'] and hypot(*r['drive_vxyw'][:2])>0 for r in segment),
                'patrol visit has no executed navigation')
        events = trial['events'][2+8*i:10+8*i]
        require(segment[0]['seq'] <= events[0]['seq'] <= events[-1]['seq'] <= segment[-1]['seq']
                and segment[0]['seq'] <= proof['settled_seq'] <= segment[-1]['seq'],
                'visit evidence outside its segment')
        if i:
            require(events[0]['stamp_ns'] <= proof['costmaps_cleared_ns'] < proof['post_clear_scan_ns']
                    <= events[1]['stamp_ns'], 'missing fresh costmap scan before patrol goal')
        require(samples[events[1]['seq']-1]['dispatched'] is True, 'goal sent before release')
        result = verify_stop(run, segment, dict(case, **visit), dict(proof, events=events),
                             model, preflight, 0, False, f'arrival-{i:03}.json')
        passed, reason, final, xy, angle, max_xy, max_angle, _, docking, stop_window = result[:10]
        results.append(dict(status='passed' if passed else 'failed', reason=reason, target=proof['target'],
                            cycle=comp['repeat'], stop_ns=stop_window[-1]['stamp_ns'], final_center_map=final, position_error_mm=xy*1000,
                            shortest_yaw_error_deg=degrees(angle), max_position_error_mm=max_xy*1000,
                            max_shortest_yaw_error_deg=degrees(max_angle), docking=docking,
                            sim_s=(events[-1]['stamp_ns']-segment[0]['stamp_ns'])/NANO))
    analysis = diagnostics(samples,case,center_in_map,preflight['colliders'])
    require(analysis or not preflight.get('sweep_telemetry'), 'missing patrol sweep evidence')
    if 'physical' in samples[0]:
        from evaluation.motion import diagnostics as motion_diagnostics
        analysis['motion'] = motion_diagnostics(samples,model)
    return dict(status='passed' if all(r['status']=='passed' for r in results) else 'failed',
                case_sha256=case_hash, raw_sha256=digest(run/'raw_gt.jsonl'), vehicle=model.name,
                visits=results, final_center_map=results[-1]['final_center_map'], diagnostics=analysis,
                collision_count=0)


def check_native_sensors(run, case, model):
    from isaac_runtime.sensors import DEPTH_ANNOTATOR, validate, validate_image
    from vehicle_core.sensor_mount import layout
    if 'native_sensors' not in case:
        require(not (model.design.record_depth or model.design.record_rgb),
                'missing native recording for frozen vehicle')
        return
    spec = case['native_sensors']
    validate(spec)
    require((not model.design.record_rgb or spec.get('rgb'))
            and (not model.design.record_depth or spec.get('depth')),
            'native recording differs from frozen vehicle')
    native = run/'native'
    frames = read_json(native/'frames.json')
    mount = layout(model)
    if mount:
        recorded = read_json(native/'mount.json')
        # Older roof-only captures predate the optional side cameras and corner scanners.
        if isinstance(recorded,dict) and not mount['scanners'] and not mount['cameras']:
            recorded = dict({'scanners': [], 'cameras': []}, **recorded)
        require(recorded == mount, 'native sensor extrinsics differ from frozen vehicle')
    expected = {k for k in ('rgb','depth','lidar') if spec.get(k)}
    require(read_json(native/'spec.json')==spec and len(frames)>=2,'native sensor configuration or frames missing')
    for index,frame in enumerate(frames):
        path = native/f'{index:06d}.npz'
        stamp = frame['read_sim_s']
        require(frame['file']==path.name and digest(path)==frame['sha256'] and set(frame['shapes'])==expected
                and type(stamp) in (int,float) and isfinite(stamp) and stamp >= 0
                and (not index or stamp>frames[index-1]['read_sim_s']),
                'native artifact changed or out of order')
        if 'depth' in expected:
            import numpy as np
            require(frame.get('depth_source') == DEPTH_ANNOTATOR and frame.get('depth_unit') == 'm',
                    'invalid native depth source or unit')
            with np.load(path, allow_pickle=False) as data:
                require(set(data.files) == expected, 'native channels differ from configuration')
                for name in ('rgb','depth'):
                    image = data[name]
                    validate_image(name, image, spec.get('resolution',[640,360]))
                    require(list(image.shape) == frame['shapes'][name], 'native image shape differs from manifest')


def check_mounted_navigation(case, trial, samples):
    from vehicle_core.mounted_navigation import TOPICS
    from vehicle_core.perception import SCAN_PERIOD_STEPS
    active = case['vehicle'].get('design', {}).get('mounted_navigation', False)
    record = trial.get('mounted_navigation')
    if not active:
        require(record is None, 'unexpected installed scanner evidence')
        return None
    require(isinstance(record, dict) and record.get('names') == list(TOPICS)
            and record.get('topics') == list(TOPICS.values()) and record.get('subscribers_matched') is True,
            'missing installed scanner subscribers or topics')
    first, last, count = (record.get(k) for k in ('first_stamp_ns','last_stamp_ns','frames'))
    require(all(type(v) is int for v in (first,last,count)) and 0 < first < last and count >= 2,
            'missing installed scan pairs')
    # Kit can log idle ticks before the ROS socket connects. The first transmitted
    # sample always has a scan, even if it is off the periodic schedule.
    require(any(r['stamp_ns']==first for r in samples) and
            all(r['phase']=='idle' and not r.get('reset') for r in samples if 0<r['stamp_ns']<first),
            'installed scan stream started after release')
    scheduled = [row['stamp_ns'] for row in samples if row['stamp_ns']>=first and
                 (row['stamp_ns']==first or row['seq']%SCAN_PERIOD_STEPS==0 or row.get('reset'))]
    require(scheduled and first==scheduled[0] and count<=len(scheduled) and scheduled[count-1]==last
            and (count==len(scheduled) or all(r['phase']=='done' for r in samples if r['stamp_ns']>last)),
            'installed scan timing differs from vehicle trace')
    return record


def recompute(run):
    manifest = verify_run(run, verify_assets=False)
    case_hash = manifest['case_sha256']
    isaac = read_json(run / 'isaac_result.json')
    trial = read_json(run / 'ros_trial.json')
    require(isaac['case_sha256'] == trial['case_sha256'] == case_hash, 'evidence snapshots differ')
    if isaac['status'] != 'done' or trial['status'] != 'finished':
        result = {'status': 'failed', 'isaac_fault': isaac.get('fault'), 'ros_fault': trial.get('fault'),
                'collision_count': isaac.get('collision_count'), 'case_sha256': case_hash,
                'blocked': isaac.get('blocked'), 'last_sample': isaac.get('last_sample'), 'last_drive': isaac.get('last_drive')}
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
    if 'supplier_asset' in case['vehicle']:
        verify_supplier_visual(case['vehicle']['supplier_asset'], preflight.get('supplier_visual'))
    check_native_sensors(run, case, recorded_model(case))
    if case['vehicle']['model'] == 'carter':
        from vehicle_core.carter import verify_asset_evidence
        require('carter' in preflight, 'missing official Carter asset preflight evidence')
        verify_asset_evidence(preflight['carter'], case['vehicle']['official_asset'], manifest['inputs_sha256'])
    with (run / 'raw_gt.jsonl').open(encoding='utf-8') as stream:
        samples = [json.loads(line) for line in stream]
    mounted_record = check_mounted_navigation(case,trial,samples)
    from vehicle_core.physics import physical as uses_physics, bindings
    physical = uses_physics(case['vehicle'])
    require(all(('physical' in row)==physical for row in samples),'物理反馈模式与试验配置不符')
    if physical:
        root = '/MRP_'+case['robot']
        if 'physics' in case['vehicle']:
            evidence = preflight.get('design_physics',{})
            require(evidence.get('mode')=='physical' and evidence.get('source')=='design'
                    and evidence.get('physics')==case['vehicle']['physics']
                    and evidence.get('body')==root+'/Base'
                    and evidence.get('joints')==bindings(recorded_model(case)), '自建物理机构与冻结配置不符')
        else:
            evidence = preflight['supplier_visual']
            require(under(evidence['body'],root+'/Vehicle'),'底盘刚体不属于该车')
        reference = evidence['reference']
        expected = Pose(*case['map_from_world']).inverse().compose(recorded_model(case).base(Pose(*case['start_center_map'])))
        require(max(errors(reference['base'],(expected.x,expected.y,expected.yaw)))<=1e-6
                and abs(reference['floor']-case['floor_z_m'])<=1e-6
                and abs(sum(x*x for x in reference['body_xyzw'])-1)<=1e-5,'物理反馈标定与起点不符')
        for row in samples:
            projected = project(row['physical'],evidence['reference'])
            require(all(max(abs(a-b) for a,b in zip(row[k],projected[k], strict=True))<1e-7 for k in ('xyz','xyzw')),
                    '导航位姿与原车刚体实测不符')
        require(any(max(map(abs,row['wheel_rad_s']))>.02 for row in samples if row['phase']=='nav'),
                '导航阶段无实测轮速反馈')
    model = recorded_model(case)
    distance = case.get('comparison',{}).get('entry_distance_m',0.)
    turning = case.get('comparison',{}).get('adaptive_entry',False)
    from vehicle_core.live_bay import replay as replay_gates
    gate_index = replay_gates(samples,case,trial)
    patrol = case.get('fleet',{}).get('patrol',[])
    start = check_sequence(samples, trial, isaac, model, case.get('low_rtf', False),
                           bay=bool(distance),turning=turning,visits=len(patrol) or 1,
                           travel_policy=case.get('travel_policy'))
    for sample in samples:
        center_in_map(sample, case)
    if case.get('keepouts'):
        from vehicle_core.workspace_plan import keepout_hit
        frame = Pose(*case['map_from_world'])
        for row in samples:
            hit = keepout_hit(model,frame.compose(raw_pose(row)),case['keepouts'])
            require(not hit,f"第 {row['seq']} 帧车辆包络进入禁行区 {hit}")
    check_retreats(samples,trial,case)
    if case.get('parked'):
        parked = parking_boxes(case)
        radius = max(hypot(*corner) for corner in model.footprint)
        before = samples[0]
        for sample in samples:
            delta = (sample['stamp_ns'] - before['stamp_ns']) / NANO
            speeds = [before['drive_vxyw'], sample['drive_vxyw']]
            if physical:
                speeds.append(sample['measured_vxyw'])
            reach = delta * (max(hypot(*speed[:2]) for speed in speeds)
                             + radius * max(abs(speed[2]) for speed in speeds))
            check_sweeps({**parked, case['robot']: (model.envelope_pose(raw_pose(before)), reach)},
                         case.get('clearance_m', {}).get('vehicle', .01))
            before = sample
    reset_xy, reset_yaw = errors(center_in_map(start, case), case['start_center_map'])
    require(reset_xy <= 0.001 and reset_yaw <= 0.001, 'independent reset check failed')
    if patrol:
        return verify_patrol(run, samples, case, trial, model, preflight, case_hash, patrol)
    (passed, reason, final, xy, angle, max_xy, max_angle, arrival, docking, window, settle_ns, stop_seq) = verify_stop(
        run, samples, case, trial, model, preflight, distance, turning, 'arrival.json')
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
    from evaluation.reference_path import measure
    reference = measure(samples, case, trial)
    if reference is not None:
        analysis['reference_path'] = reference
    if physical:
        from evaluation.motion import diagnostics as motion_diagnostics
        analysis['motion'] = motion_diagnostics(samples,model)
    return {'status': 'passed' if passed else 'failed', 'case_sha256': case_hash, 'vehicle': model.name,
            'diagnostics': analysis, 'bay':bay_result,
            **({'mounted_navigation':mounted_record} if mounted_record else {}),
            'arrival': arrival,
            'reason': reason, 'docking': docking,
            'raw_sha256': digest(run / 'raw_gt.jsonl'), 'collision_count': isaac['collision_count'],
            'stop_ns': window[-1]['stamp_ns'], 'final_center_map': final, 'target_center_map': case['goal_center_map'],
            'position_error_m': xy, 'position_error_mm': xy * 1000, 'shortest_yaw_error_deg': degrees(angle),
            'max_position_error_m': max_xy, 'max_shortest_yaw_error_deg': degrees(max_angle),
            'position_limit_m': arrival_limits(case)[0], 'yaw_limit_deg': degrees(arrival_limits(case)[1]),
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
