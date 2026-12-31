"""Export paired Studio measurements and effective Nav2 parameters from frozen traces.

Run after studio.precision_matrix and tools.nav2_defaults. No ROS environment required.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import re
import tempfile

from studio.nav_review import preview_values, generated_values
from tools.check_studio_nav import generated
from vehicle_core.model import MODELS, Pose, wrap
from vehicle_core.nav_config import NAV_FIELDS, LEGACY_POINT, POINT_ARRIVAL, POINT_PROFILES, arrival_limits


def encode(value):
    return json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(',', ':'), allow_nan=False)


def canonical(value):
    # Every ROS action is in an isolated, random namespace.
    return json.loads(re.sub(r'(?:planar_[a-f0-9]{10}|defaults_[a-f0-9]{8})/', '{ns}/', encode(value)))


def matching(a, b):
    if isinstance(a, list) and isinstance(b, list):
        return len(a) == len(b) and all(matching(x, y) for x, y in zip(a, b, strict=True))
    if type(a) is float and type(b) is float:
        return math.isclose(a, b, rel_tol=1e-6, abs_tol=1e-10)
    return type(a) is type(b) and a == b


def source(path, value, row, probes):
    """Use only omitted values from the appropriate plugin. Never infer a missing default."""
    if path.startswith('planner_server.GridBased.'):
        family = row['planner_plugin'].split('::')[-1]
        key = {'SmacPlanner2D':'smac2d', 'SmacPlannerHybrid':'smac', 'NavfnPlanner':'navfn',
               'SmacPlannerLattice':'lattice'}.get(family)
        probe = next((p for p in probes if p['planner'] == key), None)
    elif path.startswith('controller_server.FollowPath.'):
        field = path.removeprefix('controller_server.FollowPath.')
        controller = row['controller']
        if field.startswith(('MrpAxis', 'terminal_', 'cruise_plugin')):
            return '平台控制器或评分项', ''
        if row['controller_plugin'].startswith('mrp_terminal::'):
            if field == 'plugin' or row.get('cruise_plugin') != 'nav2_mppi_controller::MPPIController':
                return '平台控制器或评分项', ''
            # NMPC's fallback is the Jazzy MPPI plugin in the same FollowPath namespace.
            controller = 'mppi'
        probe = next((p for p in probes if p['controller'] == controller), None)
    else:
        probe = next((p for p in probes if p['controller'] == row['controller']), probes[0])
    if probe and path in probe['supplied']:
        return '显式装配或安全配置', ''
    if not probe or path not in probe['defaults']:
        return '无同插件默认读回', ''
    ref = canonical(probe['defaults'][path])
    return ('写入值与默认相同' if matching(value, ref) else '写入值与默认不同'), encode(ref)


def bindings(row):
    model = MODELS[row['model']]
    spec = dict(planner=row['planner'], controller=row['controller'], nav_tuning=row['tuning'])
    _, params, _ = generated(model, spec, 'comparison')
    preview = preview_values(model, params)
    result = {}
    for field in row['tuning']:
        for path in generated_values(field, preview):
            node = path.split('.')[0]
            if node.endswith('_costmap'):
                path = node + '/' + path
            result.setdefault(path, []).append(field)
    return result


def point_poses(scene, site):
    """Return the historical or site point in metres and degrees, without CLI aliases."""
    from .point_matrix import GOALS, point_start
    if (scene not in ('site', 'fab') or site not in GOALS
            or site.startswith('site-') != (scene == 'site')):
        raise ValueError(f'Wrong target for scene {scene}: {site}')
    return point_start(scene, site), GOALS[site]


def verify_trial(path, trace, row):
    """Check the recorded switch, target and verdict against the original sampled motion."""
    from .planar_evidence import verify_arrival_samples, verify_start_pose
    from .point_matrix import measurement as summarize
    from tools.planar_matrix import result

    precision = row['mode'] == 'on'
    profile = row.get('arrival_profile')
    if (profile != trace.get('arrival_profile') or
            profile is not None and (precision or profile not in POINT_PROFILES)):
        raise ValueError(f'Wrong arrival profile: {path.name}')
    scene = row.get('scene', 'fab')
    start, goal = point_poses(scene, row['site'])
    model = MODELS[row['model']]
    if ('start' in row or scene == 'site') and tuple(row.get('start') or ()) != start:
        raise ValueError(f'Wrong start for {scene}: {path.name}')
    if 'start_base' in trace or scene == 'site':
        origin = model.base(Pose(start[0], start[1], math.radians(start[2])))
        verify_start_pose(trace.get('start_base'), [origin.x, origin.y, origin.yaw])
    target = [goal[0], goal[1], math.radians(goal[2])]
    actual = model.center(Pose(*trace['goal']))
    entry = row.get('entry')
    if (trace.get('entry') != entry or (entry and not precision)
            or (entry or scene == 'site' or 'destination' in trace) and trace.get('destination') != target):
        raise ValueError(f'Wrong point handoff or destination: {path.name}')
    navigation_target = entry['gate'] if entry else target
    if (row['mode'] not in ('on', 'off') or row['requested_precision'] is not precision
            or tuple(row['goal']) != goal
            or not math.hypot(actual.x-navigation_target[0], actual.y-navigation_target[1]) <= 1e-8
            or not abs(wrap(actual.yaw-navigation_target[2])) <= 1e-8):
        raise ValueError(f'Wrong target or precision setting: {path.name}')
    checked = summarize(result(path, row['exit_code'], 'project', row['planner'], row['controller'],
                               row['tuning'], model=row['model'], precision=precision))
    for key, value in checked.items():
        if key == 'path_points' and key not in row:
            continue  # Older fixed-point summaries predate the path count.
        if key not in row or encode(row[key]) != encode(value):
            raise ValueError(f'Trace and summary disagree on {key}: {path.name}')
    if checked['passed']:
        verify_arrival_samples(trace, dict(target=target, precision_stop=precision,
                                           arrival_profile=row.get('arrival_profile')), model)


def verify_readback(trace, row):
    audit = trace['navigation_readback']
    keys = audit['generated_keys']
    if (trace['project_key'] != row['key'] or audit['status'] != 'matched'
            or any(audit.get(k) for k in ('errors', 'missing', 'differences'))
            or not keys or audit['checked'] != len(keys) or len(set(keys)) != len(keys)
            or not set(keys).issubset(audit['observed'])
            or not row['plugins_matched'] or row['tuning'] != trace['tuning']):
        raise ValueError('Inconsistent evidence: '+row['trace'])
    return audit


def records(folder):
    for file in sorted(folder.glob('domain-*.jsonl')):
        for line in file.read_text().splitlines():
            row = json.loads(line)
            path = folder / row['trace']
            if path.parent != folder or path.suffix != '.json' or path.is_symlink():
                raise ValueError('Invalid trace path')
            trace = json.loads(path.read_text())
            audit = verify_readback(trace, row)
            params = {k: canonical(audit['observed'][k]) for k in audit['generated_keys']}
            inherited = {canonical(k): canonical(v) for k, v in audit['observed'].items() if k not in params}
            yield row, params, inherited, trace


def legacy_options(options):
    """旧版单点默认值只补缺项，保留历史控制器手工覆盖。"""
    xy, yaw = arrival_limits(LEGACY_POINT)
    return dict(goal_xy_m=xy, goal_yaw_rad=yaw) | options


def site_packet(store, row):
    from .point_matrix import prepare
    from .rehearsal import project_key

    legacy = row.get('arrival_profile') == LEGACY_POINT
    strategy = dict(planner=row['planner'], controller=row['controller'],
                    nav_tuning=legacy_options(row['preset']) if legacy else row['preset'],
                    precision_stop=row['preset_precision'])
    packet, _ = prepare(store, row['model'], strategy, row['site'], row['mode'])
    if legacy:
        # project_leg adds these three fields after hashing a single direct point.
        packet['arrival_profile'] = LEGACY_POINT
        packet['continuous_terminal'] = False
        packet['key'] = project_key({k: v for k, v in packet.items() if k not in ('key', 'target', 'station')})
    return packet


def point_verdict(row):
    """Only the audited v2 flag certifies a site point. Never infer it from pose or checker."""
    if (row.get('scene') == 'site' and row['mode'] == 'off'
            and row.get('arrival_profile') == POINT_ARRIVAL):
        audit = row.get('acceptance') or {}
        if audit.get('point_profile') == POINT_ARRIVAL and not row.get('precision_started'):
            value = audit.get('point_passed')
            return value if type(value) is bool else None


def batch_records(directory, settings):
    """Bind new site traces to the compiled grid as well as the declared file hashes.

    Synthetic archives can predate both layout recording and the current compiler.
    They retain their original project keys and never use the site compiler.
    """
    from .precision_matrix import check_record
    from .projects import Projects, SITE

    with tempfile.TemporaryDirectory() as tmp:
        store = Projects(Path(tmp), Path(tmp)/'runs', [SITE]) if settings.get('scene') == 'site' else None
        for row, data, inherited, trace in records(directory):
            check_record(settings, row)
            verify_trial(directory/row['trace'], trace, row)
            if store is not None:
                packet = site_packet(store, row)
                if (packet['key'] != row['key'] or packet.get('arrival_profile') != row.get('arrival_profile')
                        or packet.get('entry') != row.get('entry')
                        or packet['settings']['nav_tuning'] != row['tuning']):
                    raise ValueError('Site project snapshot mismatch: '+row['trace'])
                if any(row.get(k) is not None for k in ('platform_passed', 'task_passed', 'point_comparison_passed', 'acceptance')):
                    from .planar_evidence import project_verdict
                    derived = ('platform_passed', 'task_passed', 'point_comparison_passed', 'acceptance')
                    checked = {k: v for k, v in row.items() if k not in derived}
                    project_verdict(checked, trace, packet)
                    for field in derived:
                        if encode(checked.get(field)) != encode(row.get(field)):
                            raise ValueError(f'{field} 与原始轨迹复核不符')
            yield row, data, inherited


def measurement(row, batch, params):
    prefix = 'controller_server.goal_checker.'
    start, goal = point_poses(row.get('scene', 'fab'), row['site'])
    return {**{k:row[k] for k in ('model','planner','controller','mode','site')}, 'batch':batch,
            'start':encode(start), 'goal':encode(goal),
            'arrival_profile': row.get('arrival_profile') or 'strict',
            'point_passed': point_verdict(row),
            'platform_passed': row.get('platform_passed') if row.get('scene') == 'site' else None,
            'point_comparison_passed': row.get('point_comparison_passed'),
            **{k:row[k] for k in ('name','planner_plugin','controller_plugin','cruise_plugin','preset_precision',
                'passed','nav2_action_succeeded','navigation_passed','strict_navigation_passed','terminal_active',
                'precision_started','corrected','elapsed_s','precision_s','hold_s','max_sample_gap_ms','readback_status')},
            'checker_mm':params[prefix+'xy_goal_tolerance']*1000,
            'checker_deg':math.degrees(params[prefix+'yaw_goal_tolerance']),
            'plan_center_mm':row['planner_endpoint_center_error_m']*1000 if row['planner_endpoint_center_error_m'] is not None else None,
            'plan_yaw_deg':math.degrees(abs(row['planner_endpoint_yaw_error_rad'])) if row['planner_endpoint_yaw_error_rad'] is not None else None,
            **{phase+'_'+k:v for phase in ('navigation','final') for k,v in row[phase].items()},
            'failures':encode(row['failures']), 'preset':encode(row['preset']), 'tuning':encode(row['tuning']),
            'trace':row['trace'],'key':row['key']}


def write(path, rows):
    with path.open('w', newline='', encoding='utf-8-sig') as f:
        writer = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for row in rows for k in row)), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def export(folder, defaults, destination, retry=None):
    from .precision_matrix import batch_scene, cases
    from .point_matrix import trial_passed
    settings = json.loads((folder/'settings.json').read_text())
    scene = batch_scene(settings)
    batches = [('first', folder, settings)]
    if retry:
        repeated = json.loads((retry/'settings.json').read_text())
        if (batch_scene(repeated) != scene or repeated.get('layout') != settings.get('layout')
                or repeated.get('map_hashes') != settings.get('map_hashes')):
            raise ValueError('Retry scene, layout or map hashes differ from the first batch')
        batches.append(('serial', retry, repeated))
    probes = [json.loads(line) for line in defaults.read_text().splitlines()]
    snapshots, results, params, seen = {}, [], [], set()
    profiles = {}
    inventory = []
    first = {}
    for batch, directory, config in batches:
        before = len(results)
        for row, data, inherited in batch_records(directory, config):
            combo = tuple(row[k] for k in ('model','planner','controller','mode'))
            profile = row.get('arrival_profile') or 'strict'
            if profiles.setdefault(row['mode'], profile) != profile:
                raise ValueError('Conflicting arrival profiles in measurement batch')
            ident = (combo, row['site'], batch)
            if ident in seen:
                raise ValueError(f'duplicate record {ident}')
            seen.add(ident)
            trial = combo, row['site']
            if batch == 'first':
                first[trial] = row
            elif (trial not in first or first[trial]['key'] != row['key'] or
                  first[trial].get('arrival_profile') != row.get('arrival_profile') or trial_passed(first[trial])):
                raise ValueError(f'missing identical failed baseline for retry: {trial}')
            results.append(measurement(row, batch, data))
            if combo in snapshots:
                if snapshots[combo] != (data, inherited):
                    raise ValueError(f'configuration changed between sites or retries: {combo}')
                continue
            snapshots[combo] = data, inherited
            for path, value in sorted(inherited.items()):
                kind, default = source(path, value, row, probes)
                comparison = {'写入值与默认相同':'未写入，与省略探针对应值相同',
                              '写入值与默认不同':'未写入，随运行配置变化或与探针不同'}.get(kind, '未写入，无可比省略值')
                inventory.append(dict(model=combo[0], planner=combo[1], controller=combo[2], mode=combo[3],
                                      arrival_profile=profile,
                                      path=path, observed=encode(value), jazzy_omitted=default,
                                      comparison=comparison, origin='节点声明'))
            mapping = bindings(row)
            for path, value in sorted(data.items()):
                kind, default = source(path, value, row, probes)
                fields = mapping.get(path, [])
                origin = ('单点预设' if any(k in row['preset'] for k in fields) else '试验地图' if 'local_resolution_m' in fields
                          else '交接策略' if fields else '平台生成')
                params.append(dict(model=combo[0], planner=combo[1], controller=combo[2], mode=combo[3],
                    arrival_profile=profile,
                    path=path, observed=encode(value), jazzy_omitted=default, comparison=kind, origin=origin,
                    keys=','.join(fields), labels='、'.join(NAV_FIELDS[k]['label'] for k in fields),
                    requested=encode({k: row['tuning'][k] for k in fields}) if fields else ''))
        if len(results) - before != config['total']:
            raise ValueError(f'Incomplete {batch} batch')
    expected = {((model, s['planner'], s['controller'], mode), site)
                for model, s, site, mode in cases(settings['site']) if settings.get('mode') in (None, mode)}
    if len(first) != settings['total'] or set(first) != expected:
        raise ValueError('not all requested first runs have a trace')
    if not inventory:
        raise ValueError('no declared parameter inventory in the supplied traces')
    # A copied parameter table must not silently supply another map's readbacks.
    metadata = {'scene': scene}
    for field in ('layout', 'map_hashes'):
        if settings.get(field) is not None:
            metadata[field] = encode(settings[field])
    for table in (results, params, inventory):
        for item in table:
            item.update(metadata)
    destination.mkdir(exist_ok=True, parents=True)
    write(destination/'precision-gt25.csv',sorted(results,key=lambda r:tuple(r[k] for k in ('model','planner','controller','site','mode','batch'))))
    write(destination/'precision-parameters-gt25.csv',sorted(params,key=lambda r:tuple(r.values())[:5]))
    write(destination/'precision-inherited-gt25.csv', sorted(inventory, key=lambda r: tuple(r.values())[:5]))
    return len(results), len(params), len(inventory)


def slice_records(store, source, folder):
    """Rebuild each single-point snapshot and rescore its original motion, without running ROS."""
    from itertools import product
    from .manual import Probe
    from .planar import project_leg
    from .planar_evidence import blocked_final_turn, gate_destination_error, point_stop_comparison, verify_project_trace
    from .point_goals import sample_pair
    from .point_matrix import vehicle_options
    from .rehearsal import compile_project, project_key
    from .slice_matrix import apply_trial_options, configure_trial, failure_stage
    from tools.planar_matrix import result

    cfg = json.loads((folder/'inputs.json').read_text())
    _, raw = store.source(source)
    if cfg['hashes'] != raw['map_hashes'] or cfg['slice'] != raw['slice']:
        raise ValueError(f'Slice mismatch: {folder}')
    modes = ('off', 'on') if cfg['mode'] == 'both' else (cfg['mode'],)
    missing = set(product(cfg['cases'], cfg['seeds'], modes))
    if (not missing or cfg['mode'] not in ('on', 'off', 'both')
            or len(missing) != len(cfg['cases'])*len(cfg['seeds'])*len(modes)
            or (cfg['mode'] == 'both' and any(cfg.get(k) for k in
                                            ('candidate', 'reserve', 'link_grid_goal', 'align_before_goal', 'straighten_pivot', 'hybrid_approach', 'tuning')))):
        raise ValueError('Invalid or duplicate slice matrix inputs')
    base_dwb = cfg.get('base_dwb', False)
    if type(base_dwb) is not bool or (base_dwb and (
            not all(case.endswith('/navfn/dwb') for case in cfg['cases'])
            or any(cfg.get(k) for k in ('candidate', 'tuning', 'reserve', 'link_grid_goal',
                                        'align_before_goal', 'hybrid_approach', 'straighten_pivot')))):
        raise ValueError('Invalid base DWB batch')
    for line in (folder/'summary.jsonl').read_text().splitlines():
        row = json.loads(line)
        name, planner, controller = (row[k] for k in ('model','planner','controller'))
        seed, mode = row['seed'], row['mode']
        entry = ('/'.join((name, planner, controller)), seed, mode)
        if entry not in missing:
            raise ValueError(f'Unexpected or duplicate run: {entry}')
        missing.remove(entry)
        base = dict(batch=folder.name, model=name, planner=planner, controller=controller, seed=seed,
                    continuous=bool(cfg.get('continuous')), kind=cfg['kind'], mode=mode,
                    candidate=row.get('candidate'), link_grid_goal=bool(cfg.get('link_grid_goal')),
                    overrides=encode(cfg.get('tuning', {})),
                    map_sha256=cfg['hashes']['map.png'], start=encode(row.get('start')), goal=encode(row.get('goal')),
                    tuning=encode(row.get('tuning')), project_key=row.get('key'), failures=encode(row.get('failures')))
        if base_dwb:
            base['base_dwb'] = True
        if cfg.get('hybrid_approach'):
            base['hybrid_approach'] = cfg['hybrid_approach']
        if not row.get('trace'):
            if row['passed'] or not row.get('failures'):
                raise ValueError(f'Missing trace: {entry}')
            yield dict(base, passed=False, stage=row['stage'], evidence='no_trace')
            continue
        path = (folder/mode if cfg['mode']=='both' else folder)/row['trace']
        if (path.parent != (folder/mode if cfg['mode']=='both' else folder) or path.is_symlink()
                or path.parent.is_symlink() or Path(row['trace']).name != row['trace']
                or path.name != f'{name}-{planner}-{controller}-{seed}.json'):
            raise ValueError(f'Invalid trace path: {entry}')
        trace = json.loads(path.read_text())
        d = store.template(source)['draft']
        d = type(d).model_validate(dict(d.model_dump(), model=name, **vehicle_options(cfg['vehicle'])))
        verify_readback(trace, row)
        configure_trial(d, planner, controller, mode == 'on', base['link_grid_goal'], cfg.get('reserve'),
                        base_dwb=base_dwb)
        profile = trace.get('arrival_profile')
        if profile is not None and (mode != 'off' or profile not in POINT_PROFILES):
            raise ValueError(f'Invalid slice arrival profile: {entry}')
        if controller == 'graceful' and (profile == LEGACY_POINT or
                                         (mode == 'on' and 'precision_policy' not in cfg)):
            # Old direct Graceful presets carried explicit checker limits.
            if planner != 'lattice' and not (name == 'differential' and planner == 'smac2d'):
                d.nav_tuning.setdefault('goal_xy_m', .000005)
                d.nav_tuning.setdefault('goal_yaw_rad', .00001 if name == 'differential' and planner != 'smac' else .00004)
        if (cfg.get('precision_policy') != 'auto-axis-v2' and planner != 'navfn'
                and name in ('mecanum', 'orthogonal_omni', 'dual_steer') and controller in ('mppi','dwb','nmpc')
                and d.nav_tuning.get('travel_mode') == 0):
            d.nav_tuning['travel_mode'] = 1
        d.align_before_goal = cfg.get('align_before_goal', False)
        d.straighten_pivot = cfg.get('straighten_pivot', False)
        d.hybrid_approach = cfg.get('hybrid_approach')
        if cfg['start']:
            d.start, d.missing_start = cfg['start'], False
        probe = Probe(store, d, sampling_start=cfg['random_start'])
        pair = sample_pair(probe, seed,
                           None if cfg['random_start'] else d.start, cfg['kind'],
                           connected=cfg['connected'], continuous=base['continuous'])
        if pair['goal'] != row['goal'] or pair['start'] != row['start']:
            raise ValueError(f'Random pair mismatch: {entry}')
        d.start, d.goal, d.missing_start, d.missing_goal = pair['start'], pair['goal'], False, False
        if cfg['candidate'] and d.align_before_goal and 'candidate_version' not in cfg:
            # Reconstruct the retired handoff-only comparison from its original
            # preset. Never use this delta for a new trial.
            if ((planner, controller, mode) != ('navfn', 'graceful', 'on')
                    or d.nav_tuning.get('goal_xy_m') != .000005
                    or d.nav_tuning.get('goal_yaw_rad') not in (.00001, .00004)):
                raise ValueError(f'Invalid historical handoff: {entry}')
            d.nav_tuning['goal_xy_m'] = .0001
            label = '导航在 0.1 mm 内交接，最终仍按 0.01 mm 验收'
            apply_trial_options(d, probe, False, cfg.get('tuning', {}))
        else:
            expected = 'turn-v1' if cfg['candidate'] and d.align_before_goal else None
            if cfg.get('candidate_version') != expected:
                raise ValueError(f'Unknown candidate version: {entry}')
            label = apply_trial_options(d, probe, cfg['candidate'], cfg.get('tuning', {}))
        # Older batches used a half-cell diagonal. Recover that formula only
        # for its original label and unversioned inputs; never reuse row values.
        if ('tuning' not in cfg and label == '按全局栅格预留一格对角线'
                and row.get('candidate') == '按全局栅格预留半格对角线'):
            label = row['candidate']
            opts = d.nav_tuning
            budget = opts['goal_xy_m'] - opts['path_xy_reserve_m']
            reserve = math.ceil(1000 * probe.grid.resolution / math.sqrt(2)) / 1000
            opts.update(goal_xy_m=round(budget + reserve, 9), path_xy_reserve_m=reserve)
        if cfg.get('pivot_policy') not in (None, 'handoff'):
            raise ValueError('Unknown point pivot policy')
        if cfg.get('precision_policy') not in (None, 'auto-axis-v1', 'auto-axis-v2'):
            raise ValueError('Unknown precision policy')
        if profile == LEGACY_POINT:
            d.nav_tuning = legacy_options(d.nav_tuning)
        summary, payload, _ = compile_project(store, d, _fixed_pivot_replay='pivot_policy' not in cfg,
                                              _axis_v1_replay=cfg.get('precision_policy') == 'auto-axis-v1',
                                              _legacy_precision_replay='precision_policy' not in cfg)
        if profile == LEGACY_POINT and payload.get('arrival_profile') == POINT_ARRIVAL:
            payload['arrival_profile'] = LEGACY_POINT
            summary['key'] = project_key(payload)
        if payload.get('point_alignment') != row.get('point_alignment'):
            raise ValueError(f'Point alignment mismatch: {entry}')
        if 'initial_turn_conflicts' in summary:
            base['initial_turn_conflicts'] = encode(summary['initial_turn_conflicts'])
        if 'point_alignment' in payload:
            base['point_alignment'] = payload['point_alignment']
            base['point_entry'] = encode(payload['entries'])
            base['straighten_pivot'] = d.straighten_pivot
            base['pivot_chord_m'] = trace.get('pivot_chord', {}).get('length_m')
        if 'controller_turn' in payload:
            base['controller_turn'] = encode(payload['controller_turn'])
        if label != row.get('candidate') or payload['settings']['nav_tuning'] != row['tuning']:
            raise ValueError(f'Preset or candidate mismatch: {entry}')
        checked = result(path, row['exit_code'], 'project', planner, controller, row['tuning'],
                         model=name, precision=mode=='on')
        if (summary['key'] != row['key'] or checked['passed'] != row['passed']
                or checked.get('readback_status') != 'matched' or not checked.get('plugins_matched')):
            raise ValueError(f'Inconsistent snapshot, verdict or parameters: {path}')
        packet = project_leg(payload, summary['key'], 0)
        verify_project_trace(trace, packet, checked['passed'])
        turn = None if checked['passed'] else blocked_final_turn(trace, packet)
        stop = None if checked['passed'] else point_stop_comparison(trace, packet, probe.model)
        from .point_matrix import measurement as summarize
        metrics = summarize(checked)
        if not trace.get('plan'):
            metrics['navigation'] = metrics['final'] = dict(center_mm=None, yaw_deg=None)
        if (('path_points' in row and metrics['path_points'] != row['path_points'])
                or any(metrics[k] != row[k] for k in ('navigation','final','failures','precision_started'))):
            raise ValueError(f'Trace disagrees with summary: {path}')
        if packet.get('entry'):
            base['navigation_reference'] = 'gate'
            # Preserve raw summary checks above. When navigation failed, its last
            # distance to the gate must not be exported as distance to the goal.
            if not metrics['precision_started']:
                end = gate_destination_error(trace, packet, probe.model)
                metrics['final'] = dict(center_mm=1000*end['center_error_m'] if end else None,
                                        yaw_deg=abs(math.degrees(end['yaw_error_rad'])) if end else None)
        elif d.align_before_goal:
            base['navigation_reference'] = 'destination'
        yield dict(base, passed=checked['passed'], stage=failure_stage(metrics, trace), evidence='rechecked',
                   arrival_profile=trace.get('arrival_profile') or 'strict', readback=checked['readback_status'],
                   original_endpoint_center_m=checked.get('planner_endpoint_center_error_m'),
                   original_endpoint_yaw_rad=checked.get('planner_endpoint_yaw_error_rad'),
                   link_m=trace.get('grid_link', {}).get('length_m'),
                   blocked_final_turn=encode(turn) if turn else '',
                   point_stop_comparison=encode(stop) if stop else '',
                   action_succeeded=metrics['nav2_action_succeeded'], precision_started=metrics['precision_started'],
                   corrected=metrics['corrected'], hold_s=metrics['hold_s'], elapsed_s=metrics['elapsed_s'],
                   gap_end_unix_ns=(metrics['longest_step'] or {}).get('end_unix_ns'),
                   precision_s=metrics['precision_s'], max_gap_ms=max(metrics['max_sample_gap_ms'] or 0.,
                       (metrics['longest_step'] or {}).get('gap_ms', 0.)),
                   **{f'{stage}_{k}': v for stage in ('navigation','final') for k,v in metrics[stage].items()})
    if missing:
        raise ValueError(f'Incomplete batch, {len(missing)} missing: {folder}')


def export_slices(source, folders, destination):
    """Copy the three map inputs into a private project; never modify the user's saved project."""
    import shutil
    from .projects import Projects
    if len({f.name for f in folders}) != len(folders):
        raise ValueError('Use distinct batch names')
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp).resolve()
        dest = root/'slices'/('0'*32)
        dest.mkdir(parents=True)
        for file in ('source.json','map.yaml','map.png'):
            shutil.copyfile(source/file, dest/file)
        store = Projects(root, root/'runs', [])
        key, = store.sources
        rows = [r for folder in folders for r in slice_records(store, key, folder)]
    write(destination, sorted(rows, key=lambda r: tuple(r[k] for k in
          ('batch','seed','model','planner','controller','mode'))))
    return len(rows)


if __name__ == '__main__':
    import sys
    if sys.argv[1:2] == ['slices']:
        parser = argparse.ArgumentParser(description=export_slices.__doc__)
        parser.add_argument('source', type=Path)
        parser.add_argument('destination', type=Path)
        parser.add_argument('folders', type=Path, nargs='+')
        print(export_slices(**vars(parser.parse_args(sys.argv[2:]))))
        raise SystemExit(0)
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('folder','defaults','destination'):
        parser.add_argument(key,type=Path)
    parser.add_argument('--retry',type=Path)
    opts = parser.parse_args()
    print(export(**vars(opts)))
