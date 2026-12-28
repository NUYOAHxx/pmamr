"""Independent size × station trials. Shared directory coordinates Kit and the ROS container."""
import argparse
from copy import deepcopy
import csv
from html import escape
from io import StringIO
import json
from math import degrees, hypot
from os.path import relpath
from pathlib import Path
import re
from shutil import copyfile
import subprocess
import time

from vehicle_core.course import (SITE, CASE_NAME, PARAMS_NAME, TREE_NAME, digest, freeze, load_case,
                                 read_json, require, verify_run, write_json, write_text)
from vehicle_core.model import load_model, recorded_model
from vehicle_core.workbench import dimensions, sized_vehicle, target_center, resolve_station
from vehicle_core.experiments import choices
from vehicle_core.screening import Corridor
from vehicle_core.nav_config import navigation_selection, tuning


def entries(rows, *, stations=False):
    require(isinstance(rows, list) and rows, 'empty comparison list')
    ids = [row['id'] for row in rows]
    pattern = '[一-鿿A-Za-z0-9_][一-鿿A-Za-z0-9_-]*' if stations else '[A-Za-z0-9_][A-Za-z0-9_-]*'
    require(all(isinstance(key, str) and re.fullmatch(pattern, key) for key in ids)
            and len(set(ids)) == len(ids), 'use unique alphanumeric ids')
    return rows


def append_entry(config, key, entry):
    if config.exists():
        data = read_json(config)
        require(set(data) >= {'course','targets'} and ('variants' in data or 'scan' in data)
                and config.name != 'batch.json',
                'choose an editable comparison JSON')
        from vehicle_core.workspace import project
        project(config)
        if key=='variants':
            require('site_search' not in data,'edit site base_vehicles instead')
            data.setdefault('variants', [])
    else:
        require(config.suffix == '.json' and config.name not in ('warehouse.json','batch.json'),
                'choose a new comparison JSON, e.g. compare.json')
        source = 'warehouse.json' if (config.parent/'warehouse.json').is_file() else relpath(SITE, config.parent.resolve())
        data = dict(course=source, variants=[], targets=[])
    if key == 'variants':
        sized_vehicle(entry['vehicle'], entry['dimensions_mm'], entry['linked'])
        require(not ('load' in entry['vehicle'] and 'loads' in data),
                'append an empty vehicle when using a load matrix')
        entry['id'] = 'v'+str(len(data[key])+1)
    else:
        require(key == 'targets', 'unknown list')
        target_center(None, entry)
    data[key].append(entry)
    entries(data[key], stations=key=="targets")
    write_json(config, data)
    return f"Saved {entry['id']} to {config.name}"


def new_directory(root, count):
    socket = root/f'r{count:05d}'/'io.sock'
    require(len(str(socket).encode()) < 100, f'批次 Unix socket 通信路径过长（{len(str(socket).encode())} 字节，须少于 100）。请用 --runs 指定更短的试验目录，并同步 Kit 与 Station。')
    root.mkdir(mode=0o700)


def prepare_batch(config, root, screen=False, progress=None):
    original = read_json(config)
    data = deepcopy(original)
    require(type(data.get('adaptive_entry',False)) is bool and
            (not data.get('adaptive_entry') or 'entry_distance_m' in data),'invalid adaptive entry configuration')
    source = (config.parent/data['course']).resolve()
    common = read_json(source)
    hashes = {}
    if 'site_search' in data:
        from vehicle_core.site_search import bind
        hashes = bind(config,data,source,common,screen)
        require(read_json(source)==common,'course changed during site validation')
        if screen:
            hashes[config] = digest(config)
            require(read_json(config)==original,'search config changed during site validation')
    require('fleet' not in common and not root.exists(), 'use a common single course and a new batch directory')
    targets = entries(data['targets'], stations=True)
    variants = choices(data, entries)
    repeats = data.get('repeats', 1)
    require(type(repeats) is int and repeats > 0, 'positive repeats required')
    rows = []
    if screen:
        root.mkdir(mode=0o700)
    else:
        new_directory(root, len(variants)*len(targets)*repeats)
    grids, assessments = {}, {}
    if 'site_search' in data:
        write_json(root/'site-inputs.json',data['site_signature'])
    fields = {}
    geometry = {}
    total = len(variants)*len(targets)*repeats
    for variant in variants:
        if progress:
            progress(len(rows),total,variant['id'])
        require(set(variant) <= {'id','vehicle','dimensions_mm','linked','navigation','nav_tuning','_profile'}, 'unknown variant field')
        selection = variant['vehicle']
        try:
            if 'dimensions_mm' in variant:
                selection = sized_vehicle(selection, variant['dimensions_mm'], variant.get('linked', True))
            model = load_model(selection)
        except ValueError as exc:
            if 'scan' not in data or 'dimensions_mm' not in variant:
                raise
            for target in targets:
                for repeat in range(1,repeats+1):
                    rows.append(dict(run=f'r{len(rows)+1:05d}', variant=variant['id'], model=selection['model'],
                                     target=target['id'],repeat=repeat,rejected=str(exc),failure_code='assembly',
                                     load_profile=variant.get('_profile','empty'),
                                     **dict(zip(('body_length_mm','body_width_mm','height_mm'),variant['dimensions_mm'], strict=True))))
            continue
        overrides = tuning(variant if 'nav_tuning' in variant else common)
        nav = navigation_selection(variant if 'navigation' in variant else common, model)
        for spec in targets:
            target = resolve_station(model,spec)
            if 'station_map' in target:
                require(target['machine_root'] in common['coverage'].get('machine_roots', []),
                        'station machine_root must be a reviewed machine')
            for repeat in range(1, repeats+1):
                folder = root/f'r{len(rows)+1:05d}'
                settings = deepcopy(common)
                settings.update(vehicle=deepcopy(selection),
                                comparison=dict(variant=variant['id'], target=target, repeat=repeat))
                settings['navigation'] = nav
                settings['nav_tuning'] = dict(overrides)
                row = dict(run=folder.name, variant=variant['id'], model=model.name, target=target['id'],
                           load_profile=variant.get('_profile',str(model.payload) if model.payload else 'empty'),
                           repeat=repeat, loaded=bool(model.payload), **nav, **dimensions(model))
                if overrides:
                    row['nav_tuning'] = dict(overrides)
                row['screen_mode'] = 'USD AABB' if 'height_profile' in common else '2D'
                if 'apex_map' in spec:
                    from math import radians, sin
                    normal = target['gap_mm']*sin(radians(spec['opening_deg']/2))
                    row.update(forward_gap_mm=target['gap_mm'],wall_normal_mm=normal)
                    if normal <= common.get('clearance_m',{}).get('static',.01)*1000:
                        rows.append(dict(row,rejected='front corners cannot clear wedge'))
                        continue
                settings['goal_center_map'] = target_center(model,target)
                if 'entry_distance_m' in data:
                    settings['comparison']['entry_distance_m'] = data['entry_distance_m']
                if data.get('adaptive_entry'):
                    settings['comparison']['adaptive_entry'] = True
                settings['comparison']['load_profile'] = row['load_profile']
                try:
                    cache_key = (repr(selection),spec['id'])
                    if screen and cache_key in geometry:
                        row.update(geometry[cache_key])
                        rows.append(row)
                        continue
                    original_keys = set(row)
                    case = load_case(source, settings, grids=grids)
                    if data.get('adaptive_entry'):
                        row.update(settings['comparison']['entry_plan'])
                        row['gate_map'] = [case.nav_goal.x,case.nav_goal.y,case.nav_goal.yaw]
                        row.update(goal_map=settings['goal_center_map'],envelope=list(model.envelope),
                                   center_offset=[model.center_x,model.center_y],
                                   static_margin_m=settings['clearance_m']['static'])
                    if not fields:
                        from evaluation.replay import save_map
                        save_map(root,case.grid,case.settings)
                        shared_grid = case.grid
                    require(case.grid is shared_grid, 'comparison map changed')
                    layer = id(case.planning_grid)
                    if layer not in fields:
                        fields[layer] = Corridor(case.planning_grid)
                    field = fields[layer]
                    key = (layer, model.envelope, model.center_x, model.center_y, case.nav_goal)
                    if key not in assessments:
                        assessments[key] = field.assess(case)
                    row.update(assessments[key])
                    if 'rejected' not in row:
                        if screen:
                            row['screened'] = True
                        else:
                            freeze(case,folder,hashes)
                            row['manifest'] = digest(folder/'manifest.json')
                except ValueError as exc:
                    if not any(reason in str(exc) for reason in ('footprint is not map-free',
                               'formal trial needs','blocked relative sweep')):
                        raise
                    row['rejected'] = str(exc)
                if screen:
                    geometry[cache_key] = {k:v for k,v in row.items() if k not in original_keys}
                rows.append(row)
    if progress:
        progress(len(rows),total,'report')
    require(all(digest(path)==value for path,value in hashes.items()), 'inputs changed during preparation')
    write_json(root/('screen.json' if screen else 'batch.json'), rows)
    report(root)
    if screen:
        write_finalists(root,data,source)
        if 'refine_mm' in data:
            from vehicle_core.site_search import refine
            from os.path import relpath
            frontier = read_json(root/'selection.json')['screen_frontier']
            if frontier:
                fine = refine(original,frontier,data['refine_mm'])
                if 'site_search' in data:
                    fine['parent_site'] = {k:v for k,v in data['site_signature'].items() if k!='search'}
                fine.pop('refine_mm')
                fine['course'] = relpath(source,root.resolve())
                if 'targets_file' in fine:
                    fine['targets_file'] = relpath((config.parent/fine['targets_file']).resolve(),root.resolve())
                write_json(root/'refine.json',fine)
    return rows


def write_finalists(root,data,source):
    # Preserve load and navigation expansion. Preparation always revalidates the map and geometry.
    from os.path import relpath
    summary = read_json(root/'selection.json')
    winners = [item['variant'] for item in summary['maxima'] if item['basis']=='screened']
    if winners:
        from vehicle_core.site_search import shortlist
        write_json(root/'finalists.json',dict(shortlist(data,winners),course=relpath(source.resolve(),root.resolve())))
    return winners


def roster(root):
    rows = read_json(root/'batch.json')
    require(isinstance(rows, list) and rows, 'empty or malformed batch')
    seen = set()
    for index, row in enumerate(rows, 1):
        require(row['run'] == f'r{index:05d}', 'invalid batch order')
        key = row['variant'], row['target'], row.get('repeat', 1)
        require(key not in seen, 'duplicate batch trial')
        seen.add(key)
        require(not row.get('screened'), 'screening is not a batch run')
        if 'rejected' not in row:
            path = root/row['run']
            require(not path.is_symlink() and digest(path/'manifest.json') == row['manifest'], 'changed batch member')
    require({p.parent.name for p in root.glob('r*/manifest.json')} ==
            {r['run'] for r in rows if 'rejected' not in r}, 'batch roster incomplete')
    return rows


def completion(folder, row):
    result = read_json(folder/'evaluation.json')
    if result.get('isolated_failure'):
        isaac = read_json(folder/'isaac_result.json')
        require(result['status'] == isaac['status'] == 'failed' and not result.get('arrival')
                and result['isolated_failure'] == isaac['isolated_failure']
                and digest(folder/'manifest.json') == row['manifest']
                and result['case_sha256'] == read_json(folder/'manifest.json')['case_sha256'],
                'invalid isolated failure')
        return dict(status='failed', manifest=row['manifest'], evaluation=digest(folder/'evaluation.json'),
                    evidence={f:digest(folder/f) for f in ('isaac_result.json','ros_trial.json','isaac_preflight.json','arrival.json')
                              if f!='arrival.json' or (folder/f).exists()})
    require(result.get('arrival') and result['status'] in ('passed', 'failed')
            and read_json(folder/'isaac_result.json')['status'] == 'done'
            and digest(folder/'manifest.json') == row['manifest']
            and result['case_sha256'] == read_json(folder/'manifest.json')['case_sha256'],
            'invalid or incomplete batch evaluation')
    return dict(status=result['status'], manifest=row['manifest'],
                evaluation=digest(folder/'evaluation.json'))


def completed(folder, row):
    if not (folder/'evaluated.json').exists():
        return False
    require(read_json(folder/'evaluated.json') == completion(folder, row), 'changed batch evaluation')
    return True


def retry(root, destination, failed_only=False, selected=None, *, repeat_all=False, variants=None):
    require(variants is None or (repeat_all and variants), 'missing finalist selection')
    require(not repeat_all or (not failed_only and selected is None), 'repeat all or choose a retry subset')
    if selected is not None:
        require(failed_only and selected and len(set(selected))==len(selected),
                'select unique failed run IDs')
    require(repeat_all or failed_only or (root/'halt.json').is_file(), 'retry only a halted batch')
    pending = []
    for row in roster(root):
        if 'rejected' in row:
            continue
        if repeat_all:
            if variants is not None and row["variant"] not in variants:
                continue
            pending.append(row)
            continue
        folder = root/row['run']
        if not completed(folder,row):
            require(not failed_only, 'finish or resume the batch before selecting failed points')
            pending.append(row)
        elif failed_only:
            result = read_json(folder/'evaluation.json')
            if result['status']=='failed' and (selected is None or row['run'] in selected):
                require(digest(folder/'raw_gt.jsonl')==result['raw_sha256'],'failed trial GT changed')
                pending.append(row)
    require(variants is None or variants == {r["variant"] for r in pending}, 'finalist variants changed')
    require(selected is None or set(selected)=={r['run'] for r in pending},'selection contains ineligible runs')
    require(pending and not destination.exists(), 'need eligible trials and a new destination')
    new_directory(destination, len(pending))
    rows = []
    for index, row in enumerate(pending, 1):
        folder = destination/f'r{index:05d}'
        folder.mkdir(mode=0o700)
        for name in (CASE_NAME, PARAMS_NAME, TREE_NAME, 'manifest.json'):
            copyfile(root/row['run']/name, folder/name)
        verify_run(folder)
        rows.append(dict(row, run=folder.name, previous_run=row['run']))
    if (root/'review-map.json').is_file():
        copyfile(root/'review-map.json',destination/'review-map.json')
    write_json(destination/'batch.json', rows)
    report(destination)
    return rows


def next_trial(root, rows):
    for row in rows:
        if 'rejected' in row:
            continue
        folder = root/row['run']
        if not completed(folder, row):
            return folder
    return None


def metrics(folder, case, points=None):
    from vehicle_core.model import Pose, Twist, raw_pose
    model = recorded_model(case)
    fixed_omni = model.holonomic and not model.steering
    peak_request = None
    wheel_limited_s = 0.
    transform = Pose(*case['map_from_world'])
    previous = None
    length = rotation = 0.
    nav_length = nav_rotation = 0.
    nav_turn = nav_flips = 0
    rapid_yaw = rapid_drive = 0
    last_yaw = last_drive = None
    nav_direction = 0
    phase_time = {}
    steer_time = dict(aligning=0., braking_for_steer=0., unreachable=0.)
    nav_requested = 0.
    fine_yaw = fine_peak = None
    prior_stamp = None
    direction = turn = flips = switches = 0
    start = end = fine_start = exit_start = None
    from vehicle_core.model import wrap
    with (folder/'raw_gt.jsonl').open() as stream:
        for line in stream:
            sample = json.loads(line)
            if sample['phase'] not in ('nav','nav_stop','fine','insert','settle','exit','turn','depart'):
                continue
            if start is None:
                start = sample['stamp_ns']
            end = sample['stamp_ns']
            if prior_stamp is not None:
                dt = (end-prior_stamp)/1e9
                phase_time[sample['phase']] = phase_time.get(sample['phase'],0)+dt
                # The sample describes execution over the preceding step. Do
                # not blame congestion or requested stops on the steering gear.
                if (sample['phase']=='nav' and not sample.get('yielding')
                        and any(sample.get('demand_vxyw', ())) and sample.get('actuation')):
                    if model.steering:
                        nav_requested += dt
                        mode = sample['actuation']
                        if mode in steer_time:
                            steer_time[mode] += dt
                    elif fixed_omni:
                        # Demand is already body-limited, but precedes wheel saturation.
                        rates = model.wheel_rates(Twist.from_vector(sample['demand_vxyw']))
                        ratio = max(abs(r)/w.max_rad_s for r,w in zip(rates, model.wheels, strict=True))
                        peak_request = max(peak_request or 0., ratio)
                        if ratio > 1. + 1e-9:
                            wheel_limited_s += dt
            prior_stamp = end
            if exit_start is None and sample['phase']=='exit':
                exit_start = end
            if fine_start is None and sample['phase']=='fine':
                fine_start = end
            pose = model.center(raw_pose(sample))
            if sample['phase']=='fine':
                if fine_yaw is None:
                    fine_yaw, fine_peak = pose.yaw, 0.
                fine_peak = max(fine_peak, degrees(abs(wrap(pose.yaw-fine_yaw))))
            if points is not None:
                mapped = transform.compose(pose)
                points.append((round(mapped.x,5),round(mapped.y,5),round(mapped.yaw,6),
                               sample['phase'],round((end-start)/1e9,4)))
            if previous:
                ds = hypot(pose.x-previous.x, pose.y-previous.y)
                dyaw = abs(wrap(pose.yaw-previous.yaw))
                length += ds
                rotation += dyaw
                if sample['phase']=='nav':
                    nav_length += ds
                    nav_rotation += dyaw
            previous = pose
            vx, _, w = sample['drive_vxyw']
            if abs(w) > .02:
                sign = 1 if w > 0 else -1
                if sample['phase']=='nav':
                    nav_flips += int(sign*nav_turn < 0)
                    if sign*nav_turn < 0 and end-last_yaw<=500_000_000:
                        rapid_yaw += 1
                    if sign!=nav_turn:
                        last_yaw = end
                    nav_turn = sign
                flips += int(sign*turn < 0)
                turn = sign
            if abs(vx) > .005:
                sign = 1 if vx > 0 else -1
                if sample['phase']=='nav' and sign!=nav_direction:
                    if nav_direction and end-last_drive<=500_000_000:
                        rapid_drive += 1
                    last_drive,nav_direction = end,sign
                switches += int(sign*direction < 0)
                direction = sign
    if start is None:
        return {}
    trial = read_json(folder/'ros_trial.json')
    timing = trial.get('timing',[])
    return dict(fine_peak_turn_deg=fine_peak, fine_exit=trial.get('fine_exit'),
                nav_peak_wheel_request_pct=100*peak_request if peak_request is not None else None,
                nav_wheel_limited_s=wheel_limited_s if peak_request is not None else None,
                nav_steer_demand_s=nav_requested if nav_requested else None,
                nav_align_s=steer_time['aligning'] if nav_requested else None,
                nav_steer_brake_s=steer_time['braking_for_steer'] if nav_requested else None,
                nav_unreachable_s=steer_time['unreachable'] if nav_requested else None,
                nav_short_yaw_changes=rapid_yaw,nav_short_drive_changes=rapid_drive,
                oscillating_samples=sum(bool(t.get('oscillating')) for t in timing),
                min_nav_scale=min((t['nav_scale'] for t in timing if 'nav_scale' in t),default=None),
                reversal_brakes=max((t.get('reversal_brakes',0) for t in timing),default=0),
                insert_s=phase_time.get('insert'),turn_s=phase_time.get('turn'),depart_s=phase_time.get('depart'),
                sim_s=(end-start)/1e9, path_m=length, rotation_rad=rotation, yaw_reversals=flips,
                exit_s=(end-exit_start)/1e9 if exit_start else None,
                fine_and_settle_s=((exit_start or end)-fine_start)/1e9 if fine_start is not None else None,
                reused_nav2=trial.get('reused_nav2'),preflight_wall_s=trial.get('preflight_wall_s'),
                handoff_wall_s=trial.get('handoff_wall_s'),
                nav_yaw_reversals_per_m=nav_flips/nav_length if nav_length>.001 else None,
                nav_rotation_rad_per_m=nav_rotation/nav_length if nav_length>.001 else None,
                direction_changes=switches, plan_messages=len(trial.get('plan_observations', [])))


def summarize(root, row, tracks=None):
    try:
        return _summarize(root, row, tracks)
    except (OSError, ValueError, KeyError, TypeError, AttributeError, IndexError, ArithmeticError) as exc:
        return dict(row, status='invalid', reason=str(exc))


def _summarize(root, row, tracks):
    folder = root/row['run']
    info = {key: value for key,value in row.items() if key not in ('manifest','rejected')}
    if 'rejected' in row:
        return dict(info, status='rejected', reason=row['rejected'])
    if row.get('screened'):
        return dict(info,status='screened')
    try:
        verify_run(folder,verify_assets=False)
        case = read_json(folder/'case.json')
        if 'nav_tuning' in row:
            require(row['nav_tuning'] == case.get('nav_tuning', {}), 'batch tuning differs from frozen case')
        comparison = case.get('comparison')
        if comparison:
            model = recorded_model(case)
            if comparison.get('adaptive_entry'):
                from vehicle_core.slot import entry
                from vehicle_core.model import Pose
                plan = comparison['entry_plan']
                gate = entry(Pose(*case['goal_center_map']),plan['back_m'],plan['lateral_m'])
                info.update(envelope=list(model.envelope),center_offset=[model.center_x,model.center_y],
                            goal_map=case['goal_center_map'],static_margin_m=case['clearance_m']['static'])
                require(all(row.get(k)==v for k,v in plan.items()) and
                        row.get('gate_map')==[gate.x,gate.y,gate.yaw], 'batch entry differs from frozen case')
            require(all(row.get(k) == v for k, v in dimensions(model).items())
                    and row['loaded'] is bool(model.payload)
                    and row['load_profile'] == comparison.get('load_profile', row['load_profile']),
                    'batch dimensions or load differ from frozen case')
            require(row['variant']==comparison['variant'] and row['target']==comparison['target']['id']
                    and row['repeat']==comparison['repeat'] and row['model']==case['vehicle']['model'],
                    'batch labels differ from frozen case')
    except (OSError,ValueError,KeyError,TypeError) as exc:
        return dict(info,status='invalid',reason=str(exc))
    info.update(case['navigation'])
    actual_model = recorded_model(case)
    info.update(envelope=list(actual_model.envelope),center_offset=[actual_model.center_x,actual_model.center_y],
                static_margin_m=case['clearance_m']['static'])
    if not (folder/'evaluation.json').exists():
        if (folder/'isaac_result.json').exists():
            isaac = read_json(folder/'isaac_result.json')
            if isaac.get('status') == 'failed':
                return dict(info, status='failed', reason=isaac.get('fault'),
                            collision_count=isaac.get('collision_count'),blocked=isaac.get('blocked'))
        return dict(info, status='incomplete' if (folder/'isaac.started').exists() else 'pending')
    result = read_json(folder/'evaluation.json')
    if result['status'] == 'passed' or result.get('arrival') or (folder/'evaluated.json').exists():
        try:
            if not completed(folder, row):
                return dict(info, status='incomplete', reason='awaiting batch completion')
            if digest(folder/'raw_gt.jsonl') != result['raw_sha256']:
                return dict(info, status='invalid', reason='raw GT changed')
        except (OSError, ValueError, KeyError, TypeError) as exc:
            return dict(info, status='invalid', reason=str(exc))
    info.update(status=result['status'], reason=result.get('reason') or result.get('isaac_fault') or result.get('ros_fault'))
    for key in ('position_error_mm', 'shortest_yaw_error_deg', 'collision_count', 'blocked'):
        info[key] = result.get(key)
    if result.get('bay'):
        info.update(result['bay'])
        if 'gate_index' in info:
            plan = case['comparison']['entry_options'][info['gate_index']]
            from vehicle_core.slot import entry
            from vehicle_core.model import Pose
            gate = entry(Pose(*case['goal_center_map']),plan['back_m'],plan['lateral_m'])
            info.update(plan,gate_map=[gate.x,gate.y,gate.yaw])
    if not info['blocked'] and (folder/'isaac_result.json').is_file():
        info['blocked'] = read_json(folder/'isaac_result.json').get('blocked')
    if result.get('arrival') or (result.get('isolated_failure') and (folder/'evaluated.json').exists()):
        points = []
        info.update(metrics(folder, case, points))
        info.update(result.get('diagnostics',{}))
        for kind in ('static','peer'):
            risk = info.get(kind+'_closest')
            if risk:
                info[kind+'_at_s'] = risk['elapsed_s']
                info[kind+'_x_m'],info[kind+'_y_m'],info[kind+'_yaw_rad'] = risk['center_map']
                info[kind+'_objects'] = ' | '.join(risk['hits'])
        if tracks is not None and points:
            risks = [(k,info[k+'_closest']) for k in ('static','peer') if info.get(k+'_closest')]
            stride = max(1,(len(points)+1999)//2000)
            frames = [p for i,p in enumerate(points) if i%stride==0 or i==len(points)-1
                      or points[i-1][3]!=p[3] or points[i+1][3]!=p[3]]
            tracks.setdefault(row['target'],[]).append(dict(
                name=f"{row['run']} {row['variant']} ({result['status']})",run=row['run'],
                points=[p[:2] for p in frames],frames=frames,risks=risks))
    if result.get('arrival'):
        faces = result['arrival']['faces']
        for name, face in faces.items():
            info[name+'_mm'] = face['gap_mm']
        if result.get('docking'):
            info.update(result['docking'])
    return info


def calc_note(rows):
    """表头计数口径段：按实际行汇总，避免把不完整组合或不同高度误报为固定值。"""
    from collections import Counter
    if not rows:
        return '<p>计数口径：暂无记录。</p>'
    def distinct(key):
        return sorted({escape(str(row[key])) for row in rows if row.get(key) not in (None, '')})
    models, loads, targets = distinct('model'), distinct('load_profile'), distinct('target')
    dims = sorted({
        (float(row['body_length_mm']), float(row['body_width_mm']), float(row['height_mm']))
        for row in rows
        if all(row.get(key) is not None for key in ('body_length_mm', 'body_width_mm', 'height_mm'))
    })
    def span(values):
        if not values:
            return '未记录'
        if len(values) == 1:
            return f'{values[0]:.0f} 固定'
        steps = {round(values[i + 1] - values[i], 3) for i in range(len(values) - 1)}
        if len(steps) == 1:
            return f'{values[0]:.0f}–{values[-1]:.0f} 步长 {steps.pop():.0f} 共 {len(values)} 档'
        return f'{values[0]:.0f}–{values[-1]:.0f} 共 {len(values)} 档（非等步长）'
    counts = Counter(str(row.get('model', '')) for row in rows)
    per_model = sorted(set(counts.values()))
    if len(per_model) == 1:
        rows_per = f'每底盘 {per_model[0]} 行'
    else:
        rows_per = f'每底盘 {per_model[0]}–{per_model[-1]} 行（不完全等量）'
    fields = []
    if models:
        fields.append(f'{len(models)} 底盘（{"、".join(models)}）')
    if loads:
        fields.append(f'{len(loads)} 载荷（{"、".join(loads)}）')
    if dims:
        lens = sorted({d[0] for d in dims})
        wids = sorted({d[1] for d in dims})
        hts = sorted({d[2] for d in dims})
        fields.append(
            f'尺寸 {len(lens)}×{len(wids)}×{len(hts)} 档'
            f'（长 {span(lens)}；宽 {span(wids)}；高 {span(hts)}）'
        )
    if targets:
        fields.append(f'{len(targets)} 工位（{"、".join(targets)}）')
    return ('<p>计数口径：总行数 '
            f'{len(rows)}；实际分组 {" × ".join(fields) if fields else "未记录"}；{rows_per}。'
            '上列各状态数 = results.csv 中 status 列逐行归类计数（每行恰好归入一类，合计 = 总行数）。'
            '预检拒绝 = 装配期静态预检未过（失败分布见表后），仅离线候选 = 通过二维预筛但未实车闭环。</p>')


def report(root):
    from evaluation.comparison import comparison
    source = read_json(root/'screen.json') if (root/'screen.json').exists() else roster(root)
    tracks = {}
    rows = [summarize(root,row,tracks) for row in source]
    from evaluation.selection import classify, LABELS
    for row in rows:
        block = row.get('blocked')
        if block:
            row.update(block_kind=block.get('kind'),block_phase=block.get('phase'),
                       block_ns=block.get('stamp_ns'),block_hits=' | '.join(map(str,block.get('hits',[]))))
            if block.get('center_map'):
                row['block_x_m'],row['block_y_m']=block['center_map'][:2]
        code = classify(row)
        row.update(failure_code=code,failure_label=LABELS.get(code,''))
    keys = list(dict.fromkeys(k for row in rows for k in row))
    stream = StringIO()
    writer = csv.DictWriter(stream, keys)
    writer.writeheader()
    writer.writerows(rows)
    write_text(root/'results.csv', stream.getvalue())
    def cell(value):
        return escape(str(round(value, 4) if isinstance(value, float) else value if value is not None else ''))
    html = ['<!doctype html><meta charset="utf-8"><title>MRP</title>',
            '<style>body{font:14px system-ui;margin:2em}table{border-collapse:collapse}th,td{padding:.6em;border:1px solid #ddd;white-space:nowrap}th{background:#153754;color:white;position:sticky;top:0}.passed{background:#ddf6ea}.failed,.invalid{background:#ffe1dc}.rejected{background:#fff2cd}</style>',
            '<h1>MRP 车型与工位测试</h1>', '<p>' + ' · '.join(
                f'{label} {sum(r["status"] == key for r in rows)}' for key, label in
                [('passed','通过'),('failed','失败'),('invalid','证据无效'),('rejected','预检拒绝'),
                 ('incomplete','未完成'),('pending','未开始'),('screened','仅离线候选')]) + '</p>',
            calc_note(rows),
            comparison(root,rows,tracks),
            '<table><tr>'+''.join('<th>'+cell(k)+'</th>' for k in keys)+'</tr>']
    for row in rows:
        html.append('<tr class="'+cell(row['status'])+'">'+''.join('<td>'+cell(row.get(k))+'</td>' for k in keys)+'</tr>')
    write_text(root/'results.html', ''.join(html)+'</table>')
    from evaluation.recommendation import generate
    generate(root,rows,read_json(root/'selection.json'))
    return rows


def wait_for(root, file, seconds):
    end = time.monotonic()+seconds
    while not file.exists():
        require(not (root/'halt.json').exists(), 'batch stopped, inspect halt.json')
        if file.name=='io.sock' and (root/'paused').exists():
            try:
                if abs(time.time()-(root/'paused').stat().st_mtime)<4:
                    end = time.monotonic()+seconds
            except FileNotFoundError:
                pass
        require(time.monotonic() < end, f'timeout waiting for {file}')
        time.sleep(.2)


def series(root):
    """Reuse a launch only for adjacent runs differing solely in target metadata."""
    groups = []
    previous = None
    for row in roster(root):
        if 'rejected' in row or completed(root/row['run'],row):
            continue
        folder = root/row['run']
        manifest = verify_run(folder,verify_assets=False)
        settings = read_json(folder/CASE_NAME)
        for key in ('comparison','goal_center_map'):
            settings.pop(key,None)
        key = (settings,manifest['inputs_sha256'],manifest['nav2_sha256'],manifest['tree_sha256'])
        if key != previous:
            groups.append([])
        groups[-1].append(row)
        previous = key
    return groups


def confirm_trial(root,row,launch_code=0):
    from evaluation.verify import evaluate
    folder = root/row['run']
    wait_for(root,folder/'isaac_result.json',30)
    result = evaluate(folder)
    write_json(folder/'evaluation.json',result)
    isolated = result.get('isolated_failure')
    require((isolated and launch_code in (0,1)) or
            (launch_code == 0 and result.get('arrival') and result['status'] in ('passed','failed')),
            f'run {folder.name} failed to complete safely, inspect evidence')
    write_json(folder/'evaluated.json',completion(folder,row))
    return isolated


def drive_series(root,rviz,observer=None):
    groups = series(root)
    require(groups,'no pending eligible targets')
    for group in groups:
        folder = root/group[0]['run']
        if observer:
            observer.show(folder)
        wait_for(root,folder/'io.sock',300)
        require(not (root/'halt.json').exists(),'batch stopped')
        started = time.monotonic()
        code = subprocess.run(['ros2','launch','mrp_bringup','single_course.launch.py',
                               'run:='+str(folder),'rviz:='+rviz,'series_end:='+group[-1]['run']]).returncode
        write_json(folder/'series.json',dict(runs=[r['run'] for r in group],launch_returncode=code,
                                            elapsed_wall_s=time.monotonic()-started))
        require(code==0 and all(completed(root/r['run'],r) for r in group),
                'series did not complete safely, inspect trial evidence')


def drive_batch(root, rviz):
    rows = roster(root)
    for row in rows:
        folder = next_trial(root, [row])
        if not folder:
            continue
        wait_for(root, folder/'io.sock', 300)
        require(not (root/'halt.json').exists(), 'batch stopped')
        code = subprocess.run(['ros2','launch','mrp_bringup','single_course.launch.py',
                               'run:='+str(folder), 'rviz:='+rviz]).returncode
        confirm_trial(root,row,code)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('action', choices=('prepare','screen','ros','report','retry','retry-failed'))
    cli.add_argument('--new-root', type=Path)
    cli.add_argument('--runs',nargs='+',help='failed run IDs to retry')
    cli.add_argument('--root', type=Path, required=True)
    cli.add_argument('--config', type=Path)
    cli.add_argument('--rviz', choices=('true','false'), default='true')
    cli.add_argument('--cold-start',action='store_true',help='restart Nav2 per goal for comparison')
    args = cli.parse_args()
    if args.runs and args.action!='retry-failed':
        cli.error('--runs requires retry-failed')
    root = args.root.resolve()
    if args.action in ('prepare','screen'):
        if not args.config:
            cli.error('prepare requires --config')
        prepare_batch(args.config.resolve(), root, screen=args.action=='screen')
    elif args.action in ('retry','retry-failed'):
        if not args.new_root:
            cli.error('retry requires --new-root')
        destination = args.new_root.resolve()
        retry(root, destination,failed_only=args.action=='retry-failed',selected=args.runs)
        root = destination
    elif args.action == 'ros':
        with (root/'runner.lock').open('x'):
            try:
                (drive_batch if args.cold_start else drive_series)(root, args.rviz)
            except (Exception, KeyboardInterrupt) as exc:
                write_json(root/'halt.json', dict(reason=str(exc) or 'interrupted'))
                raise
            finally:
                report(root)
    else:
        report(root)
    print(root/'results.html')


if __name__ == '__main__':
    main()
