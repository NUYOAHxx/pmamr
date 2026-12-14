"""Independent size × station trials. Shared directory coordinates Kit and the ROS container."""
import argparse
from copy import deepcopy
import csv
from html import escape
from io import StringIO
import json
from math import hypot
from pathlib import Path
import re
from shutil import copyfile
import subprocess
import time

from vehicle_core.course import (CASE_NAME, PARAMS_NAME, TREE_NAME, digest, freeze, load_case,
                                 read_json, require, verify_run, write_json, write_text)
from vehicle_core.model import load_model
from vehicle_core.workbench import dimensions, sized_vehicle, target_center
from vehicle_core.experiments import choices
from vehicle_core.screening import Corridor
from vehicle_core.nav_config import navigation_selection


def entries(rows):
    require(isinstance(rows, list) and rows, 'empty comparison list')
    ids = [row['id'] for row in rows]
    require(all(isinstance(key, str) and re.fullmatch('[A-Za-z0-9_][A-Za-z0-9_-]*', key) for key in ids)
            and len(set(ids)) == len(ids), 'use unique alphanumeric ids')
    return rows


def append_entry(config, key, entry):
    if config.exists():
        data = read_json(config)
        require(set(data) >= {'course','targets'} and ('variants' in data or 'scan' in data)
                and config.name != 'batch.json',
                'choose an editable comparison JSON')
        data.setdefault('variants', [])
    else:
        require(config.suffix == '.json' and config.name not in ('warehouse.json','batch.json'),
                'choose a new comparison JSON, e.g. compare.json')
        data = dict(course='warehouse.json', variants=[], targets=[])
    if key == 'variants':
        sized_vehicle(entry['vehicle'], entry['dimensions_mm'], entry['linked'])
        require(not ('load' in entry['vehicle'] and 'loads' in data),
                'append an empty vehicle when using a load matrix')
        entry['id'] = 'v'+str(len(data[key])+1)
    else:
        require(key == 'targets', 'unknown list')
        target_center(None, entry)
    data[key].append(entry)
    entries(data[key])
    write_json(config, data)
    return f"Saved {entry['id']} to {config.name}"


def new_directory(root, count):
    socket = root/f'r{count:05d}'/'io.sock'
    require(len(str(socket).encode()) < 100, 'shorten batch directory path for Unix socket')
    root.mkdir(mode=0o700)


def prepare_batch(config, root, screen=False):
    data = read_json(config)
    source = (config.parent/data['course']).resolve()
    common = read_json(source)
    require('fleet' not in common and not root.exists(), 'use a common single course and a new batch directory')
    targets = entries(data['targets'])
    variants = choices(data, entries)
    repeats = data.get('repeats', 1)
    require(type(repeats) is int and repeats > 0, 'positive repeats required')
    rows = []
    if screen:
        root.mkdir(mode=0o700)
    else:
        new_directory(root, len(variants)*len(targets)*repeats)
    grids, hashes, assessments = {}, {}, {}
    field = None
    for variant in variants:
        require(set(variant) <= {'id','vehicle','dimensions_mm','linked','navigation','_profile'}, 'unknown variant field')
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
                                     target=target['id'],repeat=repeat,rejected=str(exc)))
            continue
        nav = navigation_selection(variant if 'navigation' in variant else common, model)
        for target in targets:
            center = target_center(model, target)
            if 'station_map' in target:
                require(target['machine_root'] in common['coverage'].get('machine_roots', []),
                        'station machine_root must be a reviewed machine')
            for repeat in range(1, repeats+1):
                folder = root/f'r{len(rows)+1:05d}'
                settings = deepcopy(common)
                settings.update(vehicle=deepcopy(selection), goal_center_map=center,
                                comparison=dict(variant=variant['id'], target=target, repeat=repeat))
                settings['navigation'] = nav
                row = dict(run=folder.name, variant=variant['id'], model=model.name, target=target['id'],
                           load_profile=variant.get('_profile',str(model.payload) if model.payload else 'empty'),
                           repeat=repeat, loaded=bool(model.payload), **nav, **dimensions(model))
                settings['comparison']['load_profile'] = row['load_profile']
                try:
                    case = load_case(source, settings, grids=grids)
                    if field is None:
                        field = Corridor(case.grid)
                    require(case.grid is field.grid, 'comparison map changed')
                    key = (model.envelope, model.center_x, model.center_y, case.goal)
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
                rows.append(row)
    require(all(digest(path)==value for path,value in hashes.items()), 'inputs changed during preparation')
    write_json(root/('screen.json' if screen else 'batch.json'), rows)
    report(root)
    return rows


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


def retry(root, destination):
    require((root/'halt.json').is_file(), 'retry only a halted batch')
    pending = [row for row in roster(root) if 'rejected' not in row and not completed(root/row['run'], row)]
    require(pending and not destination.exists(), 'need unfinished trials and a new destination')
    new_directory(destination, len(pending))
    rows = []
    for index, row in enumerate(pending, 1):
        folder = destination/f'r{index:05d}'
        folder.mkdir(mode=0o700)
        for name in (CASE_NAME, PARAMS_NAME, TREE_NAME, 'manifest.json'):
            copyfile(root/row['run']/name, folder/name)
        verify_run(folder)
        rows.append(dict(row, run=folder.name, previous_run=row['run']))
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
    from vehicle_core.model import raw_pose
    model = load_model(case['vehicle'])
    from vehicle_core.model import Pose
    transform = Pose(*case['map_from_world'])
    previous = None
    length = rotation = 0.
    direction = turn = flips = switches = 0
    start = end = None
    from vehicle_core.model import wrap
    with (folder/'raw_gt.jsonl').open() as stream:
        for line in stream:
            sample = json.loads(line)
            if sample['phase'] not in ('nav','nav_stop','fine','settle'):
                continue
            if start is None:
                start = sample['stamp_ns']
            end = sample['stamp_ns']
            pose = model.center(raw_pose(sample))
            if points is not None:
                mapped = transform.compose(pose)
                points.append((mapped.x,mapped.y))
            if previous:
                length += hypot(pose.x-previous.x, pose.y-previous.y)
                rotation += abs(wrap(pose.yaw-previous.yaw))
            previous = pose
            vx, _, w = sample['drive_vxyw']
            if abs(w) > .02:
                sign = 1 if w > 0 else -1
                flips += int(sign*turn < 0)
                turn = sign
            if abs(vx) > .005:
                sign = 1 if vx > 0 else -1
                switches += int(sign*direction < 0)
                direction = sign
    trial = read_json(folder/'ros_trial.json')
    return dict(sim_s=(end-start)/1e9, path_m=length, rotation_rad=rotation, yaw_reversals=flips,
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
        comparison = case.get('comparison')
        if comparison:
            model = load_model(case['vehicle'])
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
    if not info['blocked'] and (folder/'isaac_result.json').is_file():
        info['blocked'] = read_json(folder/'isaac_result.json').get('blocked')
    if result.get('arrival'):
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
            tracks.setdefault(row['target'],[]).append(dict(
                name=f"{row['run']} {row['variant']} ({result['status']})",run=row['run'],
                points=points[::stride]+[points[-1]],risks=risks))
        faces = result['arrival']['faces']
        for name, face in faces.items():
            info[name+'_mm'] = face['gap_mm']
        if result.get('docking'):
            info.update(result['docking'])
    return info


def report(root):
    from evaluation.comparison import comparison
    source = read_json(root/'screen.json') if (root/'screen.json').exists() else roster(root)
    tracks = {}
    rows = [summarize(root,row,tracks) for row in source]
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
            comparison(root,rows,tracks),
            '<table><tr>'+''.join('<th>'+cell(k)+'</th>' for k in keys)+'</tr>']
    for row in rows:
        html.append('<tr class="'+cell(row['status'])+'">'+''.join('<td>'+cell(row.get(k))+'</td>' for k in keys)+'</tr>')
    write_text(root/'results.html', ''.join(html)+'</table>')
    return rows


def wait_for(root, file, seconds):
    end = time.monotonic()+seconds
    while not file.exists():
        require(not (root/'halt.json').exists(), 'batch stopped, inspect halt.json')
        require(time.monotonic() < end, f'timeout waiting for {file}')
        time.sleep(.2)


def drive_batch(root, rviz):
    from evaluation.verify import evaluate
    rows = roster(root)
    for row in rows:
        folder = next_trial(root, [row])
        if not folder:
            continue
        wait_for(root, folder/'io.sock', 300)
        require(not (root/'halt.json').exists(), 'batch stopped')
        code = subprocess.run(['ros2','launch','mrp_bringup','single_course.launch.py',
                               'run:='+str(folder), 'rviz:='+rviz]).returncode
        wait_for(root, folder/'isaac_result.json', 30)
        result = evaluate(folder)
        write_json(folder/'evaluation.json', result)
        require(code == 0 and result.get('arrival') and result['status'] in ('passed','failed'),
                f'run {folder.name} failed to complete safely, inspect evidence')
        write_json(folder/'evaluated.json', completion(folder, row))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('action', choices=('prepare','screen','ros','report','retry'))
    cli.add_argument('--new-root', type=Path)
    cli.add_argument('--root', type=Path, required=True)
    cli.add_argument('--config', type=Path)
    cli.add_argument('--rviz', choices=('true','false'), default='false')
    args = cli.parse_args()
    root = args.root.resolve()
    if args.action in ('prepare','screen'):
        if not args.config:
            cli.error('prepare requires --config')
        prepare_batch(args.config.resolve(), root, screen=args.action=='screen')
    elif args.action == 'retry':
        if not args.new_root:
            cli.error('retry requires --new-root')
        destination = args.new_root.resolve()
        retry(root, destination)
        root = destination
    elif args.action == 'ros':
        with (root/'runner.lock').open('x'):
            try:
                drive_batch(root, args.rviz)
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
