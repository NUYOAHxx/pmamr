"""Freeze the eight marked site stops, run independent goals or real tours, and audit them.

Only the planner/controller presets exposed for stations are enumerated. A tour stops
on the first failure. In reset mode each station starts afresh at the same home pose.
The independent result table is never backfilled with a partial tour or a retry.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
from hashlib import sha256
import json
import math
from pathlib import Path
from queue import Empty, Queue
from tempfile import TemporaryDirectory
import time

from tools.planar_matrix import result
from vehicle_core.model import MODELS, Pose, wrap
from vehicle_core.nav_config import station_strategies
from .planar import Trial, advance_route, project_leg
from .planar_evidence import project_verdict, verify_fleet_readback
from .point_matrix import BatchCapacity, run
from .projects import Draft, Projects, SITE
from .rehearsal import compile_project
from .site_stations import site_stations

STATIONS = ('A1', 'A2', 'A3', 'B1', 'B3', 'C1', 'C2', 'C3')


def options():
    for name, model in MODELS.items():
        for s in station_strategies(model):
            yield f"{name}-{s['planner']}-{s['controller']}", name, s


def freeze(store, search=site_stations):
    base = store.template(next(iter(store.sources)))['draft']
    positions = {}
    for name, model in MODELS.items():
        preset = next(s for s in station_strategies(model) if s['default'])
        draft = Draft.model_validate(dict(base.model_dump(), model=name, planner=preset['planner'],
            controller=preset['controller'], nav_tuning=preset['nav_tuning'], precision_stop=True))
        rows = search(store, draft)['rows']
        if len(rows) != 8 or any(r['status'] != 'ok' for r in rows):
            raise ValueError(f'{name}: 八个标注区尚未全部通过静态进退检查')
        positions[name] = [dict(id=r['id'], goal_center_map=r['center'], gap_mm=150) for r in rows]
    return positions


def prepare(store, positions, name, preset, mode, *, precision_stop=True):
    if mode not in ('reset', 'fwd', 'rev'):
        raise ValueError('未知的工位试验顺序')
    base = store.template(next(iter(store.sources)))['draft']
    stops = positions[name][::-1] if mode == 'rev' else positions[name]
    names = [s['id'] for s in stops]
    if names != (list(reversed(STATIONS)) if mode == 'rev' else list(STATIONS)):
        raise ValueError('八个工位必须按标注顺序编号')
    draft = Draft.model_validate(dict(base.model_dump(), model=name, planner=preset['planner'],
        controller=preset['controller'], precision_stop=precision_stop, single_goal=False, stops=stops,
        route=None if mode == 'reset' else dict(ids=names),
        nav_tuning={k:v for k,v in preset['nav_tuning'].items() if k != 'local_resolution_m'}))
    view, data, model = compile_project(store, draft)
    if any(c['status'] == 'error' for c in view['preflight']) or len(data['stops']) != 8:
        raise ValueError(str(view['preflight']))
    return draft, view['key'], data, model


def stage(reason):
    if not reason:
        return ''
    for token, label in [('heartbeat', '心跳'), ('No project trace', '缺轨迹'),
                         ('退站前', '退站前规划'), ('下一段', '退站前规划'), ('departure', '退站'),
                         ('退站', '退站'), ('近点', '接管'), ('clearance', '净距'), ('净距', '净距'),
                         ('compute_path', '规划'), ('follow_path', '跟踪'), ('precision', '精停'),
                         ('tolerance', '导航验收'), ('timeout', '超时')]:
        if token in reason:
            return label
    return '其他'


def pose_error(model, pose, target):
    """Evaluate against the original body centre, even when a route has an entry gate."""
    if not pose:
        return None, None
    center = model.center(Pose(*pose))
    return (1000*math.hypot(center.x-target[0], center.y-target[1]),
            abs(math.degrees(wrap(center.yaw-target[2]))))


def inspect(path, record, packet, model):
    nav = packet['settings']['navigation']
    if type(record.get('exit_code')) is not int:
        raise ValueError(f'{path.name}: 缺少进程退出码')
    row = result(path, record['exit_code'], 'project', nav['planner'], nav['controller'],
                 packet['settings']['nav_tuning'], model=model.name,
                 precision=bool(packet['settings'].get('precision_stop', True)))
    trace = json.loads(path.read_text())
    if (bool(row['passed']) != record['passed'] or trace.get('model') != model.name or
            trace.get('scene') != 'project' or trace.get('planner') != nav['planner'] or
            trace.get('controller') != nav['controller']):
        raise ValueError(f'{path.name}: 复核与原判定不同')
    project_verdict(row, trace, packet)
    audit = trace.get('navigation_readback') or {}
    if audit.get('status') == 'matched':
        frame = next(value for key, value in audit['observed'].items() if key.endswith('robot_base_frame'))
        verify_fleet_readback(dict(trace, namespace=frame.split('/')[0]), packet, model)
    elif row['passed']:
        raise ValueError(f'{path.name}: 缺少匹配读回')
    fine = trace.get('precision') or {}
    near = trace.get('near_handoff') or {}
    last = (trace.get('samples') or [None])[-1]
    pose = fine.get('final_base')
    kind = '精停末帧' if pose else '未测量'
    if not pose and last and trace.get('plan') and not (
            ((trace.get('direction_audit') or {}).get('violation') or {}).get('stage') == 'plan'):
        pose = last[1:4]
        kind = '导航末帧'
    distance, angle = pose_error(model, pose, packet['target'])
    errors = ' | '.join(row['failures'])
    phase = stage(errors)
    if phase == '规划' and fine.get('passed') and packet.get('depart'):
        phase = '退站前规划'
    if fine and not fine.get('passed') and phase not in ('心跳', '净距'):
        phase = '精停'
    read = audit.get('observed', {})
    guard = trace.get('navigation_guard') or {}
    return trace, dict(outcome='通过' if row['platform_passed'] else '失败', stage=phase,
        failure=errors or row['acceptance'].get('reason', ''), task_passed=row['passed'],
        platform_passed=row['platform_passed'],
        pose_source=kind, center_mm=distance, yaw_deg=angle,
        nav2=bool(trace.get('nav2_action_succeeded')), navigation_passed=bool(trace.get('navigation_passed')),
        handoff=bool(near.get('passed')), handoff_mm=1000*near['distance_m'] if near.get('passed') else None,
        handoff_reason=near.get('reason', ''), precision=bool(fine), corrected=fine.get('corrected'),
        precision_passed=fine.get('passed'), hold_s=fine.get('hold_s'), preplan=bool(trace.get('used_preplan')),
        departed=(trace.get('departure') or {}).get('passed'), readback=audit.get('status'),
        planner_plugin=read.get('planner_server.GridBased.plugin'),
        controller_plugin=read.get('controller_server.FollowPath.plugin'),
        guard_limited=guard.get('limited'), max_gap_ms=(trace.get('longest_step') or {}).get('gap_ms'),
        elapsed_s=trace.get('elapsed_s'), trace=path.parent.name+'/'+path.name, exit_code=record['exit_code'],
        sha256=sha256(path.read_bytes()).hexdigest())


def execute(folder, draft, key, data, domain, capacity):
    """Write the draft once and a durable verdict immediately after each action."""
    label = '-'.join([draft.model, draft.planner, draft.controller])
    with (folder/f'{label}-draft.json').open('x') as out:
        out.write(draft.model_dump_json())
    for i, (name, _) in enumerate(data['stops']):
        packet = project_leg(data, key, i)
        spec = Trial(model=draft.model, planner=draft.planner, controller=draft.controller,
                     scene='straight', precision=draft.precision_stop, overrides=data['settings']['nav_tuning'])
        path = folder/f'{label}-{name}.json'
        start = time.monotonic()
        try:
            row = capacity.measure(run, path, packet, spec, domain)
            if row.get('platform_passed') is True and data['continuous'] and i+1 < len(data['stops']):
                advance_route(data, packet, json.loads(path.read_text()), True)
        except (ValueError, OSError, RuntimeError, KeyError, TypeError) as exc:
            row = dict(passed=False, failures=[str(exc)], exception=type(exc).__name__)
        row.update(key=key, domain=domain, test=label, name=name, wall=time.monotonic()-start)
        with path.with_suffix('.result').open('x') as out:
            json.dump(row, out, ensure_ascii=False, allow_nan=False)
        ok = row.get('platform_passed') is True
        reason = row['failures'] or (row.get('acceptance') or {}).get('reason', '')
        print(domain, label, name, ok, str(reason)[:120], flush=True)
        if data['continuous'] and not ok:
            break


def audit(folder, draft, key, data, model):
    """Never score missing records, a different snapshot, or an unverifiable success."""
    label = '-'.join([draft.model, draft.planner, draft.controller])
    stored = folder/f'{label}-draft.json'
    if Draft.model_validate_json(stored.read_text()) != draft:
        raise ValueError(f'{stored.name}: 工位、车型或预设不符')
    stopped = None
    for index, (station, target) in enumerate(data['stops']):
        packet = project_leg(data, key, index)
        path = folder/f'{label}-{station}.json'
        record_file = path.with_suffix('.result')
        row = dict(model=model.name, planner=draft.planner, controller=draft.controller,
                   visit=index+1, station=station, target_x=target[0], target_y=target[1],
                   target_deg=math.degrees(target[2]), key=key)
        if stopped:
            if record_file.exists() or path.exists():
                raise ValueError(f'{path.name}: 失败后出现不连续轨迹')
            yield row | dict(outcome='未执行', stage='前序失败', failure=f'{stopped} 后中止')
            continue
        record = json.loads(record_file.read_text())
        if (record['key'] != key or record['test'] != label or record['name'] != station
                or type(record['passed']) is not bool):
            raise ValueError(f'{path.name}: 判定记录与任务不符')
        if record.get('exception') or not path.exists():
            if record['passed']:
                raise ValueError(f'{path.name}: 通过记录缺少轨迹')
            failure = ' | '.join(record.get('failures') or ['缺少轨迹'])
            details = dict(outcome='失败', stage=stage(failure) if 'heartbeat' in failure else '缺轨迹',
                           failure=failure, pose_source='未测量', exit_code=record.get('exit_code'),
                           trace=path.parent.name+'/'+path.with_suffix('.log').name)
        else:
            trace, details = inspect(path, record, packet, model)
            if 'acceptance' in record and record.get('platform_passed') is not details['platform_passed']:
                raise ValueError(f'{path.name}: 平台复核与记录不符')
            if data['continuous'] and details['platform_passed'] and index+1 < len(data['stops']):
                advance_route(data, packet, trace, True)
        if data['continuous'] and not details.get('platform_passed'):
            stopped = station
        yield row | details


def tasks(modes, pair=None):
    """An explicit station preset can be replayed even when it isn't the default."""
    for mode in modes:
        for label, model, preset in options():
            selected = label == pair if pair else (mode == 'reset' or preset['default'])
            if selected:
                yield ('matrix' if mode == 'reset' else f'{model}-{mode}'), model, preset, mode


def export(rows, path):
    fields = list(dict.fromkeys(k for row in rows for k in row))
    with path.open('x', encoding='utf-8-sig', newline='') as out:
        writer = csv.DictWriter(out, fields, lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def frozen_tour(store, manifest, key):
    """Rebuild a specific free-station tour, without applying today's preset."""
    data = manifest[key]
    if set(data) != {'model', 'planner', 'controller', 'nav_tuning', 'route', 'stops'}:
        raise ValueError('冻结任务字段不符')
    base = store.template(next(iter(store.sources)))['draft']
    draft = Draft.model_validate(dict(base.model_dump(), **data, precision_stop=True, single_goal=False))
    if (not draft.route or draft.keepouts or draft.route.cycles != 1 or draft.route.return_home
            or draft.route.ids not in (list(STATIONS), list(reversed(STATIONS)))):
        raise ValueError('仅允许现场原通道、原八站正序或逆序')
    view, packet, model = compile_project(store, draft)
    if (view['key'] != key or any(row['status'] == 'error' for row in view['preflight'])
            or packet['settings']['clearance_m']['static'] != .1):
        raise ValueError('冻结项目键、地图或净距不符，禁止替换旧试验')
    return draft, key, packet, model


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('out', type=Path)
    cli.add_argument('--mode', nargs='+', choices=['reset','fwd','rev'], default=['reset','fwd','rev'])
    cli.add_argument('--pair', choices=[label for label, *_ in options()],
                     help='Replay just this registered station preset in the requested modes')
    cli.add_argument('--center-bends', action='store_true',
                     help='Explicit holonomic bend experiment, frozen tours only. Produces a new project key.')
    cli.add_argument('--positions', type=Path, help='Use a frozen survey instead of searching again')
    cli.add_argument('--domain', type=int, default=71)
    cli.add_argument('--precision', choices=['on', 'off'], default='on',
                     help='station contract, on uses 0.01 mm/0.01 degree and off uses platform continuous 1 mm/1 degree')
    cli.add_argument('--jobs', type=int, choices=range(1, 9), default=2)
    cli.add_argument('--audit', type=Path, help='Read-only replay of evidence into a new CSV')
    cli.add_argument('--frozen', type=Path, help='Use a site30 frozen.json tour by its full key')
    cli.add_argument('--key', help='Frozen project hash. Do not mix with preset selectors')
    args = cli.parse_args()
    domains = list(range(args.domain, args.domain+args.jobs))
    if len(set(args.mode)) != len(args.mode) or any(d in (87,98) or not 1 <= d <= 101 for d in domains):
        cli.error('Choose unique modes and unused ROS domains 1–101 except 87/98')
    if args.center_bends and not args.frozen:
        cli.error('--center-bends requires a frozen tour')
    manifest = args.out/'positions.json'
    with TemporaryDirectory() as tmp:
        store = Projects(Path(tmp), Path(tmp)/'runs', [SITE])
        if args.frozen or args.key:
            if not (args.frozen and args.key) or args.pair or args.positions or args.mode != ['reset','fwd','rev']:
                cli.error('Use --frozen FILE --key KEY without --mode, --positions or --pair')
            data = json.loads(args.frozen.read_text(encoding='utf-8'))
            prepared = frozen_tour(store, data, args.key)
            if args.center_bends:
                from .rehearsal import project_key
                draft, _, packet, model = prepared
                if not model.holonomic or (draft.controller, draft.planner) not in (
                        ('dwb', 'navfn'), ('dwb', 'smac'), ('graceful', 'navfn'), ('graceful', 'smac2d')):
                    cli.error('unsupported bend experiment combination')
                packet['center_bends'] = 'trial-v1'
                prepared = draft, project_key(packet), packet, model
            if args.audit:
                export(list(audit(args.out, *prepared)), args.audit)
            else:
                args.out.mkdir(parents=True, exist_ok=False)
                execute(args.out, *prepared[:3], args.domain, BatchCapacity(1))
            return
        if args.audit:
            positions = json.loads(manifest.read_text())
            rows = []
            for sub, model, preset, mode in tasks(args.mode, args.pair):
                prepared = prepare(store, positions, model, preset, mode,
                                    precision_stop=args.precision == 'on')
                rows.extend(dict(mode=mode, **r) for r in audit(args.out/sub, *prepared))
            export(rows, args.audit)
            return
        positions = json.loads(args.positions.read_text()) if args.positions else freeze(store)
        args.out.mkdir(parents=True, exist_ok=False)
        manifest.write_text(json.dumps(positions, ensure_ascii=False, indent=2))
        queue = Queue()
        for sub, model, preset, mode in tasks(args.mode, args.pair):
            (args.out/sub).mkdir(exist_ok=True)
            queue.put((args.out/sub, prepare(store, positions, model, preset, mode,
                                             precision_stop=args.precision == 'on')))
        capacity = BatchCapacity(args.jobs)

        def lane(domain):
            while True:
                try:
                    folder, (draft, key, data, _) = queue.get_nowait()
                except Empty:
                    return
                execute(folder, draft, key, data, domain, capacity)

        with ThreadPoolExecutor(args.jobs) as pool:
            list(pool.map(lane, domains))


if __name__ == '__main__':
    main()
