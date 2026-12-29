"""只读审计 fab_map_true 预设及 site29 节点回读。无需 ROS、项目库或历史报表。"""
import argparse
import base64
import csv
from collections import Counter
from hashlib import sha256
import io
import json
from math import radians
from pathlib import Path
from types import SimpleNamespace
import zlib

from tools import planar_handoff
from tools.planar_field import HEARTBEAT_S, PROJECT_HOLD_S
from tools.planar_matrix import runtime_evidence
from vehicle_core import course, export_nav2, nav_config as nav
from vehicle_core.model import MODELS, load_model
from .mechanics import selection
from .planar_evidence import verify_fleet_readback
from .projects import Draft
from .rehearsal import project_key
from .site_matrix import STATIONS

ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / 'docs/studio/site31'
MAPS = {'fab_map_true.yaml': '1dff79a11ebf7a3f5b02a19ec6b9aa85c3225c9c9db1257e944bc8a33faea32b',
        'fab_map_true.pgm': '53a66f522f73d0c9732a784e808e560fd5f1b3644d1c007937b8bba8145fc4c6'}
NMPC = 'mrp_terminal::NmpcController'
OMNI = 'mrp_terminal::OmniController'
DIFF = 'mrp_terminal::Controller'
FOLLOW = 'controller_server.FollowPath.'


def site_inputs():
    site = course.read_json(course.SITE)
    files = course.map_assets(site, course.SITE.parent)
    if (files != dict(map_yaml=ROOT/'maps/fab_map_true.yaml', map_pgm=ROOT/'maps/fab_map_true.pgm')
            or {p.name: course.digest(p) for p in files.values()} != MAPS
            or site['clearance_m']['static'] != .100 or nav.arrival_limits() != (1e-5, radians(.01))
            or (PROJECT_HOLD_S, HEARTBEAT_S, course.FINE_CAPTURE_M) != (.5, .25, .2)):
        raise ValueError('地图、净距、精停、心跳或捕获边界与审计基线不符')
    return site, course.load_grid(files['map_yaml'], files['map_pgm'])


def dimensions(site):
    template = load_model(site['vehicle'])
    return [v*1000 for v in (template.length, template.width, template.height)], template.forward


def draft_for(site, model, preset, mode):
    """只区分任务类型。单点统一使用现场模板航向，绝不按工位调整参数。"""
    size, speed = dimensions(site)
    point = mode.startswith('point')
    precision = {'point_on': True, 'point_off': False}.get(mode, preset['precision_stop'])
    stop = dict(id='P', gap_mm=150, goal_center_map=site['goal_center_map'])
    return Draft(name='fab_map_true', source='site', model=model.name,
                 size=size, speed=speed, start=site['start_center_map'], goal=site['goal_center_map'],
                 planner=preset['planner'], controller=preset['controller'],
                 nav_tuning=preset['nav_tuning'], precision_stop=precision, single_goal=point,
                 stops=[] if point else [stop], entry_mm=250 if mode == 'station' else None)


def snapshot(site, grid, model, choice, options):
    settings = {k: site[k] for k in ('clearance_m', 'inflation_m', 'parked') if k in site}
    settings.update(navigation=choice, nav_tuning=options, low_rtf=False)
    if choice['controller'] == 'graceful':
        settings['planar_profile'] = 'graceful-v1'
    case = SimpleNamespace(model=model, settings=settings, planning_grid=grid,
                           frame=lambda name: 'robot01/' + name)
    params = nav.nav_parameters(case)
    for scope in ('local_costmap', 'global_costmap'):
        layer = params[scope][scope]['ros__parameters']
        if (layer['resolution'], layer['footprint_padding']) != (.025, .1):
            raise ValueError('地图分辨率或静态外扩发生变化')
    return settings, params


def describe(settings, params):
    """读取最终生成的插件和检查器。不要用编辑器默认值推断启用状态。"""
    options = settings['nav_tuning']
    server = params['controller_server']['ros__parameters']
    goal, follow = server['goal_checker'], server['FollowPath']
    plugin = follow['plugin']
    official = nav.is_official_controller(plugin)
    if not official and plugin not in (NMPC, OMNI, DIFF):
        raise ValueError(f'未分类的 FollowPath 插件 {plugin}')
    three = plugin == OMNI and bool(follow.get('terminal_lateral'))
    kind = ('NMPC' if plugin == NMPC else '三轴PD' if three and follow['terminal_damping']
            else '三轴P' if three else '关闭' if official else '纵向非线性')
    return dict(planner_plugin=params['planner_server']['ros__parameters']['GridBased']['plugin'],
                follow_plugin=plugin, follow_owner='Nav2' if official else 'MRP',
                nav2_main_plugin=plugin if official else None,
                platform_main_plugin=None if official else plugin,
                cruise_plugin=follow.get('cruise_plugin'),
                axis_critic=next((c for c in follow.get('critics', []) if c.startswith('MrpAxis')), None),
                terminal=kind, three_axis=three, terminal_range_m=follow.get('terminal_range'),
                terminal_fine_switch_m=follow.get('terminal_fine_switch'),
                terminal_band_m=follow.get('terminal_band'), damping=follow.get('terminal_damping'),
                requested_xy_m=options.get('goal_xy_m', nav.ARRIVAL['goal_xy_m'][2]),
                requested_yaw_rad=options.get('goal_yaw_rad', nav.ARRIVAL['goal_yaw_rad'][2]),
                reserve_xy_m=options.get('path_xy_reserve_m', 0),
                reserve_yaw_rad=options.get('path_yaw_reserve_rad', 0),
                rpp_center_budget=bool(options.get('rpp_center_budget')),
                checker_plugin=goal['plugin'], checker_xy_m=goal['xy_goal_tolerance'],
                checker_yaw_rad=goal['yaw_goal_tolerance'], stateful=goal['stateful'],
                stop_mps=goal.get('trans_stopped_velocity'), stop_rad_s=goal.get('rot_stopped_velocity'),
                follow_xy_m=follow.get('xy_goal_tolerance'), follow_yaw_rad=follow.get('yaw_goal_tolerance'))


def inspect_preset(site, grid, model, station, point, base, yaml_paths):
    choice = {k: station[k] for k in ('planner', 'controller')}
    path = Path(model.name) / f"{choice['planner']}_{choice['controller']}.yaml"
    row = dict(model=model.name, **choice, station_default=station['default'],
               point_default=point['point_default'],
               base_present=bool(base), base_default=bool(base and base.get('default')),
               standalone_yaml=str(path) if path in yaml_paths else None,
               static_m=site['clearance_m']['static'], hold_s=PROJECT_HOLD_S, heartbeat_s=HEARTBEAT_S)
    detail = {}
    for mode in ('station', 'reset', 'point', 'point_on', 'point_off', 'base', 'bare'):
        if mode in ('base', 'bare'):
            # strategy_catalog 缺项时仅导出器会用空调参，不能虚构一个基础预设。
            options = base.get('nav_tuning', {}) if mode == 'base' and base else {}
            options = {k:v for k,v in options.items() if k != 'local_resolution_m'}
            draft = None
        else:
            draft = draft_for(site, model, point if mode.startswith('point') else station, mode)
            options = draft.planar_options(model, resolution=grid.resolution)
        settings, params = snapshot(site, grid, model, choice, options)
        values = describe(settings, params)
        if mode == 'base' and path in yaml_paths and nav.parameter_yaml(params) != yaml_paths[path]:
            raise ValueError(f'{path} 与基础目录或空调参回退不一致')
        if mode == 'reset':
            reset = draft, settings, nav.navigation_identity(model, params, 'robot01')
        if mode == 'base' and not base:
            row.update({'base_'+k:None for k in values})
            continue
        if draft:
            xy, yaw = nav.arrival_limits(draft.arrival_profile())
            values.update(precision=draft.precision_stop, final_xy_m=xy, final_yaw_rad=yaw)
            # 只表示自由点、无特殊入口时是否有资格继续做运行时探测。
            values['near_eligible'] = bool(draft.precision_stop and not draft.arrival_profile()
                and planar_handoff.eligible(mode == 'station', None, draft.controller, options))
        follow = params['controller_server']['ros__parameters']['FollowPath']
        detail[mode] = dict(tuning=options, goal_checker=params['controller_server']['ros__parameters']['goal_checker'],
                            nav2_main_plugin=values['nav2_main_plugin'],
                            platform_main_plugin=values['platform_main_plugin'],
                            cruise_plugin=values['cruise_plugin'], axis_critic=values['axis_critic'],
                            terminal_parameters={k:v for k,v in follow.items() if k.startswith('terminal_')})
        if mode in ('point_on', 'point_off', 'bare'):
            values = {k:v for k,v in values.items() if k in (
                'checker_xy_m', 'checker_yaw_rad', 'terminal', 'near_eligible')}
        elif mode == 'reset':
            values = {k:v for k,v in values.items() if k in (
                'requested_xy_m', 'requested_yaw_rad', 'reserve_xy_m', 'reserve_yaw_rad',
                'checker_xy_m', 'checker_yaw_rad', 'near_eligible')}
        row.update({mode+'_'+k:v for k,v in values.items()})
    # 独立的 RPP 试验值，绝不改动本行任一默认预设。
    if choice['controller'] == 'rpp':
        trial = describe(*snapshot(site, grid, model, choice, nav.NATIVE_RPP_TURN))
        row.update(optional_rpp_turn_xy_m=trial['checker_xy_m'],
                   optional_rpp_turn_yaw_rad=trial['checker_yaw_rad'])
    else:
        row.update(optional_rpp_turn_xy_m=None, optional_rpp_turn_yaw_rad=None)
    return row, detail, reset


def readback(trace, packet, model):
    """按生成键重建节点指纹，同时拒绝伪造的 matched 状态和额外的末段参数。"""
    settings = packet['settings']
    if (trace.get('model') != model.name or trace.get('scene') != 'project'
            or any(trace.get(k) != v for k,v in settings['navigation'].items())
            or trace.get('project_key') != packet['key'] or trace.get('destination') != packet['target']
            or trace.get('station') is not False or trace.get('entry') or trace.get('arrival_profile')
            or trace.get('arrival_contract') != 'independent-v1' or trace.get('static_clearance_m') != .1
            or trace.get('navigation_identity') != packet['navigation_identity']):
        raise ValueError('轨迹与 fab_map_true 逐站复位任务不一致')
    audit = trace['navigation_readback']
    seen = audit['observed']
    namespace = seen['global_costmap/global_costmap.robot_base_frame'].split('/')[0]
    verify_fleet_readback(dict(trace, namespace=namespace), packet, model)
    terminal = {k[len(FOLLOW):]:v for k,v in seen.items() if k.startswith(FOLLOW+'terminal_')}
    # NmpcController 调用基类 configure，横移时额外声明该参数，求解器不读它。
    expected = packet['terminal_parameters']
    if seen[FOLLOW+'plugin'] == NMPC and expected.get('terminal_lateral'):
        expected = dict(expected, terminal_damping=0.)
    if terminal != expected:
        raise ValueError('末段参数回读不一致')
    evidence = runtime_evidence(trace, False)  # 只核对插件和舵轮模式，不在这里判定运动通过。
    if not evidence['plugins_matched']:
        raise ValueError('规划器或控制器插件不匹配')
    observed = dict(planner_plugin=seen['planner_server.GridBased.plugin'],
                    follow_plugin=seen[FOLLOW+'plugin'], cruise_plugin=seen.get(FOLLOW+'cruise_plugin'),
                    checker=trace['checker'], terminal_parameters=terminal,
                    follow_xy_m=seen.get(FOLLOW+'xy_goal_tolerance'),
                    follow_yaw_rad=seen.get(FOLLOW+'yaw_goal_tolerance'),
                    axis_critic=next((c for c in seen.get(FOLLOW+'critics', []) if c.startswith('MrpAxis')), None))
    return observed, evidence.get('steering_modes', {})


def audit_matrix(folder, reset, model, grid_data, terminal):
    draft, settings, identity = reset
    label = '-'.join((draft.model, draft.planner, draft.controller))
    source = folder / f'{label}-draft.json'
    saved = Draft.model_validate_json(source.read_bytes())
    if (saved != draft.model_copy(update=dict(stops=saved.stops, name=saved.name, source=saved.source))
            or tuple(s.id for s in saved.stops) != STATIONS
            or any(s.goal_center_map is None or s.station_map is not None for s in saved.stops)):
        raise ValueError(f'{label} 的逐站复位草稿不匹配')
    # 重建 compile_project 的逐站复位快照，将实际目标、地图字节和检查器绑定到同一 key。
    spec = selection(model.name, saved.size, saved.speed, saved.structure, motion=saved.motion)
    payload = dict(grid_data, navigation_identity=identity, station_flags=[False]*len(STATIONS),
                   disturbance=None, vehicle=spec, settings=settings, start=saved.start,
                   stops=[(s.id, s.goal_center_map) for s in saved.stops], entries=[],
                   continuous=False, precision_stop=True)
    key = project_key(payload)
    counts, missing, hashes = Counter(), [], {}
    observed = None
    for stop in saved.stops:
        path = folder / f'{label}-{stop.id}.json'
        record = json.loads(path.with_suffix('.result').read_bytes())
        if ((record['test'], record['name'], record['key']) != (label, stop.id, key)
                or type(record['passed']) is not bool):
            raise ValueError(f'{path.name} 判定文件与冻结任务不符')
        if not path.exists():
            if record['passed']:
                raise ValueError(f'{path.name} 通过记录缺少回读')
            missing.append(stop.id)
            continue
        data = path.read_bytes()
        trace = json.loads(data)
        packet = dict(payload, key=key, target=list(stop.goal_center_map), terminal_parameters=terminal)
        current, modes = readback(trace, packet, model)
        if observed is not None and current != observed:
            raise ValueError(f'{path.name} 同一预设出现不同回读')
        observed = current
        counts.update(modes)
        counts['near'] += int((trace.get('near_handoff') or {}).get('passed') is True)
        counts['native_target'] += int(trace.get('native_target_passed') is True)
        counts['platform_precision'] += int((trace.get('precision') or {}).get('passed') is True)
        hashes[stop.id] = sha256(data).hexdigest()
    if not observed:
        raise ValueError(f'{label} 没有可验证的节点回读')
    goal = observed['checker']
    fields = dict(site29_matched=len(hashes), site29_missing='|'.join(missing),
                  observed_planner_plugin=observed['planner_plugin'], observed_follow_plugin=observed['follow_plugin'],
                  observed_checker_plugin=goal['plugin'], observed_xy_m=goal['xy_goal_tolerance'],
                  observed_yaw_rad=goal['yaw_goal_tolerance'],
                  observed_follow_xy_m=observed['follow_xy_m'], observed_follow_yaw_rad=observed['follow_yaw_rad'],
                  observed_cruise_plugin=observed['cruise_plugin'], observed_axis_critic=observed['axis_critic'],
                  observed_range_m=observed['terminal_parameters'].get('terminal_range'),
                  observed_band_m=observed['terminal_parameters'].get('terminal_band'),
                  observed_damping=observed['terminal_parameters'].get('terminal_damping'),
                  observed_fine_switch_m=observed['terminal_parameters'].get('terminal_fine_switch'),
                  site29_native_target_recorded=counts['native_target'],
                  site29_platform_precision_recorded=counts['platform_precision'],
                  site29_near_recorded=counts['near'], site29_nmpc_samples=counts.get('nmpc'),
                  site29_fine_samples=counts.get('fine'), site29_fallback_samples=counts.get('fallback'))
    return fields, dict(project_key=key, draft_sha256=course.digest(source), trace_sha256=hashes,
                        missing=missing, observed=observed, counts=dict(counts))


def presets(entries):
    indexed = {(s['planner'], s['controller']):s for s in entries}
    if len(indexed) != len(entries):
        raise ValueError('预设重复')
    return indexed


def yaml_tolerances(disk):
    """只读已验明与 parameter_yaml 输出逐字相同的文件，保留行号和原始数值。"""
    for path, data in sorted(disk.items()):
        parents, plugins = [], {}
        for line, raw in enumerate(data.splitlines(), 1):
            key, _, value = raw.strip().partition(':')
            depth = (len(raw) - len(raw.lstrip())) // 2
            parents = parents[:depth]
            if not value:
                parents.append(key)
                continue
            if key == 'plugin':
                plugins[tuple(parents)] = json.loads(value)
            if key not in ('xy_goal_tolerance', 'yaw_goal_tolerance'):
                continue
            if (len(parents) != 3 or parents[:2] != ['controller_server', 'ros__parameters']
                    or parents[2] not in ('goal_checker', 'FollowPath')):
                raise ValueError(f'{path}:{line} 容差来源不明')
            yield dict(file='configs/nav2/'+str(path), line=line, model=path.parts[0],
                       owner=parents[2], plugin=plugins[tuple(parents)], parameter=key,
                       ros_key='controller_server.'+parents[2]+'.'+key, literal=value.strip(),
                       unit='m' if key == 'xy_goal_tolerance' else 'rad')


def build(matrix=None):
    site, grid = site_inputs()
    grid_data = dict(width=grid.width, height=grid.height, origin=grid.origin, resolution=grid.resolution,
                     cells=base64.b64encode(zlib.compress(grid.data, 1)).decode('ascii'))
    yaml_paths = dict(export_nav2.catalog())
    disk = {p.relative_to(export_nav2.OUTPUT):p.read_text(encoding='utf-8')
            for p in export_nav2.OUTPUT.glob('*/*.yaml')}
    if yaml_paths != disk:
        raise ValueError('独立 YAML 文件集合或内容与生成器不符')
    terms = list(yaml_tolerances(disk))
    rows, details = [], {}
    size, speed = dimensions(site)
    for name in MODELS:
        # 使用 Studio 尺寸/运动参数路径，保留快照中 0.0 与整数 0 的类型差异。
        model = load_model(selection(name, size, speed, None))
        stations = presets(nav.station_strategies(model))
        points = presets(nav.point_strategies(model))
        bases = presets(nav.strategy_catalog(model))
        if points.keys() != stations.keys() or not bases.keys() <= points.keys():
            raise ValueError(f'{name} 的目录组合不一致')
        for pair, station in sorted(stations.items()):
            label = '-'.join((name, *pair))
            row, detail, reset = inspect_preset(site, grid, model, station, points[pair], bases.get(pair), yaml_paths)
            if matrix is not None:
                fields, detail['site29'] = audit_matrix(matrix, reset, model, grid_data,
                                                      detail['reset']['terminal_parameters'])
                row.update(fields)
            rows.append(row)
            details[label] = detail
    if len(rows) != 49:
        raise ValueError('预设总数与 49 组基线不一致')
    counts = dict(studio=Counter(r['model'] for r in rows),
                  base=Counter(r['model'] for r in rows if r['base_present']),
                  standalone_yaml=Counter(p.parts[0] for p in yaml_paths),
                  yaml_tolerances=Counter(t['owner']+'.'+t['parameter'] for t in terms))
    if matrix is not None:
        counts.update(matched=sum(r['site29_matched'] for r in rows), expected=len(rows)*len(STATIONS))
    return rows, dict(baseline='afa6b00', map_sha256=MAPS, course_sha256=course.digest(course.SITE), counts=counts,
                      terminal_editor_defaults={k:v[2] for k,v in nav.ARRIVAL.items() if k.startswith('terminal_')},
                      optional_rpp_turn=nav.NATIVE_RPP_TURN, yaml_tolerances=terms, presets=details)


def csv_text(rows):
    stream = io.StringIO(newline='')
    fields = list(dict.fromkeys(k for row in rows for k in row))
    writer = csv.DictWriter(stream, fields, lineterminator='\n')
    writer.writeheader()
    for row in rows:
        writer.writerow({k:int(v) if type(v) is bool else v for k,v in row.items()})
    return stream.getvalue()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--matrix', type=Path, help='site29 的 matrix 目录，只读')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--write', action='store_true', help='写入指定的三份预设审计文件')
    mode.add_argument('--check', action='store_true', help='逐字节比较三份交付文件')
    args = parser.parse_args()
    if (args.write or args.check) and not args.matrix:
        parser.error('完整交付或复核需要 --matrix')
    rows, evidence = build(args.matrix)
    if not (args.write or args.check):
        print(csv_text(rows), end='')
        return
    files = {'presets.csv': csv_text(rows),
             'presets-yaml-tolerances.csv': csv_text(evidence['yaml_tolerances']),
             'presets-evidence.json': json.dumps(evidence, ensure_ascii=False, sort_keys=True,
                                                 allow_nan=False, indent=2)+'\n'}
    for name, contents in files.items():
        path = OUTPUT/name
        if args.write:
            OUTPUT.mkdir(parents=True, exist_ok=True)
            path.write_bytes(contents.encode())
        elif path.read_bytes() != contents.encode():
            raise SystemExit(f'{name} 与重新生成的证据不一致')
    print('已生成' if args.write else '已复核', len(rows), '组预设，匹配回读',
          sum(r['site29_matched'] for r in rows), '/', len(rows)*len(STATIONS))


if __name__ == '__main__':
    main()
