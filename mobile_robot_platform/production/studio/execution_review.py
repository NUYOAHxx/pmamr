"""Offline comparison of Studio rehearsal packets and formal planning inputs.

python -B -m studio.execution_review --compact --out /tmp/mrp-stage32-parity/my-review
Optional --draft accepts saved SITE draft JSON files, not RUNs or live databases.
No worker, stage, RUN, service or control command is opened by this review.
"""
import argparse
import base64
import csv
from dataclasses import replace
from hashlib import sha256
import json
from math import degrees
from pathlib import Path
from tempfile import TemporaryDirectory
import zlib

from evaluation.verify import arrival_limits as formal_limits
from tools import planar_field
from vehicle_core import course, nav_config as nav, supply, traffic
from vehicle_core.live_bay import options as gate_options
from vehicle_core.model import Pose, load_model
from vehicle_core.recovery import validate_bays
from vehicle_core.workbench import target_center
from . import routes, scenes
from .planar import project_leg
from .preflight import ACCEPTANCE_ONLY, _navigation_packages, execution_blockers
from .projects import Draft, Projects, SITE, site_fleet_plan
from .rehearsal import compile_project, project_key


# Bind these measurements to the reviewed raster, not just its file name.
MAP_HASHES = {
    'map_yaml': '1dff79a11ebf7a3f5b02a19ec6b9aa85c3225c9c9db1257e944bc8a33faea32b',
    'map_pgm': '53a66f522f73d0c9732a784e808e560fd5f1b3644d1c007937b8bba8145fc4c6',
}
RESTRICTED = (4.28, 8.86, -2.5307274)  # docs/studio/site-map-review.md
RUNTIME = {
    'heartbeat': ACCEPTANCE_ONLY['heartbeat'],
    'frozen_run': '未冻结或复核 RUN、资源摘要、配准及碰撞覆盖（vehicle_core/course.py）',
    'station': '未核实站点心跳、ROS 域、导航组件与节点参数回读（studio/preflight.py、studio/bridge.py）',
    'authorization': '无本次挂载、任务所有权、有效控制令牌、初始停止状态和启动回执（studio/bridge.py）',
}
SUPPLY = {
    'authorized': False,
    'release_after_event_counts': supply.RELEASE,
    'steps': [dict(action=key, label=label, after_arrivals=n,
                   source='measured' if key == 'clear' else 'operator') for key, label, n in supply.STEPS],
    'blocker': '未提供操作回执、同一时钟的到站/发车记录和退出交接位实测包络。不得放行或自动切换备用位。',
}
ERRORS = (ValueError, KeyError, TypeError, OSError, IndexError, zlib.error)


def _site(store, draft):
    course.require(store.sources.get(draft.source, (None,))[0] == SITE and draft.layout is None,
                   '仅核对 fab-site.course.json 原始现场坐标系，禁止跨图或套用合成布局')
    path, raw = store.source(draft.source)
    files = course.map_assets(raw, path.parent)
    for key, expected in MAP_HASHES.items():
        course.require(key in files and course.digest(files[key]) == expected, '现场地图摘要不匹配：' + key)
    course.require(not draft.anchors and 'height_profile' not in raw, '配准变更或高度投影需要另行复核')
    profiles = draft.fleet_plan.profiles if draft.fleet_plan else None
    course.require(all(p.vehicle_source == 'design' and p.design_physics is None
                       for p in (draft, *(profiles or []))), '仅核对不依赖外部资产的运动学车辆')
    return raw


def _fixed(store, draft, raw):
    """Expand the requested order independently of both compilers, before running either."""
    if draft.mode == 'fleet':
        plan = draft.fleet_plan
        course.require(plan and 2 <= len(plan.jobs) <= 4 and not (plan.zones or plan.supply or plan.standby
                       or any(plan.routes or []) or plan.missing_starts or plan.missing_goals),
                       '二维车队只核对 2–4 辆已放置的固定点任务，不忽略巡回、手工交通区、备用位或补给')
        return [(f'robot{i:02}', list(job[3:6])) for i, job in enumerate(plan.jobs, 1)]
    course.require(draft.mode == 'single', '选型矩阵需逐个变体核对')
    if not draft.route and (draft.single_goal or not draft.stops):
        return [('地图终点', list(draft.goal))]
    model = load_model(store.vehicle(draft))
    centers = {}
    for stop in draft.stops:
        course.require(stop.id not in centers, '重复工位 ID')
        if stop.goal_center_map is not None:
            centers[stop.id] = list(stop.goal_center_map)
        else:
            spec, = scenes.targets([stop], raw, False, None)
            centers[stop.id] = target_center(model, spec)
    if draft.route:
        visits = [(name, centers[name]) for name in draft.route.ids]
        if draft.route.return_home:
            visits.append(('返回起点', list(draft.start)))
        return visits * draft.route.cycles
    return [(name, goal) for name, goal in centers.items() for _ in range(draft.station_repeats)]


def _single(store, draft, folder):
    # Follow Projects.prepare up to the asset boundary. root=None compiles
    # visits without preparing a mission. These cases must never be frozen.
    path, raw, plan = store.settings(draft, folder)
    if draft.route:
        visits = []
        first, _ = routes.single(path, raw, draft, plan, None, visits=visits)
        for visit in visits:
            comp = visit['comparison']
            yield comp['target']['id'], replace(first, settings=dict(
                first.settings, comparison=comp, goal_center_map=visit['goal_center_map']))
    elif plan:
        specs = plan.pop('targets')
        for case in scenes.station_cases(path, raw, specs, plan, planar=True):
            for _ in range(draft.station_repeats):
                yield case.settings['comparison']['target']['id'], case
    else:
        yield '地图终点', course.load_case(path, raw, planar=True)


def _fleet(store, draft, folder, result):
    # Map-only projection of advanced.Fleet.prepare -> routes.prepare_jobs.
    # Fixed assignments only. No mission dispatch or live peer traffic.
    plan = draft.fleet_plan
    cases, jobs = {}, {}
    bays = {f'robot{i+1:02}': [list(p) for p in plan.bays] for i in range(len(plan.jobs))} if plan.bays else {}
    for i, job in enumerate(plan.jobs):
        name = f'robot{i+1:02}'
        profile = plan.profiles[i].model_dump() if plan.profiles else {}
        member = draft.model_copy(update=dict(profile, start=job[:3], goal=job[3:6],
                                  stops=[], route=None, fleet_plan=None, missing_start=False, missing_goal=False))
        path, raw, _ = store.settings(member, folder / name)
        raw.update(robot=name, nav_tuning=member.navigation_options(), fleet=dict(pullouts=bays))
        if plan.dispatch == 'async':
            target = dict(id='地图目标', goal_center_map=list(job[3:6]))
            raw['comparison'] = dict(target=target, variant=name, repeat=1)
            raw['fleet']['patrol'] = [dict(goal_center_map=raw['goal_center_map'], comparison=raw['comparison'])]
        cases[name] = course.load_case(path, raw, planar=True)
        jobs[name] = dict(id=f'{name}_01_01' if plan.dispatch == 'async' else f'T{i+1}',
                          priority=job[6], resources=[], eligible=[name], goal_center_map=list(job[3:6]))
        if plan.dispatch == 'async':
            jobs[name].update(comparison=raw['comparison'], after=[])
    jobs = traffic.assignment({k: c.settings['start_center_map'] for k, c in cases.items()}, list(jobs.values()))
    zones = {}
    if plan.auto:
        # Mirror prepare_fleet's static analysis only. Never import the preview
        # reservations, grant motion or substitute a suggested pullout.
        from vehicle_core.aisles import analyze
        first = next(iter(cases.values()))
        analysis = analyze(first.planning_grid, {k: c.model for k, c in cases.items()},
                           first.settings['clearance_m'], {})
        zones = traffic.validate_zones(analysis['zones'], jobs)
        result['formal_auto_zones'] = dict(count=len(zones), grid_sha256=analysis['grid_sha256'])
    result['formal_schedule'] = traffic.schedule(cases, jobs)
    validate_bays(bays, cases)
    for name, case in cases.items():
        case.settings['fleet'].update(roster=sorted(cases), task=jobs[name], clock_owner=min(cases),
                                      conflicts=result['formal_schedule'][name], zones=zones)
    result['formal_dispatch'] = plan.dispatch
    yield from cases.items()


def _params(case, *, formal=False):
    params = course.formal_parameters(case) if formal else nav.nav_parameters(case)
    if not formal:
        course.check_site_costmaps(case, params)
    groups = nav.parameter_groups(params)
    return dict(
        yaml_sha256=sha256(nav.parameter_yaml(params).encode()).hexdigest(),
        identity=nav.navigation_identity(case.model, params, case.robot),
        planner=groups['planner_server']['GridBased.plugin'],
        controller=groups['controller_server']['FollowPath.plugin'],
        terminal_band_m=groups['controller_server'].get('FollowPath.terminal_band'),
        goal_checker=params['controller_server']['ros__parameters']['goal_checker'],
        costmaps={k: {field: fields[field] for field in ('resolution', 'footprint_padding', 'plugins')}
                  for k, fields in groups.items() if 'costmap/' in k},
    ), groups


def _field_reasons(case, packet, left, changes):
    """Explain exact value pairs only. Never subtract a whole costmap or controller."""
    expected = {}
    if 'fleet' in case.settings:
        for scope in ('global_costmap', 'local_costmap'):
            node = f'{scope}/{scope}'
            fields = left[node]
            layers = ['static_layer', 'obstacle_layer', 'inflation_layer']
            expected[node + '.plugins'] = (layers, [*layers[:2], 'vehicle_layer', layers[-1]], 'fleet_scans')
            prefix = '/' + case.robot + '/'
            expected[node + '.obstacle_layer.scan.topic'] = (prefix + 'scan', prefix + nav.SCENE_SCAN, 'fleet_scans')
            for field, value in fields.items():
                if field.startswith('obstacle_layer.'):
                    key = node + '.vehicle_layer.' + field.removeprefix('obstacle_layer.')
                    if field == 'obstacle_layer.scan.topic':
                        value = prefix + nav.PLANNING_SCAN
                    expected[key] = (None, value, 'fleet_scans')
    controller = case.settings['navigation']['controller']
    if controller == 'nmpc' and packet.get('precision_stop'):
        for field in ('FollowPath.terminal_band', 'goal_checker.xy_goal_tolerance', 'goal_checker.yaw_goal_tolerance'):
            limits = ((nav.HANDOFF_YAW_RAD, nav.GOAL_YAW_RAD) if 'yaw' in field
                      else (nav.HANDOFF_XY_M, nav.GOAL_XY_M))
            expected['controller_server.' + field] = (*limits, 'nmpc_handoff')
    if controller == 'dwb':
        options = packet['settings']['nav_tuning']
        for field in ('FollowPath.xy_goal_tolerance', 'goal_checker.xy_goal_tolerance', 'goal_checker.yaw_goal_tolerance'):
            key, limit = ('goal_yaw_rad', nav.GOAL_YAW_RAD) if 'yaw' in field else ('goal_xy_m', nav.GOAL_XY_M)
            if key in options:
                expected['controller_server.' + field] = (options[key], limit, 'dwb_checker')
    return {key: expected[key][2] if key in expected and all(
            type(pair[side]) is type(value) and pair[side] == value
            for side, value in zip(('planar', 'formal'), expected[key][:2], strict=True)) else 'other'
            for key, pair in changes.items()}


def graceful_tree_candidate(checker):
    """Offline wiring only. The frozen execution tree and its authorization stay separate."""
    from math import isfinite
    from xml.etree import ElementTree as xml
    radius = checker['xy_goal_tolerance']
    course.require(isfinite(radius) and radius > 0, '无效的重采样检查半径')
    tree = xml.fromstring(course.formal_tree({}))
    rate = tree.find('./BehaviorTree/PipelineSequence/RateController')
    follow = tree.find('./BehaviorTree/PipelineSequence/FollowPath')
    course.require(rate is not None and len(rate) == 1 and rate[0].tag == 'ComputePathToPose'
                   and follow is not None and rate[0].get('path') == follow.get('path') == '{path}',
                   '重规划树接口已改变，必须重新核对重采样位置')
    # Keep planner and sampler in the same rate-limited branch. A failed
    # replan must never publish a stale plan to a new FollowPath request.
    plan = rate[0]
    rate.remove(plan)
    plan.set('path', '{raw_path}')
    sequence = xml.SubElement(rate, 'Sequence')
    sequence.append(plan)
    xml.SubElement(sequence, 'MrpResampleGoal', input='{raw_path}', radius=str(radius), path='{path}')
    return dict(authorized=False, plugin_lib_names=['mrp_resample_goal_bt_node'],
                tree=xml.tostring(tree, encoding='unicode'))


def _preview_parameters(case, packet):
    # Generate both with the same robot namespace. Compare actual dotted
    # fields as well as the canonical identities emitted by Studio.
    planar = replace(case, model=load_model(packet['vehicle']),
                     settings=dict(packet['settings'], robot=case.robot))
    planar.settings['travel_policy'] = nav.effective_travel_policy(planar.model, planar.settings)
    preview, left = _params(planar)
    course.require(preview['identity'] == packet['navigation_identity'], '二维参数重新生成与编译摘要不一致')
    if 'fleet' in case.settings:
        for name in ('global_costmap', 'local_costmap'):
            fields = left[f'{name}/{name}']
            course.require('vehicle_layer' not in fields['plugins']
                           and 'obstacle_layer' in fields['plugins'] and fields['obstacle_layer.enabled'] is True
                           and fields['obstacle_layer.scan.topic'] == f'/{case.robot}/scan'
                           and fields['obstacle_layer.scan.marking'] is True
                           and fields['obstacle_layer.scan.clearing'] is True,
                           f'二维车队 {name} 合并扫描与实际发布源不一致')
    return preview, left


def _navigation(case, packet, preview, left):
    settings = dict(case.settings, travel_policy=nav.travel_policy(case.model, case.settings))
    packages = _navigation_packages(settings, case.model)
    formal, right = _params(replace(case, settings=settings), formal=True)
    changes = {}
    for node in sorted(left.keys() | right.keys()):
        a, b = left.get(node, {}), right.get(node, {})
        for field in sorted(a.keys() | b.keys()):
            if field not in a or field not in b or type(a[field]) is not type(b[field]) or a[field] != b[field]:
                changes[node + '.' + field] = dict(planar=a.get(field), formal=b.get(field))
    return dict(planar=preview, formal=formal, changes=changes, reasons=_field_reasons(case, packet, left, changes),
                tree=course.navigation_tree(settings),
                required_packages=sorted(packages | {'mrp_bringup', 'nav2_bringup', 'nav2_collision_monitor'}))


def _formal_leg(name, case):
    settings = case.settings
    comp = settings.get('comparison', {})
    direct = course.direct_arrival(dict(settings, arrival_criterion=course.ARRIVAL_CRITERION), case.entry_distance)
    gate = case.nav_goal
    alternatives = []
    if comp.get('adaptive_entry'):
        projected = replace(case, settings=dict(settings, travel_policy=nav.travel_policy(case.model, settings)))
        alternatives = gate_options(projected)
    return dict(id=name, target=settings['goal_center_map'], direct=direct,
                machine='station_map' in comp.get('target', {}),
                gate=[gate.x, gate.y, gate.yaw] if case.entry_distance else None,
                entry=comp.get('entry_plan'), entry_options=alternatives, departure=bool(case.entry_distance))


def _planar_legs(view, data):
    if 'members' in data:
        for i, member in enumerate(data['members'], 1):
            yield dict(id=f'robot{i:02}', target=member['target'], precision=member['precision_stop'],
                       gate=None, entry=None, departure=False, machine=False)
        return
    for i, (name, _) in enumerate(data['stops']):
        packet = project_leg(data, view['key'], i)
        entry = packet.get('entry')
        precision = packet['precision_stop']
        yield dict(id=name, target=packet['target'], machine=packet['station'],
                   precision=bool(entry or packet['station']) if precision is None else precision,
                   gate=entry and entry['gate'], entry=entry, departure=packet.get('depart', False))


def _check_planar_intent(draft, data, legs, margin):
    """A packet and its digest can both be consistent with the wrong request."""
    draft = draft.rehearsal_scope()
    fleet = draft.mode == 'fleet'
    course.require(('members' in data) == fleet, '二维单车与车队模式不一致')
    for i, packet in enumerate(data.get('members', [data])):
        profile = draft.fleet_plan.profiles[i] if fleet and draft.fleet_plan.profiles else draft
        settings = packet['settings']
        course.require(settings['navigation'] == dict(planner=profile.planner, controller=profile.controller)
                       and settings.get('planar_profile') == ('graceful-v1' if profile.controller == 'graceful' else None),
                       '二维规划器、控制器或 Graceful 重采样设置与项目不一致')
        course.require(packet['settings']['clearance_m']['static'] == margin >= course.SITE_MIN_STATIC_M,
                       '二维静态净距与项目不一致')
    if fleet:
        course.require(data['precision_stop'] is draft.fleet_plan.precision_stop
                       and all(m['precision_stop'] is data['precision_stop'] and not m.get('arrival_profile')
                               for m in data['members']) and not data.get('arrival_profile'),
                       '二维车队成员精停或验收标准与车队设置不一致')
        return
    course.require(data['continuous'] is bool(draft.route) and data.get('arrival_profile') == draft.arrival_profile(),
                   '二维连续运行或验收标准与项目不一致')
    preferred = draft.station_entry_mm()
    precision = draft.precision_stop
    if precision is None and draft.controller == 'graceful':
        precision = bool(preferred)
    course.require(data['precision_stop'] is precision, '二维精停开关与项目不一致')
    if not preferred:
        return  # A free single point can still acquire an automatic alignment.
    for i, leg in enumerate(legs, 1):
        # Synthetic home is determined by its position in each cycle, never by name.
        home = draft.route and draft.route.return_home and i % (1 + len(draft.route.ids)) == 0
        required = not home and bool(draft.route or draft.entry_mm or leg['machine'])
        depart = required and bool(draft.route) and i < len(legs)
        entry = leg['entry']
        course.require(bool(entry) == required and leg['departure'] == depart
                       and (not required or (entry['preferred_mm'] == preferred and entry['gate']
                                             and (not depart or 'turn_rad' in entry))),
                       f'第 {i} 站二维切入、退站或接管距离与项目不一致')
        if required:
            from vehicle_core.slot import entry as gate_pose
            distance = course.finite(entry['back_m'], 'back_m')
            gate = gate_pose(Pose(*leg['target']), distance, course.finite(entry['lateral_m'], 'lateral_m'))
            course.require(.08 <= distance <= preferred / 1000 and entry['gate'] == [gate.x, gate.y, gate.yaw],
                           f'第 {i} 站二维接管位与目标和切入距离不一致')


def _clearances(store, draft, fixed, raw):
    grid, _ = store.grid(draft.source, image=False)
    if draft.keepouts:
        from vehicle_core.workspace_plan import masked_cells
        grid = replace(grid, data=bytes(masked_cells(grid, draft.keepouts)))
    margin = draft.static_clearance_m
    if margin is None:
        margin = raw['clearance_m']['static']
    rows = []
    for i, (name, goal) in enumerate(fixed):
        member, start = draft, draft.start
        if draft.mode == 'fleet':
            plan = draft.fleet_plan
            start = plan.jobs[i][:3]
            if plan.profiles:
                member = draft.model_copy(update=plan.profiles[i].model_dump())
        model = load_model(store.vehicle(member))
        pose = Pose(*goal)
        available = grid.available_margin(pose, model, 2.)
        rows.append(dict(id=name, target=goal, model=model.name,
                         available_mm=None if available is None else round(available * 1000, 3),
                         footprint_ok=grid.footprint_free(pose, model, margin),
                         insertion_margin_ok=grid.footprint_free(pose, model, margin + .003),
                         start_ok=grid.footprint_free(Pose(*start), model, margin)))
    return grid, margin, rows


def review(store, draft, *, fixed_targets=None):
    """Compare a SITE draft. Optional ordered (id, [x,y,yaw]) locks are in metres/radians.

    A successful comparison only describes generated inputs. It cannot grant play.
    """
    result = dict(status='blocked', runnable=False, authorized=False, formal_acceptance=False, mode=draft.mode,
                  model=draft.model, planner=draft.planner, controller=draft.controller,
                  blockers=dict(RUNTIME), differences=[], targets=[], navigation=[], planar_parameters={},
                  planar_compiled=False, formal_projected=False, fixed_verified=False)
    blocked, differences = result['blockers'], result['differences']
    if draft.mode == 'fleet' and draft.fleet_plan and draft.fleet_plan.supply:
        blocked['supply'] = SUPPLY['blocker']
    try:
        raw = _site(store, draft)
        result['execution_blockers'] = execution_blockers(draft)
        result['formal_run_blockers'] = execution_blockers(draft, for_acceptance=False)
        blocked.update(result['execution_blockers'])
        result['source'] = draft.source
        result['map_sha256'] = MAP_HASHES.copy()
        blocked['usd'] = ('现场 USD 未安装' if not (SITE.parent / raw['usd']).is_file()
                          else '本次离线审查未核验现场 USD')
        fixed = _fixed(store, draft, raw)
        if fixed_targets is not None:
            locked = [(name, course.vector(list(point), 3, 'fixed target')) for name, point in fixed_targets]
            if fixed != locked:
                result.update(requested=fixed, locked=locked)
                blocked['target_changed'] = '目标标识、站序、坐标或航向与锁定目标不一致，拒绝替换'
                return result
        if 'reduced_clearance' in blocked:
            result['requested_static_m'] = draft.static_clearance_m
            return result  # No footprint or gate credit at a sub-floor margin.
        grid, margin, rows = _clearances(store, draft, fixed, raw)
        result.update(targets=rows, static_mm=margin*1000, peer_mm=raw['clearance_m']['vehicle']*1000,
                      starts=[list(j[:3]) for j in draft.fleet_plan.jobs] if draft.mode == 'fleet' else [list(draft.start)],
                      machine_roots=len(raw['coverage'].get('machine_roots', [])),
                      grid_sha256=sha256(grid.data).hexdigest())
        if margin < raw['clearance_m']['static']:
            blocked['reduced_clearance'] = '项目静态净距低于现场基线，不能沿用现场结论'
        if any(not r['footprint_ok'] or not r['start_ok'] for r in rows):
            blocked['clearance'] = '起点或固定目标包络未满足净距，保留原点，不搜索替代点'
    except ERRORS as exc:
        blocked['input'] = str(exc)
        return result

    fleet = draft.mode == 'fleet'
    try:
        view, data, _ = compile_project(store, draft.model_copy(deep=True))
        course.require(project_key(data) == view['key'], '预演快照摘要不一致')
        course.require((data['width'], data['height'], data['resolution'], data['origin']) ==
                       (grid.width, grid.height, grid.resolution, grid.origin)
                       and zlib.decompress(base64.b64decode(data['cells'])) == grid.data, '预演地图与固定点地图不同')
        preview = list(_planar_legs(view, data))
        _check_planar_intent(draft, data, preview, margin)
        result.update(planar_key=view['key'], planar_legs=preview,
                      preflight=view['preflight'], near_handoff_mm=view.get('near_handoff_mm'))
        if any(c['status'] != 'ok' for c in view['preflight']):
            blocked['preflight'] = '二维预检存在错误或警告'
        if fleet:
            result['reservations'] = data['reservations']
            if draft.fleet_plan.auto:
                channel = data.get('auto_channel')
                course.require(isinstance(channel, dict) and channel == view.get('auto_channel')
                               and channel.get('formal_acceptance') is False and channel.get('version') == 1
                               and channel.get('bays') == [list(p) for p in draft.fleet_plan.bays]
                               and set(data['reservations']) == {name for name, _ in fixed}
                               and all(rule.get('channel') == 1 for rule in data['reservations'].values()),
                               '自动通道预演标记、退让位或预约不一致，不能作为正式签收依据')
                result['auto_channel'] = channel
                differences.append('auto_channel')
            else:
                course.require('auto_channel' not in data and not any('channel' in rule
                               for rule in data['reservations'].values()), '未请求自动通道，拒绝更换调度方式')
            course.require(len(data['members']) == len(fixed) and
                           [list(m['start']) for m in data['members']] == result['starts'] and
                           [m['priority'] for m in data['members']] == [j[6] for j in draft.fleet_plan.jobs],
                           '车队成员、起点或优先级不一致')
        else:
            course.require(list(data['start']) == result['starts'][0], '预演起点不一致')
        result['planar_compiled'] = True
        for key in ('direction_checks', 'direction_detour', 'drive_rise_ms', 'point_alignment',
                    'link_grid_goal', 'hybrid_approach', 'near_handoff_mm'):
            if view.get(key):
                differences.append(key)
    except ERRORS as exc:
        blocked['planar'] = str(exc)

    try:
        with TemporaryDirectory() as tmp:
            cases = list(_fleet(store, draft, Path(tmp), result) if fleet else _single(store, draft, Path(tmp)))
        formal = [_formal_leg(name, case) for name, case in cases]
        result.update(formal_legs=formal)
        if any(case.planning_grid != grid for _, case in cases):
            blocked['map'] = '正式规划地图与固定点地图不同'
        else:
            result['formal_projected'] = True
    except ERRORS as exc:
        blocked['formal_projection'] = str(exc)

    for branch in ('planar_legs', 'formal_legs'):
        if branch in result and [(r['id'], list(r['target'])) for r in result[branch]] != fixed:
            blocked['target_changed'] = branch + ' 改变了固定目标或站序'
    if not (result['planar_compiled'] and result['formal_projected']) or 'target_changed' in blocked:
        return result
    result['fixed_verified'] = True
    differences.append('execution_path')
    if any(course.feedback_timeout(case) != planar_field.HEARTBEAT_S for _, case in cases):
        differences.append('heartbeat')
    if fleet:
        differences.append('fleet_dispatch')
    for p, f in zip(preview, formal, strict=True):
        if len(f['entry_options']) > 1:
            differences.append('alternate_gates')
        if p['gate'] != f['gate'] or p['machine'] != f['machine']:
            differences.append('entry')
        if p['departure'] != f['departure']:
            differences.append('departure')
        if p['precision'] != (not f['direct']):
            differences.append('post_nav_motion')
    limits = nav.arrival_limits(data.get('arrival_profile'))
    frozen = formal_limits(dict(arrival_criterion=course.ARRIVAL_CRITERION))
    result['acceptance'] = dict(planar_mm_deg=[1000*limits[0], round(degrees(limits[1]), 9)],
                                formal_mm_deg=[1000*frozen[0], degrees(frozen[1])],
                                formal_hold_s=course.SETTLED_SECONDS)
    if limits != frozen:
        differences.append('arrival_limits')
        blocked['arrival_limits'] = result['execution_blockers']['arrival_limits'] = ACCEPTANCE_ONLY['arrival_limits']
    participants = cases if fleet else cases[:1]
    result['robots'] = [case.robot for _, case in participants]
    for (_, case), packet in zip(participants, data.get('members', [data]), strict=True):
        try:
            course.require(packet['settings']['clearance_m'] == case.settings['clearance_m'],
                           '二维与正式净距不一致')
            # Keep independently reproducible planar evidence even when the
            # formal controller is unsupported. Never invent a formal YAML.
            params, left = _preview_parameters(case, packet)
            result['planar_parameters'][case.robot] = params
            if packet['settings']['navigation']['controller'] == 'graceful':
                result.setdefault('offline_candidates', {})[case.robot] = graceful_tree_candidate(params['goal_checker'])
            comparison = _navigation(case, packet, params, left)
            result['navigation'].append(dict(robot=case.robot, **comparison))
            if 'other' in comparison['reasons'].values():
                blocked['unexplained_' + case.robot] = '存在未归类的 Nav2 参数差异，不得按已知差异放行'
            if comparison['changes'] or comparison['planar']['identity'] != comparison['formal']['identity']:
                differences.append('nav2_parameters')
        except ERRORS as exc:
            blocked['navigation_' + case.robot] = str(exc)
    if fleet and result['navigation']:
        counts = {p['robot']: sum(reason == 'fleet_scans' for reason in p['reasons'].values())
                  for p in result['navigation']}
        result['fleet_scan_fields'] = counts
    result['differences'] = sorted(set(differences))
    return result


def _examples(store):
    source, = store.sources
    raw = course.read_json(SITE)
    model = load_model(raw['vehicle'])
    base = Draft(name='现场固定点审查', source=source, model=model.name, speed=model.forward,
                 size=[v*1000 for v in (model.length, model.width, model.height)],
                 start=raw['start_center_map'], goal=raw['goal_center_map'], single_goal=True,
                 **raw['navigation'])
    yield 'site-point', base, [('地图终点', (5., 6., 0.))]
    yield 'site-precision', base.model_copy(update=dict(precision_stop=True)), [('地图终点', (5., 6., 0.))]
    for chassis in ('differential', 'mecanum', 'orthogonal_omni', 'dual_steer'):
        yield 'restricted-' + chassis, base.model_copy(update=dict(model=chassis, goal=RESTRICTED)), [
            ('地图终点', RESTRICTED)]
    recipe = course.read_json(SITE.parent / 'batch.nine.example.json')
    course.require((SITE.parent / recipe['course']).resolve() == SITE, '九点任务地图不匹配')
    targets = recipe['targets']
    for label, count, options in [('nine-centers', 9, {}), ('explicit-entry', 1, dict(entry_mm=200)),
                                  ('tour-six', 6, dict(route=dict(ids=[t['id'] for t in targets[:6]])))]:
        stops = [dict(t, gap_mm=120) for t in targets[:count]]
        draft = Draft.model_validate(dict(base.model_dump(), stops=stops, single_goal=False,
                                          precision_stop=True, **options))
        yield label, draft, [(t['id'], t['goal_center_map']) for t in targets[:count]]
    yield 'fleet', base.model_copy(update=dict(mode='fleet', fleet_plan=site_fleet_plan(base))), None


def _locks(positions):
    """Read the site_matrix frozen positions directly, without calling its search."""
    locks = {}
    course.require(isinstance(positions, dict) and positions, '缺少固定点清单')
    for model, rows in positions.items():
        points = {r['id']: tuple(course.vector(r['goal_center_map'], 3, 'goal_center_map')) for r in rows}
        course.require(points and len(points) == len(rows), '固定点清单为空或编号重复')
        locks[model] = points
    return locks


def _snapshot(store, draft, locks):
    if not locks:
        return review(store, draft)
    reference = locks.get(draft.model)
    stops = {s.id: s.goal_center_map for s in draft.stops}
    if (not reference or draft.mode != 'single' or draft.start != tuple(course.read_json(SITE)['start_center_map'])
            or draft.missing_start or (draft.single_goal and not draft.route)
            or len(stops) != len(draft.stops) or stops != reference
            or (draft.route and set(draft.route.ids) != stops.keys())):
        return dict(status='blocked', runnable=False, authorized=False, formal_acceptance=False, model=draft.model,
                    fixed_verified=False, planar_compiled=False, formal_projected=False, targets=[],
                    differences=[], navigation=[], blockers=dict(RUNTIME, target_changed='锁定起点或工位集合不一致'))
    return review(store, draft)


def build_report(drafts=(), positions=None):
    """Review shipped examples and explicit, read-only snapshots. Never open a user's Studio home."""
    cases = []
    content = positions.read_bytes() if positions else None
    locks = _locks(json.loads(content)) if positions else {}
    lock_digest = sha256(content).hexdigest() if positions else None
    with TemporaryDirectory() as tmp:
        store = Projects(Path(tmp), Path(tmp) / 'runs', [SITE])
        for label, draft, locked in _examples(store):
            cases.append(dict(case=label, **review(store, draft, fixed_targets=locked)))
        for path in drafts:
            content = path.read_bytes()
            draft = Draft.model_validate_json(content)
            cases.append(dict(case=path.parent.name + '/' + path.stem, input_sha256=sha256(content).hexdigest(),
                              **_snapshot(store, draft, locks)))
    xy, yaw = nav.arrival_limits()
    fx, fy = formal_limits(dict(arrival_criterion=course.ARRIVAL_CRITERION))
    return dict(status='blocked', runnable=False, authorized=False, formal_acceptance=False, scope='offline_map_only',
                course='configs/' + SITE.name, course_sha256=course.digest(SITE),
                map_sha256=MAP_HASHES, positions_sha256=lock_digest, references=locks, cases=cases,
                acceptance=dict(static_floor_m=course.SITE_MIN_STATIC_M,
                                planar_precision_mm_deg=[1000 * xy, degrees(yaw)],
                                planar_point_profile=nav.POINT_ARRIVAL,
                                planar_point_mm_deg=[1000 * nav.POINT_XY_M, degrees(nav.POINT_YAW_RAD)],
                                nmpc_handoff_mm_deg=[1000 * nav.HANDOFF_XY_M, round(degrees(nav.HANDOFF_YAW_RAD), 9)],
                                formal_mm_deg=[1000 * fx, degrees(fy)],
                                planar_hold_s=planar_field.PROJECT_HOLD_S, formal_hold_s=course.SETTLED_SECONDS,
                                planar_heartbeat_s=planar_field.HEARTBEAT_S,
                                formal_feedback_timeout_s=course.SITE_HEARTBEAT_S,
                                formal_default_timeout_s=course.FEEDBACK_TIMEOUT,
                                formal_heartbeat_250ms_verified=False),
                blockers=RUNTIME, supply=SUPPLY, margin_cap_mm=2000,
                counts=dict(cases=len(cases), target_rows=sum(len(r['targets']) for r in cases),
                            fixed_verified_cases=sum(r['fixed_verified'] for r in cases),
                            runnable_cases=sum(r['runnable'] for r in cases)),
                machine_docking_verified=False, node_readback_verified=False,
                evidence={
                    'scope': '仅比对地图和编译输入。fixed_verified 只表示两个输入分支保持了目标与顺序，'
                             '不代表路径可行、机台停靠合格、已冻结或获准运行。正式车队按固定任务投影，不执行调度。',
                    'nav2_parameters': '按同一车辆命名空间对比 nav_parameters 的逐字段输出。'
                                       '检查二维 navigation_identity，未向实际节点读取参数。',
                    'execution_blockers': '包含预演不能用于正式签收的原因。formal_run_blockers 仅列独立运行时'
                                          '无法执行的项目要求。列表为空也仍需正式冻结、预检、授权和实测。',
                    'auto_channel': ACCEPTANCE_ONLY['auto_channel'],
                    'heartbeat': ACCEPTANCE_ONLY['heartbeat'],
                    'controller': 'Graceful 依赖 tools/nav2_planar.py 的 sample_final_segment。'
                                  '正式 replan.xml 没有该重采样步骤，冻结和预检均禁止替换或运行。',
                    'nmpc_handoff': '二维 NMPC 以 3 mm、3° 交接给追加精停。正式自由点直接到达后只保持停稳，'
                                    '保留 0.01 mm、0.01° 的严格检查器及末段范围，拒绝静默省略精停。',
                    'dwb_checker': '二维 DWB 按任务设置单点或接管检查器，正式路径保留严格默认值。'
                                   '检查器用于导航阶段，最终中心、航向及停稳时长单独验收。',
                    'fleet_scans': '正式 bridge._publish_scan 分别发布场景 scene_scan 和车体 planning_scan。'
                                  'traffic.vehicle_ranges 包含其他车辆与转向包络，二维使用合并 scan。保留正式分层避障。',
                    'arrival_limits': 'planar_final 为任务判据，planar_platform 为平台精停判据。按 vehicle_core/nav_config.py arrival_limits 和 evaluation/verify.py '
                                      'arrival_limits 分别取得车身中心验收阈值，与 Nav2 基座检查器分列。',
                    'execution_path': 'studio/planar.py command 不启用行为树。tools/nav2_planar.py 分开规划与跟踪。'
                                      '正式 trial.navigate 通过 NavigateToPose 执行冻结的行为树。',
                    'entry': 'studio/rehearsal.py _route_entries 搜索进退接管位。'
                             'vehicle_core/routes.py compile_visits 按工位中心编译，未附加该动作。',
                    'alternate_gates': 'vehicle_core/live_bay.py 仅可在已校验的接管位与退出方向间切换，终点不变。',
                    'near_handoff_mm': 'tools/planar_handoff.py 是有条件的近点交接，非到位容差。'
                                       '正式 trial.navigate 要求导航动作成功且已停稳。',
                    'clearance': 'available_mm 为外扩包络二分下界，上限 2000 mm。空值表示未外扩已冲突。'
                                 '切入终点需另留 3 mm，接管和转向预留 4 mm。静态连通初筛不能证明整段可行。',
                    'departure': 'studio/planar.py project_leg 仅在连续且还有下一站时退站。'
                                 '正式 trial.precise_stop 对有切入距离的任务执行退出。',
                    'post_nav_motion': 'vehicle_core/course.py direct_arrival 和正式 trial.precise_stop '
                                       '对无切入的自由中心目标只保持停稳，不能用二维追加精停补救。',
                    'fleet_dispatch': '二维 vehicle_core/reservations.py reserve 与正式 traffic.schedule '
                                      '共享冲突初筛，预约放行、车队调度和传感器分层仍需分别核实。',
                    'authorization': 'studio/server.py send_control 在启动前复核已挂载输入和站点组件。'
                                     'studio/bridge.py command 复核令牌、所属任务、场景和时间线。'
                                     'studio/scheduler.py tick 只接续挂载，不能代替下一项启动确认。',
                    'supply': 'vehicle_core/supply.py verify 检查 B 的四次放行、回执来源、先停靠后确认、'
                              '交接位实测腾空后才恢复 A。普通点到点预约不授予补料权限。',
                    'machine': '自由中心点不能证明真实机台对接。需 coverage.machine_roots、经测量的 station_map、'
                               '净距和实际机台面验收。当前审查未读取 USD 或运行 ROS。',
                })


def _contracts(folder, rows):
    """Export actual generated values by vehicle. No formal fields for unsupported controllers."""
    with (folder / 'contracts.csv').open('x', encoding='utf-8', newline='') as out:
        writer = csv.writer(out, lineterminator='\n')
        fields = ['global_padding_m', 'local_padding_m', 'checker_m', 'checker_rad', 'terminal_band_m']
        writer.writerow(['case', 'robot', 'comparison', 'planar_final_mm', 'planar_final_deg',
                         'formal_final_mm', 'formal_final_deg', 'planar_platform_mm', 'planar_platform_deg',
                         *(side + '_' + k for side in ('planar', 'formal') for k in fields), 'blocker'])
        for row in rows:
            compared = {p['robot']: p for p in row['navigation']}
            limits = row.get('acceptance', {})
            for robot, preview in row.get('planar_parameters', {}).items():
                pair = compared.get(robot)
                state = '未比较' if not pair else (
                    '差异' if pair['changes'] or preview['identity'] != pair['formal']['identity'] else '参数一致')
                values = []
                for params in (preview, pair and pair['formal']):
                    if not params:
                        values.extend([None] * len(fields))
                        continue
                    checker = params['goal_checker']
                    values.extend(params['costmaps'][scope + '/' + scope]['footprint_padding']
                                  for scope in ('global_costmap', 'local_costmap'))
                    values.extend([checker['xy_goal_tolerance'], checker['yaw_goal_tolerance'],
                                   params['terminal_band_m']])
                writer.writerow([row['case'], robot, state, *limits['planar_mm_deg'], *limits['formal_mm_deg'],
                                 1000 * nav.arrival_limits()[0], degrees(nav.arrival_limits()[1]),
                                 *values, row['blockers'].get('navigation_' + robot)
                                 or row['blockers'].get('unexplained_' + robot)])


def _compact(folder, data):
    """Keep per-case digests and all raw changes. Store each target only in targets.csv."""
    _contracts(folder, data['cases'])
    with (folder / 'parity.csv').open('x', encoding='utf-8', newline='') as file, \
         (folder / 'nav2.csv').open('x', encoding='utf-8', newline='') as fields:
        cases = csv.writer(file, lineterminator="\n")
        changes = csv.writer(fields, lineterminator="\n")
        cases.writerow(['case', 'model', 'planner', 'controller', 'fixed', 'runnable', 'blocked',
                        'differences', 'stops', 'fields', 'execution_blockers', 'planar_key', 'input_sha256',
                        'planar_yaml_sha256', 'formal_yaml_sha256', 'formal_run_blockers', 'formal_acceptance'])
        changes.writerow(['case', 'robot', 'field', 'planar', 'formal', 'reason'])
        for row in data['cases']:
            params = row['navigation']
            by_robot = {p['robot']: p for p in params}
            robots = row.get('robots', [])
            cases.writerow([row['case'], row['model'], row.get('planner'), row.get('controller'),
                            row['fixed_verified'], row['runnable'], '|'.join(row['blockers']),
                            '|'.join(row['differences']), len(row['targets']),
                            '|'.join(str(len(by_robot[k]['changes'])) if k in by_robot else '' for k in robots),
                            '|'.join(row.get('execution_blockers', {})), row.get('planar_key'), row.get('input_sha256'),
                            '|'.join(row['planar_parameters'].get(k, {}).get('yaml_sha256', '') for k in robots),
                            '|'.join(by_robot[k]['formal']['yaml_sha256'] if k in by_robot else '' for k in robots),
                            '|'.join(row.get('formal_run_blockers', {})), row['formal_acceptance']])
            for p in params:
                for key, pair in p['changes'].items():
                    changes.writerow([row['case'], p['robot'], key, json.dumps(pair['planar']),
                                      json.dumps(pair['formal']), p['reasons'][key]])
    summary = {k: v for k, v in data.items() if k not in ('cases', 'references')}
    summary['execution_blockers'] = {k: v for row in data['cases']
                                     for k, v in row.get('execution_blockers', {}).items()}
    summary['acceptance_only'] = ACCEPTANCE_ONLY
    summary['fleet_scan_fields'] = {row['case']: row['fleet_scan_fields'] for row in data['cases']
                                    if 'fleet_scan_fields' in row}
    inputs = [row for row in data['cases'] if 'input_sha256' in row]
    summary['drafts'] = dict(
        count=len(inputs), fixed_verified=sum(row['fixed_verified'] for row in inputs),
        planar_parameters=sum(bool(row.get('planar_parameters')) for row in inputs),
        compared=sum(bool(row['navigation']) and len(row['navigation']) == len(row['robots'])
                     for row in inputs),
        targets=sum(len(row['targets']) for row in inputs),
        blocked_by_intent=sum(bool(row.get('formal_run_blockers')) for row in inputs),
        matching_parameters=sum(bool(row['navigation']) and 'nav2_parameters' not in row['differences']
                                and not any(k.startswith('navigation_') for k in row['blockers']) for row in inputs),
        **{side + '_' + action: sum(bool(leg[action]) for row in inputs for leg in row.get(side + '_legs', []))
           for side in ('planar', 'formal') for action in ('entry', 'departure')})
    summary['blockers'] = dict(RUNTIME, usd='未核验正式场景资产和配准')
    summary['evidence'] = dict(data['evidence'], fields='每车原始差异数，空白表示未完成比较。'
                               '双车以 | 按 robot01、robot02 排列。逐字段原值见 nav2.csv。')
    return summary


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', required=True, type=Path)
    parser.add_argument('--draft', nargs='+', action='extend', type=Path, default=[])
    parser.add_argument('--positions', type=Path,
                        help='site_matrix positions.json, lock the SITE start and all named centres per chassis')
    parser.add_argument('--require-ready', action='store_true', help='return 2 for blocked execution')
    parser.add_argument('--compact', action='store_true', help='write summary.json, parity.csv, contracts.csv, nav2.csv and targets.csv')
    args = parser.parse_args(argv)
    if any(p.suffix != '.json' for p in args.draft) or (args.positions and args.positions.suffix != '.json'):
        parser.error('只接受 JSON 项目草稿')
    args.out.mkdir(parents=True, exist_ok=True)
    report = args.out / ('summary.json' if args.compact else 'report.json')
    table = args.out / 'targets.csv'
    if any((args.out / name).exists() for name in ('report.json', 'summary.json', 'targets.csv',
                                                   'parity.csv', 'contracts.csv', 'nav2.csv')):
        parser.error('请使用新的输出目录，保留既有审查记录')
    data = build_report(args.draft, args.positions)
    with report.open('x', encoding='utf-8') as file:
        json.dump(_compact(args.out, data) if args.compact else data, file, ensure_ascii=False, allow_nan=False, indent=2)
        file.write('\n')
    with table.open('x', encoding='utf-8', newline='') as file:
        writer = csv.writer(file, lineterminator="\n")
        extra = ['planar_precision', 'formal_direct'] if args.compact else ['differences', 'blockers']
        writer.writerow(['case', 'index', 'model', 'id', 'x_m', 'y_m', 'yaw_rad', 'available_mm',
                         'required_mm', 'footprint_ok', 'fixed_verified', 'planar_entry_m', 'formal_entry_m',
                         'planar_departure', 'formal_departure', 'runnable', *extra])
        for case in data['cases']:
            for index, row in enumerate(case['targets'], 1):
                p = case['planar_legs'][index-1] if case['fixed_verified'] else {}
                f = case['formal_legs'][index-1] if case['fixed_verified'] else {}
                values = ([p.get('precision'), f.get('direct')] if args.compact else
                          ['|'.join(case['differences']), '|'.join(case['blockers'])])
                writer.writerow([case['case'], index, row['model'], row['id'], *row['target'], row['available_mm'],
                                 case['static_mm'], row['footprint_ok'], case['fixed_verified'],
                                 (p.get('entry') or {}).get('back_m'), (f.get('entry') or {}).get('back_m'),
                                 p.get('departure'), f.get('departure'), case['runnable'], *values])
    print(f"{report} · {len(data['cases'])} cases · offline only · BLOCKED · no play authorization")
    return 2 if args.require_ready and not data['runnable'] else 0


if __name__ == '__main__':
    raise SystemExit(main())
