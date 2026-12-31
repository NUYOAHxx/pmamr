"""Compile an isolated 2-D rehearsal from the formal Studio course inputs."""
import base64
import hashlib
import io
from PIL import Image
import json
from pathlib import Path
import tempfile
import zlib

from vehicle_core import course
from vehicle_core.model import Pose
from vehicle_core.nav_config import POINT_ARRIVAL, arrival_limits, nav_parameters, navigation_identity
from . import routes, scenes


def project_key(payload):
    """Hash the whole frozen input, including the grid and exact start and target."""
    return hashlib.sha256(json.dumps(payload, sort_keys=True, allow_nan=False).encode()).hexdigest()


def preflight_grid(grid, model, start, stops, clearance):
    """Cheap static readiness checks before the Nav2 planner is started."""
    from math import isfinite
    from vehicle_core.course import Grid
    field = Grid(grid.width, grid.height, grid.resolution, grid.origin, grid.data)
    from .passage import Passage
    passage = None
    checks = []
    points = [('起点', start)] + [(f'终点 {label}', target) for label, target in stops]
    for label, values in points:
        if not all(isfinite(float(v)) for v in values[:3]):
            checks.append(dict(label=label, status='error', message=f'{label}坐标无效'))
            continue
        pose = Pose(*values)
        if not field.footprint_free(pose, model):
            checks.append(dict(label=label, status='error', message=f'{label}被障碍物或地图边界阻挡，请移动起点或终点'))
        elif not field.footprint_free(pose, model, clearance):
            checks.append(dict(label=label, status='warning',
                               message=f'{label}未通过静态净距 > {clearance * 1000:g} mm 检查，建议远离障碍物或减小车体包络'))
        else:
            if label == '起点':
                passage = Passage(field, model, pose, clearance)
            elif passage and passage.blocked(pose):
                checks.append(dict(label=label, status='error', message=label+' · '+passage.warning()))
                continue
            checks.append(dict(label=label, status='ok', message=f'{label}静态净距满足要求'))
    return checks


def compile_fleet(store, draft, stress):
    """Concurrent point-to-point navigation, not a substitute for dispatched patrols."""
    from vehicle_core.traffic import check_sweeps
    plan = draft.fleet_plan
    if not plan or not 2 <= len(plan.jobs) <= 4:
        raise ValueError('多车项目预演需要 2–4 辆车')
    if plan.missing_starts or plan.missing_goals:
        raise ValueError('车队存在未放置的起点或终点')
    if plan.zones or plan.supply or any(plan.routes or []) or (plan.auto and plan.standby):
        raise ValueError('多车点到点预演不能忽略交通区、补给、备用位或巡回路线')
    if plan.auto:
        from vehicle_core.course import SITE
        if store.source(draft.source)[0] != SITE or draft.layout is not None:
            raise ValueError('二维自动通道仅支持 fab_map_true 现场地图的点到点任务')
    members, display, starts, preflight = [], [], {}, []
    for i, job in enumerate(plan.jobs):
        profile = plan.profiles[i].model_dump() if plan.profiles else {}
        single = draft.model_copy(update=dict(profile, mode='single', fleet_plan=None,
            start=job[:3], goal=job[3:6], missing_start=False, missing_goal=False,
            route=None, stops=[], single_goal=True, entry_mm=None, precision_stop=plan.precision_stop))
        view, data, model = compile_project(store, single, stress=stress, fleet_member=True)
        for check in view['preflight']:
            if check['status'] == 'error':
                raise ValueError(f'车 {i+1} · {check["message"]}')
            preflight.append(dict(check, label=f'车 {i+1} · {check["label"]}', message=f'车 {i+1} · {check["message"]}'))
        if i == 0:
            summary, payload, first = view.copy(), data.copy(), model
        elif any(data[k] != payload[k] for k in ('width','height','resolution','origin','cells')):
            raise ValueError('车队地图不一致')
        starts[i] = model.envelope_pose(model.base(Pose(*data['start']))), 0.
        members.append(dict(vehicle=data['vehicle'], settings=data['settings'], start=data['start'],
                            navigation_identity=data['navigation_identity'], precision_stop=plan.precision_stop,
                            target=data['stops'][0][1], station=False, priority=job[6]))
        box, w, h = model.envelope_pose(Pose(0.,0.,0.))
        display.append(dict(study=view.get('study'), precision_stop=plan.precision_stop, settings=data['settings'], model=model.name, start=data['start'], footprint=model.footprint,
                            near_handoff_mm=view.get('near_handoff_mm'),
                            center=[model.center_x, model.center_y], box=[box.x, box.y, 2*w, 2*h],
                            goal_mm=view['goal_mm'], goal_yaw_rad=view['goal_yaw_rad'], terminal=view.get('terminal', False),
                            **data['settings']['navigation']))
    check_sweeps(starts, payload['settings']['clearance_m']['vehicle'])
    stops = [(f'车 {i+1}', m['target']) for i,m in enumerate(members)]
    from vehicle_core.course import Grid
    from vehicle_core.reservations import reserve
    grid = Grid(payload['width'], payload['height'], payload['resolution'], payload['origin'],
                zlib.decompress(base64.b64decode(payload['cells'])))
    bays = [list(point) for point in plan.bays]
    if plan.auto:
        from tools.planar_routes import channel_reservations
        from vehicle_core.recovery import validate_bays
        from types import SimpleNamespace
        from vehicle_core.model import load_model

        gaps = payload['settings']['clearance_m']
        if gaps['static'] < .1 or gaps['vehicle'] < .05:
            raise ValueError('自动通道要求静态净距至少 100 mm，车间净距至少 50 mm')
        if bays:
            cases = {f'robot{i:02}': SimpleNamespace(grid=grid, model=load_model(m['vehicle']),
                                                      settings=m['settings'])
                     for i,m in enumerate(members,1)}
            validate_bays({name:bays for name in cases}, cases)
        channels = dict(version=1, bays=bays, formal_acceptance=False)
        try:
            reservations = channel_reservations(members, grid, bays, evidence=channels)
        except ValueError as exc:
            if str(exc).startswith('No safe pullout'):
                raise ValueError(f'自动通道互锁，请在通道外增设可达的退让位或调整起终点。{exc}') from exc
            raise
        # Bind even unused candidates to the draft used by the start request.
        payload['auto_channel'] = summary['auto_channel'] = channels
    else:
        reservations = reserve(members, grid, bays)
    payload.update(members=members, stops=stops, reservations=reservations, fleet_protocol=2)
    summary.pop('settings', None)
    summary.pop('study', None)
    summary['near_handoff_mm'] = next((m['near_handoff_mm'] for m in display if m['near_handoff_mm']), None)
    summary['reservations'] = reservations
    key = project_key(payload)
    summary.update(members=display, stops=stops, key=key, preflight=preflight)
    return summary, payload, first


def _route_entries(case, path, raw, draft, visits, preferred):
    """Use centre poses throughout. Only the worker converts Nav2 goals to base poses."""
    from vehicle_core.course import FINE_CAPTURE_M
    from vehicle_core.slot import departure, search_free
    from vehicle_core.traffic import parked_vehicles

    gaps = case.settings['clearance_m']
    parked = [m.envelope_pose(base) for m, base in parked_vehicles(case.settings).values()]
    start = case.start
    entries = []
    for i, visit in enumerate(visits):
        target = visit['comparison']['target']
        goal = Pose(*visit['goal_center_map'])
        depart = i + 1 < len(visits)
        # The compiler appends a synthetic home visit to *each* cycle. Its
        # display name and coordinates can also belong to a user-defined stop.
        home = draft.route.return_home and (i+1) % (len(draft.route.ids)+1) == 0
        if home:
            entry = None
        elif 'station_map' in target:
            dock = next(scenes.station_cases(path, raw, [target], dict(
                adaptive_entry=True, entry_distance_m=preferred / 1000), planar=True))
            entry = dict(dock.settings['comparison']['entry_plan'],
                         gate=[dock.nav_goal.x, dock.nav_goal.y, dock.nav_goal.yaw],
                         preferred_mm=preferred)
        else:
            try:
                entry = search_free(case.planning_grid, case.model, goal, preferred, gaps['static'],
                                    start, FINE_CAPTURE_M, automatic=draft.entry_mm is None,
                                    depart=depart, parked=parked, gap=gaps['vehicle'])
            except ValueError as exc:
                raise ValueError(f'第 {i+1} 站 {target["id"]}：{exc}') from exc
        entries.append(entry)
        # Only a nominal start for gate selection. The next path is planned
        # from the measured stop's simulated departure, then checked at exit.
        if depart and entry:
            swivel = Pose(*entry.get('exit_gate', entry['gate']))
            _, start = departure(case.model, swivel, entry['turn_rad'])
        else:
            start = goal
    return entries


def compile_project(store, draft, *, stress=False, study=False, fleet_member=False, _fixed_pivot_replay=False,
                    _legacy_precision_replay=False, _axis_v1_replay=False):
    if study:
        raise ValueError('已取消单独的实验模式，请在当前策略中应用基础模板')
    draft = draft.rehearsal_scope()
    if draft.hybrid_approach and (fleet_member or draft.mode != 'single' or draft.route):
        raise ValueError('进场实验仅支持单车单点预演')
    if draft.straighten_pivot and not draft.align_before_goal:
        raise ValueError('拉直接管前路径需要开启提前对正')
    if draft.align_before_goal:
        from .point_goals import supports_point_entry
        if (draft.mode != 'single' or fleet_member or draft.route or not draft.precision_stop
                or draft.link_grid_goal or draft.hybrid_approach or not supports_point_entry(
                    draft.model, draft.planner, draft.controller, straighten=draft.straighten_pivot)):
            raise ValueError('提前对正需开启单点精停并使用 NavFn。支持 Graceful，差速另支持 MPPI 和 DWB。拉直仅适用于 Graceful')
    if draft.drive_rise_ms and (draft.mode != 'single' or fleet_member):
        raise ValueError('驱动建速扰动仅支持单车二维预演')
    if draft.direction_detour and not draft.direction_checks:
        raise ValueError('尝试绕行前请先绘制单向检查区')
    if draft.direction_checks and (draft.mode != 'single' or fleet_member):
        raise ValueError('单向区检查仅支持单车二维预演，请移除检查区或切回单车')
    if draft.mode == 'fleet':
        return compile_fleet(store, draft, stress)
    if draft.mode != 'single':
        raise ValueError('请在试验中心验证选型矩阵。')
    graceful = draft.controller == 'graceful'
    if draft.vehicle_source == 'supplier' or draft.design_physics is not None:
        raise ValueError('二维预演不能复现厂商资产或关节动力学，请使用 Isaac Sim 验证。')
    with tempfile.TemporaryDirectory() as tmp:
        preferred = draft.station_entry_mm()
        path, raw, plan = store.settings(draft, Path(tmp)/'preview')
        if preferred and not draft.route:
            plan.update(adaptive_entry=True, entry_distance_m=preferred / 1000)
        precision_stop = draft.precision_stop
        if graceful:
            # A station alone does not imply a correction. A gate requires an insertion phase.
            gate = bool(plan and preferred)
            if precision_stop is None:
                precision_stop = gate
        entries = []
        station_flags = [False]
        if draft.route:
            visits = []
            case, _ = routes.single(path, raw, draft, plan, None, visits=visits)
            station_flags = ['station_map' in v['comparison']['target'] for v in visits]
            stops = [(v['comparison']['target']['id'], v['goal_center_map']) for v in visits]
            if preferred:
                entries = _route_entries(case, path, raw, draft, visits, preferred)
        elif plan:
            targets = plan.pop('targets')
            if len(targets)*draft.station_repeats > 40:
                raise ValueError('单批项目预演最多 40 段，请减少工位或重复次数')
            if preferred and draft.entry_mm is None and any('goal_center_map' in t for t in targets):
                # Automatic machine entry must not force independent free
                # points through the same gate. Explicit batch settings apply to all.
                cases = [next(scenes.station_cases(path, raw, [t], plan if 'station_map' in t else {}, planar=True))
                         for t in targets]
            else:
                cases = list(scenes.station_cases(path, raw, targets, plan, planar=True, reset_free=True))
            case = cases[0]
            station_flags = ['station_map' in c.settings['comparison']['target']
                             for c in cases for _ in range(draft.station_repeats)]
            if plan.get('adaptive_entry'):
                entries = [dict(c.settings['comparison']['entry_plan'],
                                gate=[c.nav_goal.x,c.nav_goal.y,c.nav_goal.yaw],
                                preferred_mm=preferred) if 'entry_plan' in c.settings['comparison'] else None
                           for c in cases for _ in range(draft.station_repeats)]
            stops = [(c.settings['comparison']['target']['id'], c.settings['goal_center_map'])
                     for c in cases for _ in range(draft.station_repeats)]
        else:
            from .usd_slice import point_case
            case = point_case(path, raw)
            stops = [('地图终点', raw['goal_center_map'])]
        if not 1 <= len(stops) <= 40:
            raise ValueError('项目预演需要 1–40 个任务段')
        model = case.model
        if model.design.mounted_navigation or model.name == 'carter':
            raise ValueError('当前预演不支持双扫描器闭环或外部标定资产，不会替换为参考底盘。')
        grid = case.planning_grid
        if len(grid.data) > 16000000:
            raise ValueError('预演地图超过 1600 万格，请使用 Isaac Sim 验证')
        settings = {k:case.settings[k] for k in ('clearance_m','navigation','nav_tuning','low_rtf','inflation_m','parked') if k in case.settings}
        # Use the same resolved checker as navigation_preview, including stations.
        profile = None
        if not fleet_member or precision_stop:
            if not entries and not any(station_flags):
                profile = draft.arrival_profile()
            options = draft.planar_options(model, resolution=grid.resolution)
            if _legacy_precision_replay or _axis_v1_replay:
                for key in draft.precision_handoff(model):
                    options[key] = draft.nav_tuning.get(key, {'goal_xy_m': .000005, 'goal_yaw_rad': .00004}[key])
                for key in ('path_xy_reserve_m', 'path_yaw_reserve_rad'):
                    if key not in draft.nav_tuning:
                        options.pop(key, None)
            if _legacy_precision_replay and precision_stop and draft.controller == 'nmpc':
                options = draft.navigation_options(resolution=grid.resolution)
            settings['nav_tuning'] = case.settings['nav_tuning'] = options
        if draft.hybrid_approach and (entries or any(station_flags) or len(stops) != 1):
            raise ValueError('进场实验不能替换工位或已有接管点')
        if draft.hybrid_approach in ('corridor', 'turn'):
            from .point_goals import approach_gate
            approach = approach_gate(draft.hybrid_approach, grid, model, Pose(*stops[0][1]),
                                     settings['clearance_m']['static'], Pose(*raw['start_center_map']), precision_stop)
            if not approach:
                raise ValueError('目标附近未找到同时满足转向扫掠和直线进场净距的朝向')
            if precision_stop:
                entries = [approach]
        if draft.align_before_goal:
            from .point_goals import point_entry
            if plan or entries or any(station_flags) or len(stops) != 1:
                raise ValueError('提前对正不适用于工位任务')
            # The controller may start its final rotation anywhere inside its
            # handoff window. Historical slice exports keep their frozen rule.
            pivot_handoff = 0. if _fixed_pivot_replay else settings['nav_tuning'].get('goal_xy_m', 0.)
            alignment, gate = point_entry(grid, model, Pose(*stops[0][1]), settings['clearance_m']['static'],
                                          Pose(*raw['start_center_map']), handoff_m=pivot_handoff)
            if gate:
                entries = [gate]
        if graceful:
            settings['planar_profile'] = 'graceful-v1'
        snapshot = nav_parameters(case)
        identity = navigation_identity(model, snapshot, case.robot)
        params = snapshot['controller_server']['ros__parameters']
        automatic_entry = False
        if (precision_stop and not _legacy_precision_replay and not fleet_member and not draft.route
                and (draft.single_goal or not draft.stops) and not entries
                and not draft.hybrid_approach and not draft.align_before_goal and not any(station_flags)
                and len(stops) == 1):
            from .point_goals import precision_entry
            handoff = options.get('goal_xy_m', params['goal_checker']['xy_goal_tolerance'])
            gate = precision_entry(grid, model, Pose(*stops[0][1]), settings['clearance_m']['static'],
                                   Pose(*raw['start_center_map']), handoff, legacy=_axis_v1_replay)
            if gate:
                entries = [gate]
                automatic_entry = True
        follow = params['FollowPath']
        terminal = bool(str(follow.get('plugin', '')).startswith('mrp_terminal::')
                        and float(follow.get('terminal_range', 0)) > 0)
        # A reproducible sensitivity test, not a measured device specification.
        disturbance = dict(sigma_mm=10, delay_ms=100, loss_pct=5, seed=42) if stress else None
        continuous_terminal = bool(draft.platform_continuous and profile == POINT_ARRIVAL
                                   and (options.get('terminal_range_m') or options.get('rpp_center_budget')))
        data = dict(navigation_identity=identity, station_flags=station_flags, disturbance=disturbance, vehicle=raw['vehicle'], settings=settings, start=raw['start_center_map'],
                    stops=stops, entries=entries, continuous=bool(draft.route), continuous_terminal=continuous_terminal, precision_stop=precision_stop,
                    width=grid.width, height=grid.height, origin=grid.origin, resolution=grid.resolution,
                    cells=base64.b64encode(zlib.compress(grid.data, 1)).decode('ascii'))
        if draft.hybrid_approach in ('corridor', 'turn'):
            if precision_stop:
                data['point_alignment'] = approach['strategy']
            else:
                data['controller_turn'] = approach
        # Explicit path edits, traffic reservations and preplanned exits need the path action.
        if (not fleet_member and not draft.route and not automatic_entry and not graceful
                and not draft.direction_checks and not draft.hybrid_approach and not draft.align_before_goal
                and not draft.link_grid_goal and draft.planner != 'lattice'
                and store.sources[draft.source][0] == course.SITE):
            data['navigation_tree'] = hashlib.sha256(course.formal_tree(settings).encode()).hexdigest()
        if automatic_entry:
            data['point_alignment'] = 'auto-axis-v1' if _axis_v1_replay else 'auto-axis-v2'
        if draft.align_before_goal:
            data['point_alignment'] = alignment
            if pivot_handoff:
                data['pivot_handoff_m'] = pivot_handoff
            if draft.straighten_pivot and gate:
                data['straighten_pivot'] = 'sharp-v1'
        if profile:
            data['arrival_profile'] = profile
        if draft.link_grid_goal:
            plugin = snapshot['planner_server']['ros__parameters']['GridBased']['plugin']
            if (not profile or precision_stop or plugin != 'nav2_smac_planner::SmacPlanner2D'):
                raise ValueError('补齐栅格末段仅适用于关闭精停的单车 Smac 2D 普通单点预演')
            data['link_grid_goal'] = True
        if draft.drive_rise_ms:
            data['drive_rise_ms'] = draft.drive_rise_ms
        if draft.direction_detour:
            data['direction_detour'] = True
        if draft.direction_checks:
            data['direction_checks'] = [z.model_dump(mode='json') for z in draft.direction_checks]
        if draft.hybrid_approach == 'handoff':
            data['strict_handoff'] = True
        key = project_key(data)
        a_xy, a_yaw = arrival_limits(profile)
        summary = dict(key=key, navigation_identity=identity, arrival_profile=profile,
                       arrival_mm=a_xy*1000, arrival_yaw_rad=a_yaw,
                       planner=snapshot['planner_server']['ros__parameters']['GridBased'], disturbance=disturbance, model=model.name, footprint=model.footprint, start=data['start'],
                       stops=stops, entries=entries, continuous=data['continuous'], station_flags=station_flags,
                       precision_stop=precision_stop, width=grid.width,height=grid.height,
                       origin=grid.origin,resolution=grid.resolution, forward=model.forward,
                       goal_mm=params['goal_checker']['xy_goal_tolerance']*1000,
                       goal_yaw_rad=params['goal_checker']['yaw_goal_tolerance'],
                       stopped='trans_stopped_velocity' in params['goal_checker'], terminal=terminal)
        if precision_stop and not profile and not data.get('strict_handoff'):
            from tools.planar_handoff import eligible, FINE_CAPTURE_M
            if any(eligible(flag, entries[i] if entries else None, draft.controller, settings['nav_tuning'])
                   for i, flag in enumerate(station_flags)):
                summary['near_handoff_mm'] = FINE_CAPTURE_M * 1000
        summary.update(settings=settings, static_clearance_m=settings['clearance_m']['static'], center=[model.center_x, model.center_y],
                       preflight=preflight_grid(grid, model, data['start'], stops, settings['clearance_m']['static']))
        if not fleet_member and len(stops) == 1 and not any(station_flags):
            local = snapshot['local_costmap']['local_costmap']['ros__parameters']
            cell = local['resolution']
            margin = summary['static_clearance_m']
            if cell > grid.resolution:
                # A coarse local grid can consume the last few mm at a valid pose.
                # This is a static warning, never a collision or passage verdict.
                available = grid.available_margin(Pose(*stops[0][1]), model, margin + cell)
                if available is not None and margin <= available < margin + cell:
                    summary['local_grid_risk'] = dict(cell_m=cell, spare_m=available-margin,
                        can_match=grid.resolution in (.01, .025, .05) and
                        max(local['width'], local['height'])/grid.resolution <= 1500)
        if graceful and not fleet_member and len(stops) == 1 and not any(station_flags):
            from .point_goals import initial_turn_conflicts
            if (model.name == 'differential' and draft.planner == 'smac' and not draft.route
                    and settings['nav_tuning'].get('hybrid_forward') == 1):
                from .point_goals import forward_access
                access = forward_access(grid, model, Pose(*data['start']), Pose(*stops[0][1]), margin)
                if access:
                    summary['forward_access'] = access
            limits = initial_turn_conflicts(grid, model, Pose(*data['start']), summary['static_clearance_m'])
            if limits:
                summary['initial_turn_conflicts'] = limits
            if (model.name == 'differential' and draft.planner == 'smac' and not draft.route
                    and settings['nav_tuning'].get('hybrid_forward') == 1
                    and 'minimum_turning_radius' not in draft.nav_tuning):
                from .point_goals import departure_radius_advice
                advice = departure_radius_advice(grid, model, Pose(*data['start']), Pose(*stops[0][1]),
                                                 margin, summary['planner']['minimum_turning_radius'])
                if advice:
                    summary['departure_radius_advice'] = advice
        if draft.hybrid_approach:
            summary['hybrid_approach'] = draft.hybrid_approach
            if 'controller_turn' in data:
                summary['controller_turn'] = data['controller_turn']
        elif (graceful and not fleet_member and not entries and not any(station_flags)
              and model.name == 'differential' and draft.planner == 'smac' and len(stops) == 1
              and not draft.route and not draft.align_before_goal and not draft.link_grid_goal):
            from .point_goals import approach_advice
            # Only offer settings that can be compiled on this exact draft.
            try:
                draft.model_copy(update={'hybrid_approach': 'corridor'}).planar_options(model)
            except ValueError:
                pass
            else:
                hint = approach_advice(grid, model, Pose(*stops[0][1]), margin, Pose(*data['start']),
                                       summary['planner']['minimum_turning_radius'], precision=bool(precision_stop))
                # Handoff thresholds can't help a planner leave the start or
                # approach a wall. Keep alternate, swept arrival headings.
                access = summary.get('forward_access')
                if not access or (not access['start_short'] and hint['mode'] in ('corridor', 'turn')):
                    summary['approach_advice'] = hint
        if 'point_alignment' in data:
            summary['point_alignment'] = data['point_alignment']
        if draft.link_grid_goal:
            summary['link_grid_goal'] = True
        if draft.drive_rise_ms:
            summary['drive_rise_ms'] = draft.drive_rise_ms
        if draft.direction_detour:
            summary['direction_detour'] = True
        if draft.direction_checks:
            summary['direction_checks'] = data['direction_checks']
        if entries and precision_stop is False:
            summary['preflight'].append(dict(label='切入接管点', status='error',
                                             message='请开启到站精停才能验收工位终点'))
        if graceful:
            summary['study'] = dict(controller=params['FollowPath'], hz=params['controller_frequency'],
                                    checker=params['goal_checker'], sample_gap_m=1.2*params['goal_checker']['xy_goal_tolerance'])
        im = Image.frombytes('L', (grid.width,grid.height), grid.data).transpose(Image.Transpose.FLIP_TOP_BOTTOM)
        im = im.point(lambda v: 246 if v==1 else 66 if v==101 else 158)
        im.thumbnail((1600,1600))
        buf = io.BytesIO()
        im.save(buf, 'PNG')
        summary['image'] = 'data:image/png;base64,'+base64.b64encode(buf.getvalue()).decode()
        return summary, data, model
