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
from vehicle_core.nav_config import nav_parameters
from . import routes, scenes


def preflight_grid(grid, model, start, stops, clearance):
    """Cheap static readiness checks before the Nav2 planner is started."""
    from math import isfinite
    from vehicle_core.course import Grid
    from vehicle_core.model import Pose
    field = Grid(grid.width, grid.height, grid.resolution, grid.origin, grid.data)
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
                               message=f'{label}静态净距不足 {clearance * 1000:g} mm，建议远离障碍物或减小车体包络'))
        else:
            checks.append(dict(label=label, status='ok', message=f'{label}静态净距满足要求'))
    return checks


def compile_fleet(store, draft, stress):
    """Concurrent point-to-point navigation, not a substitute for dispatched patrols."""
    from vehicle_core.model import Pose
    from vehicle_core.traffic import check_sweeps
    plan = draft.fleet_plan
    if not plan or not 2 <= len(plan.jobs) <= 4:
        raise ValueError('多车项目预演需要 2–4 辆车')
    if plan.missing_starts or plan.missing_goals:
        raise ValueError('车队存在未放置的起点或终点')
    if plan.auto or plan.zones or plan.supply or any(plan.routes or []):
        raise ValueError('多车项目预演只支持点到点预约，不能忽略交通区、自动通道、补给或巡回路线')
    members, display, starts = [], [], {}
    for i, job in enumerate(plan.jobs):
        profile = plan.profiles[i].model_dump() if plan.profiles else {}
        single = draft.model_copy(update=dict(profile, mode='single', fleet_plan=None,
            start=job[:3], goal=job[3:6], missing_start=False, missing_goal=False,
            route=None, stops=[], single_goal=True, entry_mm=None))
        view, data, model = compile_project(store, single, stress=stress)
        if i == 0:
            summary, payload, first = view.copy(), data.copy(), model
        elif any(data[k] != payload[k] for k in ('width','height','resolution','origin','cells')):
            raise ValueError('车队地图不一致')
        starts[i] = model.envelope_pose(model.base(Pose(*data['start']))), 0.
        members.append(dict(vehicle=data['vehicle'], settings=data['settings'], start=data['start'],
                            target=data['stops'][0][1], station=False, priority=job[6]))
        box, w, h = model.envelope_pose(Pose(0.,0.,0.))
        display.append(dict(study=view.get('study'), settings=data['settings'], model=model.name, start=data['start'], footprint=model.footprint,
                            center=[model.center_x, model.center_y], box=[box.x, box.y, 2*w, 2*h],
                            goal_mm=view['goal_mm'], terminal=view.get('terminal', False),
                            **data['settings']['navigation']))
    check_sweeps(starts, payload['settings']['clearance_m']['vehicle'])
    stops = [(f'车 {i+1}', m['target']) for i,m in enumerate(members)]
    from vehicle_core.course import Grid
    from vehicle_core.reservations import reserve
    grid = Grid(payload['width'], payload['height'], payload['resolution'], payload['origin'],
                zlib.decompress(base64.b64decode(payload['cells'])))
    reservations = reserve(members, grid, [list(point) for point in plan.bays])
    payload.update(members=members, stops=stops, reservations=reservations)
    summary.pop('settings', None)
    summary.pop('study', None)
    summary['reservations'] = reservations
    key = hashlib.sha256(json.dumps(payload, sort_keys=True,allow_nan=False).encode()).hexdigest()
    summary.update(members=display, stops=stops, key=key)
    return summary, payload, first


def compile_project(store, draft, *, stress=False, study=False):
    if study:
        raise ValueError('已取消单独的实验模式，请在当前策略中应用基础模板')
    if draft.mode == 'fleet':
        return compile_fleet(store, draft, stress)
    if draft.mode != 'single':
        raise ValueError('请在试验中心验证选型矩阵。')
    graceful = draft.controller == 'graceful'
    if graceful and (draft.route or (draft.stops and not draft.single_goal) or draft.entry_mm):
        raise ValueError('Graceful 仅限二维点到点任务')
    if draft.vehicle_source == 'supplier' or draft.design_physics is not None:
        raise ValueError('二维预演不能复现厂商资产或关节动力学，请使用 Isaac Sim 验证。')
    with tempfile.TemporaryDirectory() as tmp:
        path, raw, plan = store.settings(draft, Path(tmp)/'preview')
        entries = []
        station_flags = [False]
        if draft.route:
            visits = []
            case, _ = routes.single(path, raw, draft, plan, None, visits=visits)
            station_flags = ['station_map' in v['comparison']['target'] for v in visits]
            stops = [(v['comparison']['target']['id'], v['goal_center_map']) for v in visits]
        elif plan:
            targets = plan.pop('targets')
            if len(targets)*draft.station_repeats > 40:
                raise ValueError('单批项目预演最多 40 段，请减少工位或重复次数')
            cases = list(scenes.station_cases(path, raw, targets, plan))
            case = cases[0]
            station_flags = ['station_map' in c.settings['comparison']['target']
                             for c in cases for _ in range(draft.station_repeats)]
            if plan.get('adaptive_entry'):
                entries = [dict(c.settings['comparison']['entry_plan'],
                                gate=[c.nav_goal.x,c.nav_goal.y,c.nav_goal.yaw],
                                preferred_mm=draft.entry_mm)
                           for c in cases for _ in range(draft.station_repeats)]
            stops = [(c.settings['comparison']['target']['id'], c.settings['goal_center_map'])
                     for c in cases for _ in range(draft.station_repeats)]
        else:
            case = course.load_case(path, raw)
            stops = [('地图终点', raw['goal_center_map'])]
        if not 1 <= len(stops) <= 40:
            raise ValueError('项目预演需要 1–40 个任务段')
        model = case.model
        if model.design.mounted_navigation or model.name == 'carter':
            raise ValueError('当前预演不支持双扫描器闭环或外部标定资产，不会替换为参考底盘。')
        grid = case.planning_grid
        if len(grid.data) > 16000000:
            raise ValueError('预演地图超过 1600 万格，请使用 Isaac Sim 验证')
        settings = {k:case.settings[k] for k in ('clearance_m','navigation','nav_tuning','low_rtf') if k in case.settings}
        if graceful:
            if entries or any(station_flags) or len(stops) != 1:
                raise ValueError('Graceful 不适用于工位或多段任务')
            settings['planar_profile'] = 'graceful-v1'
        params = nav_parameters(case)['controller_server']['ros__parameters']
        follow = params['FollowPath']
        terminal = bool(str(follow.get('plugin', '')).startswith('mrp_terminal::')
                        and float(follow.get('terminal_range', 0)) > 0)
        # A reproducible sensitivity test, not a measured device specification.
        disturbance = dict(sigma_mm=10, delay_ms=100, loss_pct=5, seed=42) if stress else None
        data = dict(station_flags=station_flags, disturbance=disturbance, vehicle=raw['vehicle'], settings=settings, start=raw['start_center_map'],
                    stops=stops, entries=entries, continuous=bool(draft.route), precision_stop=draft.precision_stop,
                    width=grid.width, height=grid.height, origin=grid.origin, resolution=grid.resolution,
                    cells=base64.b64encode(zlib.compress(grid.data, 1)).decode('ascii'))
        key = hashlib.sha256(json.dumps(data, sort_keys=True,allow_nan=False).encode()).hexdigest()
        summary = dict(key=key, disturbance=disturbance, model=model.name, footprint=model.footprint, start=data['start'],
                       stops=stops, entries=entries, continuous=data['continuous'], station_flags=station_flags,
                       precision_stop=draft.precision_stop, width=grid.width,height=grid.height,
                       origin=grid.origin,resolution=grid.resolution, forward=model.forward,
                       goal_mm=params['goal_checker']['xy_goal_tolerance']*1000,
                       stopped='trans_stopped_velocity' in params['goal_checker'], terminal=terminal)
        summary.update(settings=settings, static_clearance_m=settings['clearance_m']['static'], center=[model.center_x, model.center_y],
                       preflight=preflight_grid(grid, model, data['start'], stops, settings['clearance_m']['static']))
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
