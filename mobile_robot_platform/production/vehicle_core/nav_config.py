"""Generate the Nav2 Jazzy parameter snapshot from the vehicle instance."""
import json
from copy import deepcopy
from math import ceil, hypot, isfinite, radians
from pathlib import Path

from vehicle_core.nav_fields import EXTRA, BINDINGS, PLANNER, CONTROL
from vehicle_core.perception import SCAN_RANGE_MAX, SCAN_RANGE_MIN, SCAN_COUNT, SCAN_PERIOD_STEPS, scan_heights

NAV_TOPIC = 'cmd_vel'
NAV_XY_M = 0.10
CAPTURE_M = .2
# The precision stage and old, unversioned evidence keep the original contract.
LEGACY_POINT = 'point-3mm-v1'
POINT_ARRIVAL = 'point-1mm-v2'
POINT_PROFILES = (LEGACY_POINT, POINT_ARRIVAL)
POINT_XY_M = .001
POINT_YAW_RAD = radians(1.)
HANDOFF_XY_M = .003
HANDOFF_YAW_RAD = radians(3.)
GOAL_XY_M = 0.00001
GOAL_YAW_RAD = radians(0.01)
PLANNING_SCAN = 'planning_scan'
SCENE_SCAN = 'scene_scan'


def separate_obstacles(settings):
    return 'fleet' in settings or bool(settings.get('parked'))
NAV_PUBLISHER = 'collision_monitor'
NAV_TYPE = 'geometry_msgs/msg/TwistStamped'

# Preserve existing draft IDs and the default benchmark matrix. 'smac' means
# Hybrid on differential vehicles and 2D on holonomic vehicles, as before.
DEFAULT_PLANNERS = ('navfn', 'smac')
PLANNER_PACKAGES = {'navfn': 'nav2_navfn_planner', 'smac': 'nav2_smac_planner',
                    'smac2d': 'nav2_smac_planner', 'lattice': 'nav2_smac_planner'}


def planner_family(planner):
    return 'smac' if planner == 'smac2d' else planner
CONTROLLER_PACKAGES = {'dwb': 'dwb_core', 'mppi': 'nav2_mppi_controller',
                       'rpp': 'nav2_regulated_pure_pursuit_controller',
                       'nmpc': 'mrp_terminal'}

# State Lattice control sets shipped with Nav2 Jazzy.  The files are copied into
# the repository so the container (cwd /check) and host use the same primitives.
LATTICE_FILES = {'diff': 'configs/nav2/lattice/diff/output.json',
                 'omni': 'configs/nav2/lattice/omni/output.json'}


def lattice_kind(model):
    """Select the control set matching the chassis kinematics."""
    return 'omni' if getattr(model, 'name', model) in ('mecanum', 'orthogonal_omni') else 'diff'


def lattice_filepath(model, resolution=None):
    kind = lattice_kind(model)
    if resolution is not None:
        for mm in (10, 25, 50):
            if abs(resolution - mm / 1000) < 1e-8:
                return LATTICE_FILES[kind] if mm == 50 else f'configs/nav2/lattice/{kind}_{mm}mm/output.json'
        raise ValueError(f'{kind} State Lattice 缺少 {resolution:g} m/格的运动基元，请使用 Smac 2D 或生成匹配基元')
    return LATTICE_FILES[kind]


def navigation_selection(settings, model):
    choice = settings.get('navigation', {})
    if not isinstance(choice, dict) or choice.keys() - {'planner', 'controller'}:
        raise ValueError('navigation must contain only planner and controller')
    planner, controller = choice.get('planner', 'navfn'), choice.get('controller', 'dwb')
    if not isinstance(planner, str) or planner not in PLANNER_PACKAGES:
        raise ValueError('navigation.planner must be navfn, smac, smac2d or lattice')
    if not isinstance(controller, str) or controller not in (*CONTROLLER_PACKAGES, 'graceful'):
        raise ValueError('navigation.controller must be dwb, mppi, rpp, nmpc or graceful')
    if controller == 'graceful' and getattr(model, 'name', '') == 'carter':
        raise ValueError('Graceful 仅支持参考底盘')
    if controller == 'rpp' and model.holonomic:
        raise ValueError('RPP does not command lateral motion; use MPPI or DWB for holonomic vehicles')
    if controller == 'nmpc' and getattr(model, 'name', '') != 'dual_steer':
        raise ValueError('NMPC is reserved for dual-steer vehicles')
    return {'planner': planner, 'controller': controller}


# Production presets are distinct from Studio single-point experiments.
# Graceful requires forward motion and turning only. DWB and MPPI can use
# lateral motion on holonomic chassis. NMPC is specific to dual steering.
DEFAULT_TRAVEL_MODE = 0
_AXIS_NOTE = '直道车头向前，允许倒车与横移'
_GRACEFUL_NOTE = '仅二维预演 · 导航仅前进与转向，禁止横移'
_PRECISION_MPPI = dict(terminal_range_m=CAPTURE_M, goal_stopped=1, goal_xy_m=GOAL_XY_M,
                       goal_yaw_rad=GOAL_YAW_RAD, local_resolution_m=.01,
                       navfn_final_heading=0, mppi_goal_weight=15., mppi_cost_weight=.5)


def _omni_strategies():
    return [
        dict(planner='lattice', controller='mppi', name='State Lattice Omni + MPPI Omni',
             role='recommended', default=True, docking='三轴位姿 P',
             note=_AXIS_NOTE + ' · 对接三轴位姿 P',
             nav_tuning=dict(_PRECISION_MPPI, travel_mode=DEFAULT_TRAVEL_MODE)),
        dict(planner='smac', controller='mppi', name='Smac 2D + MPPI', role='alternative',
             note=_AXIS_NOTE + ' · 动态避障', nav_tuning=dict(travel_mode=DEFAULT_TRAVEL_MODE)),
        dict(planner='smac', controller='dwb', name='Smac 2D + DWB', role='alternative',
             note=_AXIS_NOTE + ' · 可调轨迹评分', nav_tuning=dict(travel_mode=DEFAULT_TRAVEL_MODE)),
        dict(planner='navfn', controller='dwb', name='NavFn + DWB', role='baseline',
             note=_AXIS_NOTE + ' · 低算力基线', nav_tuning=dict(travel_mode=DEFAULT_TRAVEL_MODE)),
        dict(planner='navfn', controller='mppi', name='NavFn + MPPI', role='alternative',
             note=_AXIS_NOTE + ' · 全局势场 + 优化控制', nav_tuning=dict(travel_mode=DEFAULT_TRAVEL_MODE)),
        dict(planner='smac', controller='graceful', name='Smac Hybrid + Graceful', role='experimental',
             note=_GRACEFUL_NOTE, nav_tuning={'travel_mode': 2}),
    ]


STRATEGY_CATALOG = {
    'differential': [
        dict(planner='lattice', controller='mppi', name='State Lattice Diff + MPPI DiffDrive',
             role='recommended', default=True, docking='到站精停',
             note='Nav2 官方 Smac State Lattice Diff · MPPI DiffDrive · 可追加到站精停',
             nav_tuning={}),
        dict(planner='smac2d', controller='mppi', name='Smac 2D + MPPI', role='alternative',
             note='差速二维规划 · 动态避障'),
        dict(planner='smac2d', controller='rpp', name='Smac 2D + RPP', role='alternative',
             note='差速二维规划 · 路径跟踪'),
        dict(planner='smac', controller='mppi', name='Smac Hybrid + MPPI', role='alternative',
             note='动态避障 · 差速备选'),
        dict(planner='smac', controller='rpp', name='Smac Hybrid + RPP', role='alternative',
             note='仅前进 · 到站原地对正', nav_tuning=dict(hybrid_forward=1)),
        dict(planner='navfn', controller='dwb', name='NavFn + DWB', role='baseline',
             note='低算力稳定基线'),
        dict(planner='smac', controller='dwb', name='Smac Hybrid + DWB', role='alternative',
             note='动态避障 · 可调权重'),
        dict(planner='navfn', controller='mppi', name='NavFn + MPPI', role='alternative',
             note='全局势场 + 优化控制'),
        dict(planner='navfn', controller='rpp', name='NavFn + RPP', role='alternative',
             note='路径跟随对照'),
        dict(planner='smac', controller='graceful', name='Smac Hybrid + Graceful', role='experimental',
             point_default=True, note='二维单车点到点'),
    ],
    'carter': [
        dict(planner='lattice', controller='mppi', name='State Lattice Diff + MPPI DiffDrive',
             role='recommended', default=True, docking='非线性位姿控制',
             note='State Lattice Diff 全局规划 · MPPI DiffDrive 局部控制 · 对接非线性位姿控制',
             nav_tuning=dict(_PRECISION_MPPI)),
        dict(planner='smac', controller='mppi', name='Smac Hybrid + MPPI', role='alternative',
             note='动态避障 · 差速备选'),
        dict(planner='smac', controller='rpp', name='Smac Hybrid + RPP', role='alternative',
             note='精确路径跟随 · 窄通道与工位'),
        dict(planner='navfn', controller='dwb', name='NavFn + DWB', role='baseline',
             note='低算力稳定基线'),
        dict(planner='smac', controller='dwb', name='Smac Hybrid + DWB', role='alternative',
             note='动态避障 · 可调权重'),
        dict(planner='navfn', controller='mppi', name='NavFn + MPPI', role='alternative',
             note='全局势场 + 优化控制'),
        dict(planner='navfn', controller='rpp', name='NavFn + RPP', role='alternative',
             note='路径跟随对照'),
    ],
    'mecanum': _omni_strategies(),
    'orthogonal_omni': _omni_strategies(),
    'dual_steer': [
        dict(planner='lattice', controller='nmpc', name='State Lattice + NMPC',
             role='recommended', default=True, docking='NMPC / 低速对正 + 舵轮控制',
             note=_AXIS_NOTE + ' · NMPC 路径跟踪与精确对接 · 舵轮控制（角度/速率约束）',
             nav_tuning=dict(travel_mode=DEFAULT_TRAVEL_MODE)),
        dict(planner='smac', controller='graceful', name='Smac Hybrid + Graceful', role='experimental',
             note=_GRACEFUL_NOTE, nav_tuning={'travel_mode': 2}),
    ],
}

def strategy_catalog(model):
    """Return a fresh copy of the curated combinations for a chassis."""
    name = getattr(model, 'name', model)
    entries = STRATEGY_CATALOG.get(name)
    if entries is None:
        entries = STRATEGY_CATALOG['differential' if not getattr(model, 'holonomic', False) else 'mecanum']
    result = deepcopy(entries)
    for item in result:
        if item['controller'] == 'graceful' and name in ('differential', 'dual_steer', 'mecanum', 'orthogonal_omni'):
            from .model import MODELS
            item.update(graceful_profile(MODELS[name]))
            item['note'] = ('二维 GT 单点 · 仅前进 · 末段沿原路径加密 · 不支持正式运行'
                            if item.get('point_default') else _GRACEFUL_NOTE + ' · 末段按需采样')
    return result


def point_strategies(model):
    """Studio's single-point experiments. Keep these out of production YAML and routes."""
    name = model.name
    if name == 'carter':
        return []
    diff = name == 'differential'
    presets = {(s['planner'], s['controller']): s for s in strategy_catalog(model)}
    planners = {'smac': 'Smac Hybrid' if diff else 'Smac 2D', 'navfn': 'NavFn',
                'lattice': 'State Lattice Omni' if lattice_kind(model) == 'omni' else 'State Lattice Diff',
                'smac2d': 'Smac 2D'}
    controllers = ['graceful', 'mppi', 'dwb']
    if diff:
        controllers.append('rpp')
    if name == 'dual_steer':
        controllers.append('nmpc')
    result = []
    for controller in controllers:
        for planner, label in planners.items():
            if not diff and planner == 'smac2d' and controller != 'graceful':
                continue  # The 'smac' entry already selects Smac 2D in this case.
            preset = presets.get((planner, controller), {})
            options = dict(preset.get('nav_tuning', {}))
            staged = True
            # The official lattice may return a quantized heading. Its controller
            # must not try to drive to a different, silently substituted path end.
            if not diff and planner == 'lattice' and controller == 'mppi':
                options = {}
            if controller == 'graceful':
                options = graceful_profile(model)['nav_tuning']
                # The steering modules need more distance to slow and align.
                options.update(graceful_max_m=.45, graceful_slowdown_m=.32)
                if planner == 'smac':
                    label = 'Smac Hybrid'
                    # FAB GT point and gate trials. Keep the vehicle's acceleration and
                    # angular rate limits independent from this planner preference.
                    options.update(angle_quantization_bins=360)
                    staged = False
                else:
                    for key in ('angle_quantization_bins', 'minimum_turning_radius', 'hybrid_forward'):
                        options.pop(key, None)
                    staged = planner == 'lattice' or (diff and planner == 'smac2d')
                    if staged:
                        options.pop('goal_xy_m', None)
                        options.pop('goal_yaw_rad', None)
                    # The last path segment can be oblique to the requested heading.
                    # Slow earlier before the controller switches to in-place rotation.
                    options.update(graceful_final_rotation=1, graceful_slowdown_m=.32)
                note = _GRACEFUL_NOTE + ' · 路径末段采样'
            elif controller == 'nmpc':
                note = '自研 NMPC · 含舵轮约束及低速对正'
                staged = False
            elif options.get('terminal_range_m'):
                note = 'MPPI 巡航 + 平台三轴比例控制'
                staged = False
            elif controller == 'mppi':
                options.update(mppi_goal_weight=35., mppi_goal_angle_weight=7., mppi_temperature=.16,
                               mppi_iterations=2, mppi_cost_weight=.5, mppi_goal_angle_distance=.08 if diff else .12)
                if diff:
                    options.update(goal_linear_mps=.01, goal_angular_rps=.02)
                else:
                    if name == 'dual_steer' and planner in ('navfn', 'smac'):
                        options.update(mppi_goal_weight=25., mppi_goal_angle_distance=.08,
                                       mppi_iterations=1, mppi_temperature=.18)
                    if planner == 'navfn':
                        # Orient before the footprint reaches a station throat.
                        options['mppi_goal_angle_distance'] = 1.
                note = '差速预测控制' if diff else '预测控制'
            elif controller == 'dwb':
                if diff:
                    options.update(dwb_goal_forward_m=.02, dwb_path_forward_m=.02, dwb_goal_dist_scale=42., dwb_forward_ratio=.65)
                else:
                    options.update(dwb_forward_ratio=.5, dwb_goal_dist_scale=36., dwb_obstacle_scale=.12,
                                   dwb_goal_forward_m=.05, dwb_path_forward_m=.05)
                note = '速度采样'
            else:
                note = '沿路径跟踪 · 到点转向'
            if model.holonomic and controller != 'graceful':
                options['travel_mode'] = DEFAULT_TRAVEL_MODE
                note = _AXIS_NOTE + ' · ' + note
            options.pop('local_resolution_m', None)
            if planner == 'navfn':
                options.pop('max_planning_time', None)
            primary = bool(preset.get('point_default') if diff else preset.get('default'))
            if not diff:
                primary = planner == 'navfn' and controller == ('nmpc' if model.steering else 'mppi')
            if planner == 'lattice':
                note = '官方规划 · 终点航向离散 · ' + note
            result.append(dict(planner=planner, controller=controller, name=f'{label} + {"Graceful" if controller == "graceful" else controller.upper()}',
                               point_default=primary, precision_stop=staged, nav_tuning=options,
                               role='recommended' if primary else 'experimental' if controller == 'graceful' else 'alternative',
                               note=note + (' · 建议追加精停' if staged else ' · 预设关闭追加精停')))
    return result


def station_strategies(model, *, baseline=False):
    """Explicit Studio gate trials. Navigation ends at the gate, before insertion."""
    entries = point_strategies(model)
    for item in entries:
        planner, controller = item['planner'], item['controller']
        options = item['nav_tuning']
        if controller == 'graceful' and planner == 'smac' and not model.steering:
            # Gate trials retain their independently measured approach profile.
            options['graceful_slowdown_m'] = .18
        if item['precision_stop'] and controller != 'graceful':
            options.update(goal_xy_m=.05, goal_yaw_rad=.08)
        if not baseline:
            if model.name == 'differential' and planner == 'navfn' and controller == 'rpp':
                # Keep the original 0.6 m horizon at cruise and shorten it
                # as RPP slows for bends. Only an explicit station preset
                # enables speed scaling, never a map or a station id.
                options.update(rpp_min_m=.2, rpp_time_s=1., rpp_max_m=.6)
            if planner == 'navfn' and controller == 'dwb' and model.holonomic:
                options.update(dwb_forward_ratio=.3, dwb_goal_forward_m=.01,
                               dwb_path_forward_m=.01, dwb_goal_dist_scale=48.)
            if planner == 'smac2d' and controller == 'rpp':
                options['path_xy_reserve_m'] = .02
            if planner == 'lattice' and controller == 'mppi' and model.name in ('mecanum', 'orthogonal_omni'):
                options.update(path_yaw_reserve_rad=.03, mppi_goal_angle_weight=18.,
                               mppi_goal_angle_distance=.18, mppi_wz_std=.35)
        main = planner == 'navfn' and controller == ('mppi' if model.holonomic else 'rpp')
        note = '二维工位 · 接管点对正后切入'
        if controller == 'graceful':
            note += ' · ' + _GRACEFUL_NOTE
        elif model.holonomic:
            note += ' · ' + _AXIS_NOTE
        elif main:
            note += ' · 到点转向'
            if scaled_rpp_lookahead(options):
                note += ' · 前视距离随车速调整'
        if options.get('path_xy_reserve_m'):
            note += ' · 给规划终点预留 20 mm'
        elif options.get('path_yaw_reserve_rad'):
            note += ' · 给规划航向预留 0.03 rad'
        elif not main and controller != 'graceful':
            note += ' · 实验组合'
        item.pop('point_default')
        item.update(default=main, role='recommended' if main else 'experimental',
                    precision_stop=True, note=note)
    return entries


def default_strategy(model):
    entries = strategy_catalog(model)
    return next((entry for entry in entries if entry.get('default')), entries[0])


INFLATION_COST_FACTOR = 3.0
MPPI_BATCH = 1000
RPP_TIME = 1.5
RPP_SPEED = 0.5
# Editor bounds are software guardrails, not validated vehicle calibrations.
# Defaults follow Nav2 Jazzy upstream unless noted as platform-specific.
CONTROL_FIELDS = {
    'dwb_obstacle_scale': (.02, .001, 1), 'dwb_rotate_scale': (32., .1, 100),
    'dwb_path_align_scale': (32., .1, 100), 'dwb_goal_align_scale': (24., .1, 100),
    'dwb_path_dist_scale': (32., .1, 100), 'dwb_goal_dist_scale': (24., .1, 100),
    'rpp_approach_mps': (.05, .00001, .5), 'rpp_regulated_mps': (.25, .01, 1),
    'rpp_cost_dist_m': (.6, .05, 2),
    'mppi_goal_weight': (5., .1, 100), 'mppi_path_follow_weight': (5., .1, 100),
    'rpp_min_m': (.3, .05, 3), 'rpp_max_m': (.9, .05, 3),
    'mppi_vx_std': (.2, .01, 2), 'mppi_wz_std': (.2, .01, 4),
    'mppi_vy_std': (.2, .01, 2),
    'dwb_linear_step_m': (.05, .005, .1), 'dwb_angular_step_rad': (.025, .005, .1),
}
# Defaults preserve the shipped Nav2 snapshots. Bounds constrain editing, not calibration.
SAFETY_FIELDS = {
    'mark_range_m': (10., .1, SCAN_RANGE_MAX), 'clear_range_m': (11.5, .1, SCAN_RANGE_MAX),
    'local_resolution_m': (.05, .01, .1),
    'local_update_hz': (10., 5., 30.), 'global_update_hz': (3., 2., 15.),
    'local_publish_hz': (5., 1., 15.), 'global_publish_hz': (2., 1., 10.),
    'local_decay': (INFLATION_COST_FACTOR, .1, 20.), 'global_decay': (INFLATION_COST_FACTOR, .1, 20.),
    'collision_horizon_s': (1., 1., 5.), 'scan_timeout_s': (.5, .2, .5),
    'velocity_timeout_s': (.35, .1, .35),
}
MAP_LIMITS = {'local_inflation_m': (.01, 10.), 'global_inflation_m': (.01, 10.), 'window_m': (5, 60)}


TUNING_LIMITS = {
    **MAP_LIMITS, **{key: (lo, hi) for key, (_, lo, hi) in SAFETY_FIELDS.items()},
    **{key: (lo, hi) for key, (_, lo, hi) in CONTROL_FIELDS.items()},
    'angle_quantization_bins': (36, 360), 'smac_cost': (1, 10),
    'reverse_penalty': (1, 20), 'minimum_turning_radius': (.05, 5),
    'rpp_time_s': (.1, 10), 'rpp_speed_mps': (.01, 5),
    'travel_mode': (0, 2), 'tolerance': (.001, .5), 'max_planning_time': (.1, 30),
    'progress_timeout_s': (1, 180), 'dwb_sim_time_s': (.1, 5),
    'mppi_time_steps': (2, 200), 'rpp_lookahead_m': (.05, 3),
    'vx_samples': (2, 100), 'vy_samples': (2, 100), 'yaw_samples': (2, 100),
    'batch_size': (32, 4096), 'use_astar': (0, 1),
}


# One catalog for validation, editing, diagnostics and experiment axes.
# The last flag opts a field into parameter sweeps, not into live ROS writes.
_FIELD_SPECS = {
    'travel_mode': ('行驶能力', '直道车头向前', '', None, '平台生成器', 1, False),
    'tolerance': ('全局规划', '规划容差', 'm', None, '平台生成器', 0.001, True),
    'use_astar': ('全局规划', '搜索方式', '', 'navfn', '平台生成器', 1, False),
    'max_planning_time': ('全局规划', '最长规划时间', 's', 'smac', '平台生成器', 0.01, True),
    'smac_cost': ('全局规划', '通行代价倍率 / 惩罚', '×', 'smac', '插件默认估计（无覆盖时）', 0.01, True),
    'minimum_turning_radius': ('全局规划', '最小转弯半径', 'm', 'hybrid', '平台生成器', 0.01, False),
    'reverse_penalty': ('全局规划', '倒车代价倍率', '×', 'hybrid', '平台生成器', 0.01, False),
    'angle_quantization_bins': ('全局规划', '航向分区数', '区', 'hybrid', '平台生成器', 2, False),
    'progress_timeout_s': ('到达与停车', '无进展超时', 's', None, '车型配置', 0.01, False),
    'dwb_sim_time_s': ('局部控制', '轨迹预测时间', 's', 'dwb', '车型配置', 0.01, True),
    'dwb_linear_step_m': ('局部控制', '平移检查间隔', 'm', 'dwb', '平台生成器', 0.01, False),
    'dwb_angular_step_rad': ('局部控制', '转角检查间隔', 'rad', 'dwb', '平台生成器', 0.01, False),
    'vx_samples': ('局部控制', '纵向采样数', '次', 'dwb', '车型配置', 1, True),
    'vy_samples': ('局部控制', '横向采样数', '次', 'dwb', '车型配置', 1, False),
    'yaw_samples': ('局部控制', '旋转采样数', '次', 'dwb', '车型配置', 1, True),
    'mppi_time_steps': ('局部控制', '预测步数', '步', 'mppi', '车型配置', 1, True),
    'batch_size': ('局部控制', '每轮轨迹数', '条', 'mppi', '平台生成器', 1, True),
    'mppi_vx_std': ('局部控制', '纵向采样标准差', 'm/s', 'mppi', '平台生成器', 0.01, True),
    'mppi_vy_std': ('局部控制', '横向采样标准差', 'm/s', 'mppi', '平台生成器', 0.01, False),
    'mppi_wz_std': ('局部控制', '角速度采样标准差', 'rad/s', 'mppi', '平台生成器', 0.01, True),
    'rpp_speed_mps': ('局部控制', '巡航上限', 'm/s', 'rpp', '平台生成器', 0.01, True),
    'rpp_lookahead_m': ('局部控制', '固定前视距离', 'm', 'rpp', '车型配置', 0.01, True),
    'rpp_time_s': ('局部控制', '前视时间', 's', 'rpp', '平台生成器', 0.01, True),
    'rpp_min_m': ('局部控制', '最小前视距离', 'm', 'rpp', '平台生成器', 0.01, True),
    'rpp_max_m': ('局部控制', '最大前视距离', 'm', 'rpp', '平台生成器', 0.01, True),
    'rpp_approach_mps': ('局部控制', '接近目标最低速度', 'm/s', 'rpp', '平台生成器', 0.00001, False),
    'rpp_regulated_mps': ('局部控制', '调速下限', 'm/s', 'rpp', '平台生成器', 0.01, False),
    'rpp_cost_dist_m': ('局部控制', '障碍调速距离', 'm', 'rpp', '平台生成器', 0.01, False),
    'dwb_obstacle_scale': ('轨迹评分', '轮廓避障权重', '', 'dwb', '平台生成器', 0.01, True),
    'dwb_path_align_scale': ('轨迹评分', '路径对齐权重', '', 'dwb', '平台生成器', 0.01, True),
    'dwb_goal_align_scale': ('轨迹评分', '目标对齐权重', '', 'dwb', '平台生成器', 0.01, True),
    'dwb_path_dist_scale': ('轨迹评分', '路径距离权重', '', 'dwb', '平台生成器', 0.01, True),
    'dwb_goal_dist_scale': ('轨迹评分', '目标距离权重', '', 'dwb', '平台生成器', 0.01, True),
    'dwb_rotate_scale': ('轨迹评分', '到点旋转权重', '', 'dwb', '平台生成器', 0.01, True),
    'mppi_goal_weight': ('轨迹评分', '目标距离权重', '', 'mppi', '插件默认估计（无覆盖时）', 0.01, True),
    'mppi_path_follow_weight': ('轨迹评分', '路径跟随权重', '', 'mppi', '插件默认估计（无覆盖时）', 0.01, True),
    'mark_range_m': ('雷达观测', '障碍物标记', 'm', None, '平台生成器', 0.01, False),
    'clear_range_m': ('雷达观测', '射线清除', 'm', None, '平台生成器', 0.01, False),
    'window_m': ('局部代价地图', '滚动窗口边长', 'm', None, '车辆与场景推导', 1, False),
    'local_resolution_m': ('局部代价地图', '栅格边长', 'm', None, '平台生成器', 0.001, False),
    'local_inflation_m': ('局部代价地图', '局部膨胀半径', 'm', None, '车辆与场景推导', 0.01, False),
    'local_decay': ('局部代价地图', '局部代价衰减', '1/m', None, '平台生成器', 0.01, False),
    'local_update_hz': ('局部代价地图', '局部更新', 'Hz', None, '平台生成器', 0.01, False),
    'local_publish_hz': ('局部代价地图', '局部发布', 'Hz', None, '平台生成器', 0.01, False),
    'global_inflation_m': ('全局代价地图', '全局膨胀半径', 'm', None, '车辆与场景推导', 0.01, False),
    'global_decay': ('全局代价地图', '全局代价衰减', '1/m', None, '平台生成器', 0.01, False),
    'global_update_hz': ('全局代价地图', '全局更新', 'Hz', None, '平台生成器', 0.01, False),
    'global_publish_hz': ('全局代价地图', '全局发布', 'Hz', None, '平台生成器', 0.01, False),
    'collision_horizon_s': ('运动安全', '碰撞预测时间', 's', None, '平台生成器', 0.01, False),
    'scan_timeout_s': ('运动安全', '监控观测超时', 's', None, '平台生成器', 0.01, False),
    'velocity_timeout_s': ('运动安全', '平滑器指令超时', 's', None, '平台生成器', 0.01, False),
}
# Keep navigation alignment within the existing traffic turn reservation (NAV_XY_M).
TUNING_LIMITS['dwb_forward_ratio'] = (.1, 1)
_FIELD_SPECS['dwb_forward_ratio'] = ('局部控制', '前进速度倍率', '×', 'dwb', '平台生成器', .01, False)
BINDINGS['dwb_forward_ratio'] = (CONTROL + 'max_vel_x', '乘以底盘可用前进速度。降低可减少高速切角，不改变倒车、横移或精停速度。')
TUNING_LIMITS['hybrid_forward'] = (0, 1)
_FIELD_SPECS['hybrid_forward'] = ('全局规划', 'Hybrid 搜索方向', '', 'hybrid', '平台生成器', 1, False)
BINDINGS['hybrid_forward'] = (PLANNER + 'motion_model_for_search',
    '仅前进使用 Dubins 路径，RPP 同步切换到旋转对准。窄区可能无解；不禁止其他控制器局部倒车。')

# Opt-in planar experiment; never injected into existing project settings.
# Independent research criterion, not a calibrated accuracy guarantee or a motion law.
NATIVE_TARGET = dict(goal_xy_m=GOAL_XY_M, goal_yaw_rad=GOAL_YAW_RAD, goal_stopped=1,
                     terminal_range_m=0, navfn_final_heading=0)


# Single differential chassis, straight course, ideal odometry only. Not a production default.
NATIVE_RPP_STRAIGHT = dict(NATIVE_TARGET, rpp_speed_mps=.45, rpp_approach_dist_m=.5,
                           rpp_approach_mps=.00001, progress_radius_m=.02)


# Ideal feedback experiment only. The final accuracy target remains NATIVE_TARGET.
NATIVE_RPP_TURN = dict(NATIVE_RPP_STRAIGHT, rpp_control_hz=100., smoothing_hz=100.,
                       rpp_center_budget=1, rpp_rotate_speed=.45, rpp_rotate_accel=.32,
                       rpp_rotate_angle=.32, rpp_approach_mps=.00009, progress_radius_m=.01,
                       progress_timeout_s=85., goal_angular_rps=.002)


# Single differential chassis, Smac Hybrid + RPP, ideal feedback only.
# This is an opt-in controller experiment, NOT a native RPP result.
CONTINUOUS_TURN = dict(NATIVE_RPP_TURN, goal_yaw_rad=.0001, goal_linear_mps=.000001,
                       hybrid_forward=1, minimum_turning_radius=1.3, local_resolution_m=.01,
                       rpp_speed_mps=.24, rpp_regulated_mps=.12, rpp_lookahead_m=.05,
                       rpp_approach_dist_m=.45, terminal_range_m=.06,
                       terminal_position_gain=.8, terminal_heading_gain=4.)


def arrival_limits(profile=None):
    """Final body-centre limits. Independent of the plugin's base-frame goal checker."""
    if profile is None:
        return GOAL_XY_M, GOAL_YAW_RAD
    if profile == LEGACY_POINT:
        return .003, radians(3.)
    if profile == POINT_ARRIVAL:
        return POINT_XY_M, POINT_YAW_RAD
    raise ValueError('未知的到位验收标准，请重新准备预演')


def within_target(center_error_m, yaw_error_rad, profile=None):
    xy, yaw = arrival_limits(profile)
    return 0 <= center_error_m <= xy and abs(yaw_error_rad) <= yaw


def continuous_options(controller):
    """Controller-specific approach settings shared by Studio and batch runs."""
    if controller == 'rpp':
        return dict(rpp_center_budget=1, rpp_approach_mps=.009, rpp_rotate_speed=.3,
                    rpp_rotate_accel=.45, goal_angular_rps=.015, rpp_approach_dist_m=CAPTURE_M,
                    rpp_speed_mps=.45, goal_stopped=1)
    if controller in ('dwb', 'mppi'):
        return dict(terminal_range_m=CAPTURE_M, goal_stopped=1, goal_linear_mps=.0001,
                    goal_angular_rps=.002, terminal_position_gain=1.5, terminal_heading_gain=4.)
    return {}


def terminal_controller(model):
    if model.name == 'dual_steer':
        return 'mrp_terminal::NmpcController'
    return 'mrp_terminal::OmniController' if model.holonomic else 'mrp_terminal::Controller'


def is_official_controller(plugin):
    return plugin in ('dwb_core::DWBLocalPlanner', 'nav2_mppi_controller::MPPIController',
                      'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
                      'nav2_graceful_controller::GracefulController')


def native_arrival(outcome, succeeded, options, profile=None):
    # A configured goal checker may accept a much larger error, or the base
    # origin rather than the chassis centre. Never count a post-action correction.
    return bool(succeeded and not options.get('terminal_range_m') and outcome
                and not outcome.get('terminal_active')
                and within_target(outcome['center_error_m'], outcome['yaw_error_rad'], profile))


_DIRECT_COMMON = dict(terminal_range_m=CAPTURE_M, goal_stopped=1, goal_xy_m=GOAL_XY_M,
                      goal_yaw_rad=GOAL_YAW_RAD, local_resolution_m=.01, navfn_final_heading=0)
DIRECT_APPROACH = {
    'mppi': dict(_DIRECT_COMMON, mppi_goal_weight=15., mppi_cost_weight=.5),
    'dwb': dict(_DIRECT_COMMON, dwb_forward_ratio=.5),
    'rpp': dict(_DIRECT_COMMON, rpp_speed_mps=.45),
}

ARRIVAL = {
    'terminal_range_m': ('前向末段跟踪 · 实验', 'm', 0., (0., CAPTURE_M), .01, 'controller_server.FollowPath.terminal_range',
                         '0 关闭。差速车在目标前方满足姿态与制动条件时切换跟踪律，需安装 mrp_terminal 插件并启用停速检查。'),
    'terminal_position_gain': ('末段纵向增益', '1/s', .8, (.1, 2.), .05, 'controller_server.FollowPath.terminal_position_gain',
                               '纵向剩余距离乘以增益得到接近速度上限，仍受制动和巡航上限约束。过大可能过冲。'),
    'terminal_heading_gain': ('末段航向增益', '1/s', 4., (.5, 8.), .1, 'controller_server.FollowPath.terminal_heading_gain',
                              '参考航向偏差乘以增益得到角速度请求，仍受底盘角速度上限约束。过大可能振荡。'),
    'terminal_lateral_speed': ('末段横向速度上限', 'm/s', .5, (.01, 2.), .01, 'controller_server.FollowPath.terminal_lateral_speed',
                               '仅全向与双舵轮横向通道启用；实际输出还会受车辆横向上限约束。'),
    'terminal_damping': ('三轴速度阻尼', '×', 0., (0., .5), .01, 'controller_server.FollowPath.terminal_damping',
                         '仅麦克纳姆和正交全向的三轴末段控制。0 使用比例控制，正值按实测纵向、横向和角速度加入负反馈。'),
    'terminal_lateral_gain': ('末段横向增益', '1/s', .8, (.1, 2.), .05, 'controller_server.FollowPath.terminal_lateral_gain',
                              '横向位姿偏差乘以增益得到横向速度，过大可能振荡。'),
    'terminal_nmpc_lookahead': ('NMPC 前视距离', 'm', .45, (.15, 2.), .01, 'controller_server.FollowPath.terminal_nmpc_lookahead',
                                 '双舵轮 NMPC 沿路径前视的距离；过大会切弯，过小会拖慢。'),
    'terminal_fine_switch': ('末段精调切换距离', 'm', .25, (.01, .9), .01, 'controller_server.FollowPath.terminal_fine_switch',
                              '距离终点小于此值时切换固定朝向平移与原地转向精调。'),
    'terminal_nmpc_horizon': ('NMPC 预测步数', '步', 30, (8, 80), 1, 'controller_server.FollowPath.terminal_nmpc_horizon',
                               '预测时域长度，计算量随步数线性增长。'),
    'terminal_nmpc_iterations': ('NMPC 优化轮数', '轮', 2, (1, 8), 1, 'controller_server.FollowPath.terminal_nmpc_iterations',
                                  '采样优化迭代轮数，增加可提高精度但提高控制周期耗时。'),
    'terminal_nmpc_samples': ('NMPC 采样数', '个', 96, (16, 512), 8, 'controller_server.FollowPath.terminal_nmpc_samples',
                               '每轮候选控制数量，计算量随采样数线性增长。'),
    'goal_xy_m': ('Nav2 位置收敛半径', 'm', GOAL_XY_M, (.000005, NAV_XY_M), .000001, 'controller_server.goal_checker.xy_goal_tolerance',
                  'Nav2 检查底盘参考点。普通单点关闭精停时另验车身中心 ≤ 1 mm，追加精停后 ≤ 0.01 mm。'),
    'goal_yaw_rad': ('Nav2 航向收敛范围', 'rad', GOAL_YAW_RAD, (.00001, .35), .00001, 'controller_server.goal_checker.yaw_goal_tolerance',
                     'Nav2 判断航向到达的容差。追加精停独立验收航向，最多允许 0.01°。'),
    'path_xy_reserve_m': ('规划终点位置预留', 'm', 0., (0., .099), .001, 'controller_server.goal_checker.xy_goal_tolerance',
                          '从位置收敛半径中扣除，供栅格取整等规划偏差使用。仅收紧 Nav2 路径末端阈值，原目标和精停验收不变。'),
    'path_yaw_reserve_rad': ('规划终点航向预留', 'rad', 0., (0., .349), .001, 'controller_server.goal_checker.yaw_goal_tolerance',
                             '从航向收敛范围中扣除，为规划器的航向离散预留空间。原目标和精停验收不变。'),
    'goal_stopped': ('接管条件', '', 1, (0, 1), 1, 'controller_server.goal_checker.plugin',
                     '默认启用停速检查，确保最终到位时车辆已经停稳。'),
    'goal_linear_mps': ('到达线速度上限', 'm/s', .03, (.000001, .1), .000001, 'controller_server.goal_checker.trans_stopped_velocity',
                        '停速检查使用里程计平移速度。微米/秒级仅用于理想反馈对照，不代表实车分辨率。'),
    'goal_angular_rps': ('到达角速度上限', 'rad/s', .05, (.002, .2), .001, 'controller_server.goal_checker.rot_stopped_velocity',
                         '仅停速检查：角速度绝对值上限，依赖里程计质量。'),
    'progress_radius_m': ('最小进展距离', 'm', .01, (.001, 1.), .001, 'controller_server.progress_checker.required_movement_radius',
                          '在超时前需平移超过此距离，原地转向不计进展；高精度到位使用较小值。'),
    'smoothing_hz': ('速度平滑频率', 'Hz', 30., (20, 100), .1, 'velocity_smoother.smoothing_frequency',
                     '频率不得低于所选控制器频率。改变速度插值步长及计算负担。'),
}
for key, (label, unit, _default, bounds, step, path, effect) in ARRIVAL.items():
    TUNING_LIMITS[key] = bounds
    _FIELD_SPECS[key] = ('到达与停车', label, unit, None, '平台生成器', step, False)
    BINDINGS[key] = (path, effect)

for key, label, unit, bounds, step, binding, effect in (
    ('graceful_control_hz', 'Graceful 控制频率', 'Hz', (20,100), .1, 'controller_frequency',
     '平滑频率必须不低于控制频率。'),
    ('rpp_control_hz', 'RPP 控制频率', 'Hz', (20,100), .1, 'controller_frequency',
     '仅用于原生 RPP，速度平滑频率须不低于此值。高频二维对照增加了里程计采样率，不代表现场能实时运行。'),
    ('rpp_center_budget', '中心误差分配（0 关 / 1 开）', '', (0,1), 1, 'goal_checker.xy_goal_tolerance',
     '给运动参考点分配一半位置预算，其余留给航向偏差造成的中心位移。仅收紧节点阈值，不放宽最终验收。')):
    TUNING_LIMITS[key] = bounds
    _FIELD_SPECS[key] = ('到达与停车', label, unit, key.split('_')[0], '平台生成器', step, False)
    BINDINGS[key] = ('controller_server.'+binding, effect)

for key, (owner, suffix, label, unit, _default, bounds, step, effect) in EXTRA.items():
    planner_field = owner in ('navfn', 'smac', 'hybrid', 'lattice')
    source = '平台生成器' if owner in ('dwb', 'graceful', 'lattice') or key.startswith('rpp_rotate_') or key == 'mppi_iterations' else '插件默认估计（无覆盖时）'
    TUNING_LIMITS[key] = bounds
    if key in ('mppi_axis_weight', 'dwb_axis_scale'):
        source = '平台评分插件'
    group = '全局规划' if planner_field else '轨迹评分' if suffix.endswith(('.cost_weight', '.scale')) else '局部控制'
    _FIELD_SPECS[key] = (group, label, unit, owner, source, step, False)
    BINDINGS[key] = ((PLANNER if planner_field else CONTROL) + suffix, effect)
if _FIELD_SPECS.keys() != TUNING_LIMITS.keys():
    raise RuntimeError('导航参数注册表与取值范围不一致')
def parameter_kind(key):
    if key.startswith('terminal_') or key in {'travel_mode', 'rpp_center_budget', 'mppi_axis_weight', 'dwb_axis_scale'}:
        return '平台策略'
    if key in {'window_m', 'mark_range_m', 'clear_range_m', 'hybrid_forward', 'goal_stopped',
               'path_xy_reserve_m', 'path_yaw_reserve_rad',
               'dwb_forward_ratio', 'navfn_final_heading', 'smac_cost', 'rpp_control_hz', 'graceful_control_hz'}:
        return '平台映射'
    return 'Nav2 参数'


NAV_FIELDS = {
    key: dict(group=group, label=label, unit=unit, owner=owner, source=source,
              step=step, bounds=TUNING_LIMITS[key], sweep=sweep,
              kind=parameter_kind(key), binding=BINDINGS[key][0], effect=BINDINGS[key][1])
    for key, (group, label, unit, owner, source, step, sweep) in _FIELD_SPECS.items()
}


def sweep_keys(planner, controller):
    return {k for k, field in NAV_FIELDS.items()
            if field['sweep'] and field['owner'] in (None, planner_family(planner), controller)}


def tuning(settings):
    values = settings.get('nav_tuning', {})
    if not isinstance(values, dict) or values.keys() - TUNING_LIMITS.keys():
        raise ValueError('未知导航参数')
    for key, value in values.items():
        low, high = NAV_FIELDS[key]['bounds']
        integer = NAV_FIELDS[key]['step'] >= 1
        if (type(value) not in (float, int) or not low <= value <= high
                or (integer and value != int(value))):
            raise ValueError(f'{key} 范围 {low}–{high}' + ('，仅限整数' if integer else ''))
    if values.get('angle_quantization_bins', 72) % 2:
        raise ValueError('Smac Hybrid 航向分区数必须是偶数')
    if values.get('rpp_min_m', CONTROL_FIELDS['rpp_min_m'][0]) > values.get('rpp_max_m', CONTROL_FIELDS['rpp_max_m'][0]):
        raise ValueError('RPP 最小前视距离不能超过最大前视距离')
    return values


def travel_policy(model, settings):
    """Resolve the operator option when preparing a new run."""
    if not model.holonomic:
        return 'standard'
    if settings.get('navigation', {}).get('controller') == 'graceful':
        return 'no_strafe'
    # Saved projects do not distinguish a previous preset from a manual choice.
    mode = int(tuning(settings).get('travel_mode', DEFAULT_TRAVEL_MODE))
    return ('axis', 'omni', 'no_strafe')[mode]


def effective_travel_policy(model, settings):
    """Never silently change the motion contract of an already prepared run."""
    policy = travel_policy(model, settings)
    if settings.get('travel_policy', policy) != policy:
        raise ValueError('冻结任务的行驶策略已停用或与配置不一致，请用原项目重新准备任务')
    return policy

def plugin_overrides(owner, options):
    for key, (plugin, suffix, _, _, _, _, step, _) in EXTRA.items():
        if plugin == owner and key in options and key not in ('mppi_axis_weight', 'dwb_axis_scale'):
            cast = bool if key in ('navfn_final_heading', 'graceful_final_rotation') else int if step == 1 else float
            yield suffix, cast(options[key])


def hybrid_radius(model, choice):
    """Calibrated search preference, not a physical no-slip turning limit."""
    from vehicle_core.model import MODELS
    reference = MODELS.get(getattr(model, 'name', None))
    if reference is None:
        return .30
    # Farthest swept corner about base_link, including offset payloads,
    # sensors and the steering envelope. Preserve the reference vehicle's tune.
    reach = lambda m: max(hypot(x, y) for x, y in m.footprint)
    baseline = .65 if choice.get('controller') == 'graceful' else .30
    return max(.05, round(baseline * reach(model) / reach(reference), 3))


def uses_smac_hybrid(model, choice):
    return (choice['planner'] == 'smac' and
            (not model.holonomic or choice.get('controller') == 'graceful'))


def planner_parameters(model, choice, options=None, *, resolution=None):
    options = options or {}
    common = {'tolerance': float(options.get('tolerance', 0.05)), 'allow_unknown': False}
    common.update(plugin_overrides(planner_family(choice['planner']), options))
    hybrid = uses_smac_hybrid(model, choice)
    use_2d = planner_family(choice['planner']) == 'smac' and not hybrid
    if hybrid:
        common.update(plugin_overrides('hybrid', options))
    if choice['planner'] == 'navfn':
        return dict(common, plugin='nav2_navfn_planner::NavfnPlanner', use_astar=bool(options.get("use_astar", model.holonomic)))
    if choice['planner'] == 'lattice':
        kind = lattice_kind(model)
        # State Lattice control sets are tied to the generation resolution;
        # minimum turning radius is not a runtime parameter.  Keep official
        # Jazzy parameter names, with stricter tolerance/time and cached
        # heuristic for faster repeated planning.
        plugin = 'nav2_smac_planner::SmacPlannerLattice'
        return dict(common, plugin=plugin,
                    lattice_filepath=lattice_filepath(model, resolution),
                    tolerance=float(options.get('tolerance', 0.02)),
                    max_planning_time=float(options.get('max_planning_time', 4.0)),
                    max_iterations=int(options.get('smac_iterations', 1000000)),
                    reverse_penalty=float(options.get('reverse_penalty', 5.0)),
                    rotation_penalty=float(options.get('lattice_rotation_penalty', 5.)),
                    change_penalty=float(options.get('lattice_change_penalty', .05)),
                    non_straight_penalty=float(options.get('smac_non_straight', 1.05)),
                    cost_penalty=float(options.get('smac_cost', 2.0)),
                    retrospective_penalty=0.015, lookup_table_size=min(20., 400*(resolution or .05)),
                    cache_obstacle_heuristic=True,
                    allow_reverse_expansion=kind == 'diff' and choice.get('controller') != 'graceful',
                    analytic_expansion_ratio=3.5, analytic_expansion_max_length=3.0,
                    smooth_path=True)
    # Keep unmodified profiles on the Jazzy plugin defaults; smac_cost maps to the
    # official cost_penalty / cost_travel_multiplier parameter.
    if 'smac_cost' in options:
        common['cost_travel_multiplier' if use_2d else 'cost_penalty'] = float(options['smac_cost'])
    if use_2d:
        return dict(common, plugin='nav2_smac_planner::SmacPlanner2D',
                    max_planning_time=float(options.get("max_planning_time", 2.0)))
    # REEDS_SHEPP + r=0.30 为 mobile 在真实 fab 图上验证过的组合：DUBIN（禁倒车）+
    # r=0.40 在末段 <r 的位姿修正会无解（nine007 goal1 实测 24cm 处 no valid path）。
    # 其余对齐 Jazzy 官方默认，并用更小 tolerance、更高倒车惩罚与缓存启发式
    # 换取更严格、更快的规划；allow_unknown=False 也比官方更保守。
    # The Dubins lookup grows quadratically in cells and linearly in headings.
    # Bound its memory for dense headings, including on the 10 mm FAB map.
    bins = options.get('angle_quantization_bins', 72)
    if bins > 144 or (resolution and resolution < .05):
        # Keep the original 50 mm grid's precomputation budget as cells become smaller.
        # Jazzy can rely on just its obstacle heuristic outside this table.
        # A smaller table can change paths, so retest the actual goal poses.
        common['lookup_table_size'] = min(6.5 if bins > 144 else 20.,
                                          (130 if bins > 144 else 400)*(resolution or .05))
    radius = float(options.get('minimum_turning_radius', hybrid_radius(model, choice)))
    if radius > TUNING_LIMITS['minimum_turning_radius'][1] or (resolution and radius < resolution):
        raise ValueError('Hybrid 转弯半径必须不小于全局栅格边长且不超过 5 m，请核对当前车体包络')
    return dict(common, plugin='nav2_smac_planner::SmacPlannerHybrid',
                max_planning_time=float(options.get("max_planning_time", 4.0)),
                tolerance=float(options.get('tolerance', 0.02)), reverse_penalty=float(options.get('reverse_penalty', 5.0)),
                angle_quantization_bins=int(options.get('angle_quantization_bins', 72)),
                minimum_turning_radius=radius,
                motion_model_for_search='DUBIN' if options.get('hybrid_forward') else 'REEDS_SHEPP',
                cache_obstacle_heuristic=True, analytic_expansion_ratio=3.5,
                analytic_expansion_max_length=max(3.0, 4. * radius))


def tuning_defaults(model):
    navfn = planner_parameters(model, {'planner': 'navfn'})
    smac = planner_parameters(model, {'planner': 'smac'})
    grid = planner_parameters(model, {'planner': 'smac2d'})
    lattice = planner_parameters(model, {'planner': 'lattice'})
    return dict(**{k: field[0] for k, field in CONTROL_FIELDS.items()},
                navfn_tolerance=navfn['tolerance'], use_astar=int(navfn['use_astar']),
                smac_cost=2.0,
                smac2d_tolerance=grid['tolerance'], smac2d_max_planning_time=grid['max_planning_time'],
                lattice_tolerance=lattice['tolerance'], lattice_max_planning_time=lattice['max_planning_time'],
                lattice_reverse_penalty=lattice['reverse_penalty'], lattice_non_straight=lattice['non_straight_penalty'],
                smac_tolerance=smac['tolerance'], max_planning_time=smac['max_planning_time'],
                batch_size=MPPI_BATCH, rpp_time_s=RPP_TIME, rpp_speed_mps=RPP_SPEED,
                **{k: smac[k] for k in ('reverse_penalty', 'minimum_turning_radius', 'angle_quantization_bins') if k in smac})


def editor_profile(model):
    profile = dict(vehicle_profile(model), **tuning_defaults(model), travel_mode=DEFAULT_TRAVEL_MODE,
                   hybrid_forward=0, dwb_forward_ratio=1., graceful_control_hz=20., rpp_control_hz=20., rpp_center_budget=0)
    profile.update({key: spec[2] for key, spec in ARRIVAL.items()})
    profile.update({key: spec[4] for key, spec in EXTRA.items()})
    profile.update(zip(('vx_samples', 'vy_samples', 'yaw_samples'), profile['dwb_samples'], strict=True))
    return profile


def scaled_rpp_lookahead(options):
    """An explicit fixed distance wins over dormant speed-scaled settings."""
    return 'rpp_lookahead_m' not in options and any(k in options for k in ('rpp_time_s', 'rpp_min_m', 'rpp_max_m'))


def vehicle_profile(model, settings=None):
    path = Path(__file__).resolve().parents[1] / 'configs' / 'nav2' / (model.name + '.json')
    profile = json.loads(path.read_text())
    lengths = ['progress_timeout_s', 'dwb_sim_time_s']
    if not model.holonomic:
        lengths.append('rpp_lookahead_m')
    if (not isinstance(profile, dict) or profile.keys() != {*lengths, 'model', 'dwb_samples', 'mppi_time_steps'}
            or profile['model'] != model.name
            or any(type(profile[key]) not in (float, int) or not isfinite(profile[key]) or profile[key] <= 0
                   for key in lengths)):
        raise ValueError(f'invalid Nav2 profile: {path}')
    samples = profile['dwb_samples']
    if (not isinstance(samples, list) or len(samples) != 3
            or any(type(count) is not int or not 1 <= count <= 100 for count in samples)
            or min(samples[0], samples[2]) < 2 or (samples[1] > 1) != model.holonomic
            or type(profile['mppi_time_steps']) is not int or not 2 <= profile['mppi_time_steps'] <= 200):
        raise ValueError(f'invalid trajectory sampling for {model.name}')
    settings = settings or {}
    options = tuning(settings)
    for key in ('progress_timeout_s', 'dwb_sim_time_s', 'mppi_time_steps', 'rpp_lookahead_m'):
        if key in options and key in profile:
            profile[key] = int(options[key]) if key == 'mppi_time_steps' else float(options[key])
    for key in ('rpp_time_s', 'rpp_speed_mps'):
        if key in options:
            profile[key] = float(options[key])
    for i, key in enumerate(('vx_samples','vy_samples','yaw_samples')):
        if key in options and (i != 1 or model.holonomic):
            profile['dwb_samples'][i] = int(options[key])
    padding = settings.get('clearance_m',{}).get('static',.01)
    radius = max(hypot(abs(x)+padding,abs(y)+padding) for x,y in model.footprint)
    overrides = settings.get('inflation_m',{})
    if not isinstance(overrides,dict) or overrides.keys()-{'local','global'}:
        raise ValueError('inflation_m expects local and/or global distances in metres')
    for scope in ('local','global'):
        value = overrides.get(scope,ceil(radius*1000)/1000)
        if type(value) not in (int,float) or not isfinite(value) or value <= 0:
            raise ValueError('invalid inflation_m distance')
        profile[scope+'_inflation_m'] = float(value)
    speed = max(model.forward,model.reverse,model.lateral)
    braking = speed**2/(2*model.linear_accel)+.2*speed
    # NMPC uses MPPI for cruise. Inactive controllers must not enlarge the rolling window.
    controller = settings.get('navigation', {}).get('controller')
    dwb = profile['dwb_sim_time_s'] * speed
    mppi = .05 * profile['mppi_time_steps'] * speed
    rpp = (options.get('rpp_max_m', CONTROL_FIELDS['rpp_max_m'][0])
           if scaled_rpp_lookahead(options)
           else profile.get('rpp_lookahead_m', .9))
    lookahead = {'dwb': dwb, 'mppi': mppi, 'nmpc': mppi, 'rpp': rpp,
                 'graceful': options.get('graceful_max_m', 1.)}.get(controller, max(dwb, mppi))
    profile['prediction_m'] = lookahead
    # Keep existing map coverage and sensor defaults unless the user explicitly resizes.
    profile['window_m'] = max(5, ceil(2*(radius+max(braking, dwb, mppi)+.2)))
    return profile


def safety_configuration(model, settings, profile, *, resolution=None):
    from vehicle_core.course import DT
    options = tuning(settings)
    defaults = {k:v[0] for k,v in SAFETY_FIELDS.items()}
    if resolution is not None:
        defaults['local_resolution_m'] = resolution
    defaults.update({k:profile[k] for k in MAP_LIMITS})
    values = {k:options.get(k,v) for k,v in defaults.items()}
    padding = settings.get('clearance_m', {}).get('static', .01)
    radius = max(hypot(abs(x)+padding, abs(y)+padding) for x,y in model.footprint)
    speed = max(model.forward, model.reverse, model.lateral)
    scan_period = SCAN_PERIOD_STEPS * DT
    latency = scan_period + 1 / values['local_update_hz']
    braking = speed**2 / (2*model.linear_accel)
    stopping = braking + speed*latency
    stop_time = speed/model.linear_accel + latency
    # Derive safe defaults from the actual stopping model unless explicitly set.
    if 'collision_horizon_s' not in options:
        defaults['collision_horizon_s'] = values['collision_horizon_s'] = min(
            SAFETY_FIELDS['collision_horizon_s'][2], max(SAFETY_FIELDS['collision_horizon_s'][0], ceil(stop_time * 2) / 2))

    from vehicle_core.mounted_navigation import sources
    mounted = sources(model, settings)
    origins = [sensor['origin'][:2] for sensor in mounted.values()] or [(model.center_x, model.center_y)]
    # Bound stopping range from the most distant scanner, not the body centre.
    scan_radius = max(hypot(abs(x-sx)+padding, abs(y-sy)+padding)
                      for sx,sy in origins for x,y in model.footprint)
    minimum_window = max(5, ceil(2*(radius+max(stopping, profile['prediction_m'])+.2)))
    defaults['window_m'] = max(profile['window_m'], minimum_window)
    if 'window_m' not in options:
        values['window_m'] = defaults['window_m']
    minimum_mark = scan_radius + stopping
    if 'mark_range_m' not in options and 'clear_range_m' not in options:
        mark = max(minimum_mark, min(SAFETY_FIELDS['mark_range_m'][0], values['window_m'] / 2))
        mark = ceil(mark * 100) / 100
        defaults['mark_range_m'] = values['mark_range_m'] = mark
        defaults['clear_range_m'] = values['clear_range_m'] = max(
            mark + 1., min(SAFETY_FIELDS['clear_range_m'][0], values['window_m'] / 2 + 1.5))
    errors, warnings = [], []
    if values['mark_range_m'] > values['clear_range_m']:
        errors.append('清除距离不能小于障碍物标记距离')
    if values['mark_range_m'] < minimum_mark:
        errors.append(f'标记距离不足：按当前制动模型至少需要 {ceil(minimum_mark*1000)/1000:g} m')
    if values['window_m'] < minimum_window:
        errors.append(f'局部窗口边长至少需要 {minimum_window} m（含净距半径 {radius:.2f} m，前视 {profile["prediction_m"]:.2f} m，停车 {stopping:.2f} m）')
    if ceil(values['window_m']/values['local_resolution_m']) > 1500:
        errors.append('局部地图单边超过 1500 格，请降低分辨率或缩小窗口')
    for scope, label in [('local','局部'), ('global','全局')]:
        if values[scope+'_publish_hz'] > values[scope+'_update_hz']:
            errors.append(label+'地图发布频率不能超过更新频率')
        if values[scope+'_inflation_m'] < profile[scope+'_inflation_m']:
            errors.append(f'{label}膨胀半径不能小于场景或车辆基线 {profile[scope+"_inflation_m"]:g} m')
        if values[scope+'_inflation_m'] < radius:
            warnings.append(label+'场景膨胀半径小于带静态余量的车身外接半径，请复核窄通道代价')
    if values['collision_horizon_s'] < stop_time:
        warnings.append('碰撞预测时间短于估算的反应与制动总时间，不能据此保证可停车')
    if values['mark_range_m'] > values['window_m']/2:
        warnings.append('局部地图仅保留窗口内观测，远距离标记范围不等于局部覆盖范围')
    if settings.get('low_rtf'):
        for scope,cap in [('local',2.),('global',1.)]:
            key = scope+'_publish_hz'
            values[key] = min(values[key],cap)
    scan = dict(min_m=SCAN_RANGE_MIN, max_m=SCAN_RANGE_MAX, count=SCAN_COUNT,
                origin=[model.center_x,model.center_y], heights_m=scan_heights(model), hz=1/scan_period)
    if mounted:
        scan.update(origin=None, sources=mounted, heights_m=[s['origin'][2] for s in mounted.values()])
        warnings.append('仅使用前左和后右低位扫描器，盲区和扫描平面外障碍不可见')
    return dict(defaults=defaults, effective=values, errors=errors, warnings=warnings,
                scan=scan,
                footprint=model.footprint,padding_m=padding,radius_m=radius, speed_mps=speed,
                reaction_s=latency, braking_m=braking, stopping_m=stopping, minimum_mark_m=minimum_mark,
                minimum_window_m=minimum_window, prediction_m=profile['prediction_m'], stop_time_s=stop_time)


def nmpc_steering_parameters(model, options=None):
    wheels = list(getattr(model, 'wheels', ()))
    if model.name != 'dual_steer' or len(wheels) != 2:
        return {}
    return dict(
        terminal_wheel_x=[float(w.x) for w in wheels],
        terminal_wheel_y=[float(w.y) for w in wheels],
        terminal_steer_min=[float(w.steer_min) for w in wheels],
        terminal_steer_max=[float(w.steer_max) for w in wheels],
        terminal_steer_rate=[float(w.steer_rate) for w in wheels],
        terminal_wheel_radius=[float(w.radius) for w in wheels],
        terminal_wheel_max_speed=[float(w.max_rad_s) for w in wheels],
        terminal_reverse=float(model.reverse),
        terminal_lateral_limit=float(model.lateral),
        terminal_fine_speed=float(model.fine_speed),
        terminal_nmpc_horizon=int((options or {}).get('terminal_nmpc_horizon', 30)),
        terminal_nmpc_dt=0.05,
        terminal_nmpc_samples=int((options or {}).get('terminal_nmpc_samples', 96)),
        terminal_nmpc_iterations=int((options or {}).get('terminal_nmpc_iterations', 2)),
        terminal_nmpc_lookahead=float((options or {}).get('terminal_nmpc_lookahead', 0.45)),
        terminal_fine_switch=float((options or {}).get('terminal_fine_switch', 0.25)))


def alternative_controller(model, choice, top, bottom, accel, profile, fields=None):
    if fields is None:
        fields = {k: field[0] for k, field in CONTROL_FIELDS.items()}
    if choice['controller'] == 'rpp':
        # Hybrid plans may contain cusps; NavFn has no reverse segments.
        reverse = choice['planner'] == 'smac' and not fields.get('hybrid_forward') and bottom[0] < 0
        speed = min(top[0], profile.get('rpp_speed_mps', RPP_SPEED))
        return {'plugin': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
                'desired_linear_vel': speed,
                'lookahead_dist': float(profile['rpp_lookahead_m']), 'min_lookahead_dist': fields['rpp_min_m'], 'max_lookahead_dist': fields['rpp_max_m'],
                'lookahead_time': profile.get('rpp_time_s', RPP_TIME), 'use_velocity_scaled_lookahead_dist': False,
                'use_rotate_to_heading': not reverse, 'rotate_to_heading_angular_vel': 1.8,
                'rotate_to_heading_min_angle': 0.785,
                'max_angular_accel': min(float(accel[2]), 3.2), 'allow_reversing': reverse, 'transform_tolerance': 0.1,
                'use_collision_detection': True,
                'use_regulated_linear_velocity_scaling': True, 'use_fixed_curvature_lookahead': False,
                'use_cost_regulated_linear_velocity_scaling': True, 'cost_scaling_dist': min(fields['rpp_cost_dist_m'], float(profile['local_inflation_m'])),
                'cost_scaling_gain': 1.0,
                'inflation_cost_scaling_factor': INFLATION_COST_FACTOR,
                'min_approach_linear_velocity': min(speed, fields['rpp_approach_mps']),
                'regulated_linear_scaling_min_speed': min(speed, fields['rpp_regulated_mps']),
                'max_robot_pose_search_dist': 10.0}
    if choice['controller'] == 'mppi':
        return {'plugin': 'nav2_mppi_controller::MPPIController',
                'motion_model': 'Omni' if top[1] > 0 else 'DiffDrive',
                'time_steps': profile['mppi_time_steps'], 'model_dt': 0.05, 'batch_size': MPPI_BATCH, 'iteration_count': 1,
                'vx_max': top[0], 'vx_min': bottom[0], 'vy_max': top[1], 'wz_max': top[2],
                'ax_max': accel[0], 'ax_min': -accel[0], 'ay_max': accel[1], 'ay_min': -accel[1],
                'az_max': accel[2], 'vx_std': fields['mppi_vx_std'], 'vy_std': fields['mppi_vy_std'] if top[1] > 0 else 0.0,
                'wz_std': fields['mppi_wz_std'], 'transform_tolerance': 0.1,
                'critics': ['ConstraintCritic', 'CostCritic', 'GoalCritic', 'GoalAngleCritic',
                            'PathAlignCritic', 'PathFollowCritic', 'PathAngleCritic', 'PreferForwardCritic'],
                'PreferForwardCritic': {'cost_weight': 5.0},
                'CostCritic': {'consider_footprint': True, 'collision_cost': 1000000.0}}
    if choice['controller'] == 'nmpc':
        # Dual-steer sampling nonlinear MPC (steering angles/rates + terminal pose).
        base = alternative_controller(model, {'planner': choice['planner'], 'controller': 'mppi'},
                                      top, bottom, accel, profile, fields)
        base.update(plugin='mrp_terminal::NmpcController',
                    cruise_plugin='nav2_mppi_controller::MPPIController',
                    terminal_range=CAPTURE_M, terminal_band=GOAL_XY_M,
                    terminal_speed=min(float(top[0]), .5), terminal_yaw_rate=float(top[2]),
                    terminal_accel=float(accel[0]), terminal_angular_accel=float(accel[2]),
                    terminal_position_gain=.8, terminal_heading_gain=4.,
                    terminal_lateral=bool(top[1] > 0),
                    terminal_lateral_speed=float(top[1] if top[1] > 0 else .0),
                    terminal_lateral_gain=.8)
        return base
    return None


def navigation_identity(model, params, namespace):
    """Compare the actual compiled inputs across Studio and the ROS worker.
    Only the per-run namespace varies. Include the selected primitive bytes,
    since two installations may contain different files at the same path.
    """
    import hashlib
    def digest(data):
        return hashlib.sha256(data).hexdigest()

    def canonical(value):
        if isinstance(value, str):
            for prefix in ('/', ''):
                if value.startswith(prefix + namespace + '/'):
                    return prefix + 'robot/' + value[len(prefix + namespace + '/'):]
        if isinstance(value, list):
            return [canonical(item) for item in value]
        return value

    groups = parameter_groups(params)
    parts = {node: {k: canonical(v) for k, v in fields.items()} for node, fields in groups.items()}
    parts['vehicle'] = model.snapshot()
    identity = {key: digest(json.dumps(value, sort_keys=True, allow_nan=False).encode())
                for key, value in parts.items()}
    path = groups['planner_server'].get('GridBased.lattice_filepath')
    if path:
        identity['lattice'] = digest((Path(__file__).resolve().parents[1] / path).read_bytes())
    return identity


def check_navigation_identity(case, params):
    if not case.project or 'navigation_identity' not in case.project:
        return
    actual = navigation_identity(case.model, params, case.frame('base_link').split('/')[0])
    expected = case.project['navigation_identity']
    changed = sorted(k for k in actual.keys() | expected.keys() if actual.get(k) != expected.get(k))
    if changed:
        raise ValueError('预演配置与 Studio 不一致，启动前已拦截，差异模块 ' + ', '.join(changed))
    case.navigation_identity = actual


def parameter_groups(snapshot):
    """Use ROS service names and dotted parameter names, including nested costmaps."""
    def leaves(values, prefix=''):
        for name, value in values.items():
            key = prefix + name
            if isinstance(value, dict):
                yield from leaves(value, key + '.')
            else:
                yield key, value

    groups = {}
    for node, tree in snapshot.items():
        if 'ros__parameters' not in tree:
            tree, node = tree[node], node + '/' + node
        groups[node] = dict(leaves(tree['ros__parameters']))
    return groups


def parameter_yaml(parameters, indent=''):
    """Emit ROS parameter mappings with JSON-quoted scalars and flow sequences."""
    lines = []
    for key, value in parameters.items():
        if isinstance(value, dict):
            lines.append(f'{indent}{key}:\n')
            lines.append(parameter_yaml(value, indent + '  '))
        else:
            scalar = json.dumps(value, allow_nan=False)
            if isinstance(value, float) and 'e' in scalar and '.' not in scalar:
                scalar = scalar.replace('e', '.0e')
            lines.append(f'{indent}{key}: {scalar}\n')
    return ''.join(lines)


# Opt-in project rehearsal only: the Jazzy controller needs a path sampling
# step before FollowPath. A production BT without that step is not equivalent.
def graceful_profile(model):
    if model.name not in ('differential', 'mecanum', 'orthogonal_omni', 'dual_steer'):
        raise ValueError('此底盘尚无 Graceful 预演模板')
    # Keep the FAB experiment explicit. Selecting only the plugin retains its defaults.
    # 不带 goal_xy/goal_yaw：微米目标不再进预设，Nav2 判据由编译口径给
    # （精停关 1 mm/1°，精停开走接管带），微米精度由精停段兑现。
    options = dict(goal_stopped=1, goal_linear_mps=.000001,
                   smoothing_hz=100., local_resolution_m=.01, progress_radius_m=.005, progress_timeout_s=20.,
                   hybrid_forward=1, max_planning_time=8.,
                   graceful_min_m=.15, graceful_max_m=.55, graceful_slowdown_m=.32, graceful_yaw_rps=.8,
                   graceful_min_yaw=.000001, graceful_rotation_scale=2., graceful_initial_yaw=.42,
                   # Prefer a final in-place turn. Explicit project overrides still win.
                   graceful_final_rotation=1, graceful_control_hz=50.)
    if model.name == 'differential':
        # An integer-degree target must be representable without changing the path endpoint.
        options.update(angle_quantization_bins=360, graceful_max_m=.45, graceful_slowdown_m=.18)
        del options['local_resolution_m']  # Preserve site settings when applying this preset.
    if model.holonomic:
        options['travel_mode'] = 2  # No lateral commands; retain real wheel/steering dynamics.
    return dict(planner='smac', controller='graceful', nav_tuning=options)


def graceful_controller(model):
    return dict(plugin='nav2_graceful_controller::GracefulController',
                min_lookahead=.25, max_lookahead=1.0, v_linear_min=1e-6,
                v_linear_max=min(float(model.forward), .5), v_angular_min_in_place=.25,
                v_angular_max=min(float(model.yaw_rate), 1.0), slowdown_radius=1.5,
                rotation_scaling_factor=.5, initial_rotation=True, initial_rotation_tolerance=.75,
                prefer_final_rotation=True, allow_backward=False)


def rotation_sample_floor(max_rate, count):
    """Smallest nonzero pure rotation in DWB's full symmetric velocity window."""
    # Jazzy inserts zero but excludes a completely stationary trajectory.
    return max_rate * (2 if count % 2 else 1) / (count - 1)


def dwb_rotation_samples(count, max_rate, stop_rate):
    """Keep the design profile unless a pure rotation cannot enter the stopped band."""
    if rotation_sample_floor(max_rate, count) < stop_rate:
        return count
    # An even grid puts two samples either side of zero. Leave 15% margin for
    # finite precision and drive response, bounded by the editor's sample limit.
    required = ceil(1. + max_rate / (.85 * stop_rate))
    return min(TUNING_LIMITS['yaw_samples'][1], max(count, required + required % 2))


def nav_parameters(case):
    base, odom = case.frame('base_link'), case.frame('odom')
    # StaticLayer resizes the global costmap to the incoming OccupancyGrid.
    grid = getattr(case, 'planning_grid', None)
    resolution = grid.resolution if grid is not None else (getattr(case, 'project', None) or {}).get('resolution')
    model = case.model
    top = [float(model.forward), float(model.lateral), float(model.yaw_rate)]
    bottom = [-float(model.reverse), -float(model.lateral), -float(model.yaw_rate)]
    if model.holonomic and not model.steering:
        # DWB/MPPI expose independent axes. Derive pure-axis limits from the
        # actual rolling rows; combined twists still need wheel saturation.
        for axis, column in enumerate(zip(*model.fixed_rows(), strict=True)):
            cap = min(w.radius * w.max_rad_s / abs(gain)
                      for w, gain in zip(model.wheels, column, strict=True) if gain)
            top[axis] = min(top[axis], cap)
            bottom[axis] = max(bottom[axis], -cap)
    # Restrict only the navigation controller. Precision and bay manoeuvres
    # use the original wheel geometry and a separate command owner.
    policy = effective_travel_policy(model, case.settings)
    if policy == 'no_strafe' and model.steering and (case.settings.get('navigation', {}).get('controller') == 'nmpc'
                                                   or tuning(case.settings).get('terminal_range_m')):
        raise ValueError('双舵轮 NMPC 需要横移能力，请使用直道车头向前或自由全向')
    if policy == 'no_strafe':
        bottom[1] = top[1] = 0.0
        if case.settings.get('navigation', {}).get('controller') == 'graceful':
            bottom[0] = 0.0
    accel = [float(model.linear_accel), float(model.linear_accel) if top[1] else 0.0, float(model.angular_accel)]
    choice = navigation_selection(case.settings, model)
    graceful = choice['controller'] == 'graceful'
    if graceful:
        values = tuning(case.settings)
        if model.name == 'carter' or values.get('terminal_range_m'):
            raise ValueError('Graceful 仅支持参考底盘，不可叠加末段插件')
        if model.holonomic and values.get('travel_mode', 2) != 2:
            raise ValueError('Graceful 只支持前进与转向，请重新应用该组合预设或选择全向控制器')
        if values.get('graceful_min_m', .25) > values.get('graceful_max_m', 1.0):
            raise ValueError('Graceful 最小前视距离不能大于最大前视距离')
    profile = vehicle_profile(model, case.settings)
    safety = safety_configuration(model, case.settings, profile, resolution=resolution)
    if safety['errors']:
        raise ValueError('；'.join(safety['errors']))
    limits = safety['effective']
    profile.update({k:limits[k] for k in MAP_LIMITS})
    if case.settings.get('fleet', {}).get('pullouts'):
        # The winning vehicle may have to wait through a 45 s retreat.
        profile['progress_timeout_s'] = max(50., profile['progress_timeout_s'])
    vx_samples, vy_samples, yaw_samples = profile['dwb_samples']
    if policy == 'no_strafe':
        vy_samples = 1
    options = tuning(case.settings)
    arrival = {k: float(options.get(k, spec[2])) for k, spec in ARRIVAL.items()}
    if choice['controller'] == 'dwb' and arrival['goal_stopped'] and 'yaw_samples' not in options:
        yaw_samples = dwb_rotation_samples(yaw_samples, top[2], arrival['goal_angular_rps'])
    # FollowPath checks its path end. Reserve part of the requested handoff
    # tolerance for the difference between that end and the original goal.
    for goal_key, reserve in (('goal_xy_m', 'path_xy_reserve_m'), ('goal_yaw_rad', 'path_yaw_reserve_rad')):
        if arrival[reserve]:
            if options.get('rpp_center_budget') or arrival['terminal_range_m']:
                raise ValueError('规划终点预留不能与中心误差分配或平台末段跟踪叠加')
            # Decimal editor values such as 0.002005 - 0.002 must land
            # exactly on the 5 µm limit, even after JSON round trips.
            from decimal import Decimal
            arrival[goal_key] = float(Decimal(str(arrival[goal_key])) - Decimal(str(arrival[reserve])))
            if arrival[goal_key] < TUNING_LIMITS[goal_key][0]:
                raise ValueError(ARRIVAL[reserve][0] + '过大，扣除后低于 Nav2 最小收敛阈值')
    fields = {k: float(options.get(k, field[0])) for k, field in CONTROL_FIELDS.items()}
    fields['hybrid_forward'] = options.get('hybrid_forward', 0)
    controller = (graceful_controller(model) if graceful else
                  alternative_controller(model, choice, top, bottom, accel, profile, fields))
    if choice['controller'] == 'rpp':
        controller['inflation_cost_scaling_factor'] = float(limits['local_decay'])
        controller['use_velocity_scaled_lookahead_dist'] = scaled_rpp_lookahead(options)
    if choice['controller'] in ('mppi', 'nmpc'):
        for key, critic in (('mppi_goal_weight', 'GoalCritic'), ('mppi_path_follow_weight', 'PathFollowCritic')):
            if key in options:
                controller[critic] = {'cost_weight': fields[key]}
        controller['batch_size'] = int(options.get('batch_size', MPPI_BATCH))
    slow = case.settings.get('low_rtf',False)
    if slow:
        vx_samples,vy_samples,yaw_samples = min(vx_samples,15),min(vy_samples,7),min(yaw_samples,13)
        if choice['controller']=='mppi':
            controller['batch_size'] = min(controller['batch_size'], 512)

    def node(**parameters):
        return {'ros__parameters': dict(use_sim_time=True, **parameters)}

    from vehicle_core.mounted_navigation import sources
    mounted = sources(model, case.settings)

    def costmap(local):
        layers = ['static_layer', 'obstacle_layer', 'inflation_layer']
        # 相对话题 'scan' 会解析到 /robot01/global_costmap/scan 无人发布——必须写绝对路径
        # （12-16 目标机修复，快照缺失）
        scan_topic = '/' + base.split('/')[0] + '/scan'
        scope = 'local' if local else 'global'
        params = dict(global_frame=odom if local else 'map', robot_base_frame=base,
                      update_frequency=float(limits[scope+'_update_hz']), publish_frequency=float(limits[scope+'_publish_hz']),
                      resolution=float(limits['local_resolution_m']) if local else float(resolution or .05), transform_tolerance=0.3, footprint=json.dumps(model.footprint),
                      # Map discretization does not guarantee any physical clearance.
                      footprint_padding=float(safety['padding_m']),
                      track_unknown_space=not local, plugins=layers,
                      always_send_full_costmap=True,
                      static_layer={'plugin': 'nav2_costmap_2d::StaticLayer', 'map_topic': '/map',
                                    'map_subscribe_transient_local': True, 'enabled': True},
                      obstacle_layer={'plugin': 'nav2_costmap_2d::ObstacleLayer', 'observation_sources': 'scan',
                                      'enabled': True, 'combination_method': 1,
                                      'scan': {'topic': scan_topic,
                                               'data_type': 'LaserScan', 'marking': True,
                                               'clearing': True, 'inf_is_valid': True, 'max_obstacle_height': float(model.envelope_height),
                                               'obstacle_min_range': 0.0, 'raytrace_min_range': 0.0,
                                               'obstacle_max_range': float(limits['mark_range_m']), 'raytrace_max_range': float(limits['clear_range_m'])}},
                      inflation_layer={'plugin': 'nav2_costmap_2d::InflationLayer',
                                       'inflation_radius': float(profile['local_inflation_m' if local else 'global_inflation_m']),
                                       'cost_scaling_factor': float(limits[scope+'_decay'])})
        if mounted:
            layer = params['obstacle_layer']
            template = layer.pop('scan')
            layer['observation_sources'] = ' '.join(mounted)
            for topic in mounted:
                layer[topic] = dict(template, topic='/' + base.split('/')[0] + '/' + topic,
                                    expected_update_rate=float(limits['scan_timeout_s']))
        if separate_obstacles(case.settings):
            layers.insert(-1, 'vehicle_layer')
            # 相对话题会解析到 costmap 节点私有命名空间无人发布——必须写绝对路径
            # （12-16 目标机修复，快照缺失）
            params['obstacle_layer']['scan']['topic'] = '/' + base.split('/')[0] + '/' + SCENE_SCAN
            params['vehicle_layer'] = deepcopy(params['obstacle_layer'])
            params['vehicle_layer']['scan']['topic'] = '/' + base.split('/')[0] + '/' + PLANNING_SCAN
        if local:
            params.update(rolling_window=True, width=int(profile['window_m']), height=int(profile['window_m']))
        return node(**params)

    params = {
        'bt_navigator': node(global_frame='map', robot_base_frame=base, odom_topic='odom',
                             bt_loop_duration=10, default_server_timeout=20, wait_for_service_timeout=1000,
                             navigators=['navigate_to_pose'], navigate_to_pose={
                                 'plugin': 'nav2_bt_navigator::NavigateToPoseNavigator'},
                             **({'plugin_lib_names': ['mrp_resample_goal_bt_node']} if graceful else {})),
        'controller_server': node(
            controller_frequency=20.0, enable_stamped_cmd_vel=True, odom_topic='odom',
            # Jazzy retries NoValidControl with zero commands. Downstream speed
            # limiting and the progress check have separate timing contracts.
            costmap_update_timeout=0.3, failure_tolerance=1.0, use_realtime_priority=False,
            min_x_velocity_threshold=0.0001, min_y_velocity_threshold=0.001, min_theta_velocity_threshold=0.0001,
            progress_checker_plugins=['progress_checker'], goal_checker_plugins=['goal_checker'],
            controller_plugins=['FollowPath'], progress_checker={
                'plugin': 'nav2_controller::SimpleProgressChecker', 'required_movement_radius': arrival['progress_radius_m'],
                'movement_time_allowance': float(profile['progress_timeout_s'])}, goal_checker={
                'plugin': 'nav2_controller::SimpleGoalChecker', 'xy_goal_tolerance': arrival['goal_xy_m'],
                'yaw_goal_tolerance': arrival['goal_yaw_rad'], 'stateful': True},
            FollowPath=controller if controller is not None else {
                'plugin': 'dwb_core::DWBLocalPlanner', 'min_vel_x': bottom[0], 'max_vel_x': top[0] * options.get('dwb_forward_ratio', 1.),
                'min_vel_y': bottom[1], 'max_vel_y': top[1], 'max_vel_theta': top[2],
                'min_speed_xy': 0.0, 'max_speed_xy': max(top[0], top[1], -bottom[0]), 'min_speed_theta': 0.0,
                'acc_lim_x': accel[0], 'acc_lim_y': accel[1], 'acc_lim_theta': accel[2],
                'decel_lim_x': -accel[0], 'decel_lim_y': -accel[1], 'decel_lim_theta': -accel[2],
                'vx_samples': vx_samples, 'vy_samples': vy_samples,
                'vtheta_samples': yaw_samples, 'sim_time': float(profile['dwb_sim_time_s']),
                'linear_granularity': fields['dwb_linear_step_m'], 'angular_granularity': fields['dwb_angular_step_rad'], 'transform_tolerance': 0.2,
                'xy_goal_tolerance': arrival['goal_xy_m'],
                'trans_stopped_velocity': arrival['goal_linear_mps'] if arrival['goal_stopped'] else 0.03,
                'critics': ['RotateToGoal', 'Oscillation', 'ObstacleFootprint', 'GoalAlign', 'PathAlign',
                            'PathDist', 'GoalDist'],
                # Official Carter Jazzy DWB look-ahead and final rotation tuning;
                # use the production footprint critic instead of point-based BaseObstacle.
                'ObstacleFootprint.scale': fields['dwb_obstacle_scale'],
                'PathAlign.scale': fields['dwb_path_align_scale'],
                'GoalAlign.scale': fields['dwb_goal_align_scale'],
                'PathAlign.forward_point_distance': 0.1, 'GoalAlign.forward_point_distance': 0.1,
                'PathDist.scale': fields['dwb_path_dist_scale'],
                'GoalDist.scale': fields['dwb_goal_dist_scale'],
                'RotateToGoal.scale': fields['dwb_rotate_scale'],
                'RotateToGoal.slowing_factor': 5.0, 'RotateToGoal.lookahead_time': -1.0,
                'debug_trajectory_details': False, 'short_circuit_trajectory_evaluation': True}),
        'local_costmap': {'local_costmap': costmap(True)},
        'global_costmap': {'global_costmap': costmap(False)},
        'planner_server': node(expected_planner_frequency=10.0 if choice['planner'] == 'navfn' else 2.0,
                               planner_plugins=['GridBased'], GridBased=planner_parameters(model, choice, options, resolution=resolution)),
        'smoother_server': node(smoother_plugins=['simple_smoother'], simple_smoother={
            'plugin': 'nav2_smoother::SimpleSmoother', 'max_its': 1000, 'do_refinement': True, 'tolerance': 1.0e-10}),
        'behavior_server': node(
            enable_stamped_cmd_vel=True, local_frame=odom, global_frame='map', robot_base_frame=base,
            cycle_frequency=5.0, transform_tolerance=0.3, simulate_ahead_time=2.0,
            local_costmap_topic='local_costmap/costmap_raw', local_footprint_topic='local_costmap/published_footprint',
            behavior_plugins=['spin', 'backup', 'drive_on_heading', 'wait'],
            spin={'plugin': 'nav2_behaviors::Spin'}, backup={'plugin': 'nav2_behaviors::BackUp'},
            drive_on_heading={'plugin': 'nav2_behaviors::DriveOnHeading'}, wait={'plugin': 'nav2_behaviors::Wait'},
            max_rotational_vel=top[2], min_rotational_vel=min(0.15, top[2]),
            rotational_acc_lim=float(model.angular_accel)),
        'velocity_smoother': node(
            enable_stamped_cmd_vel=True, smoothing_frequency=arrival['smoothing_hz'], odom_topic='odom', feedback='OPEN_LOOP',
            scale_velocities=bool(top[1]), odom_duration=0.1,
            max_velocity=top, min_velocity=bottom, max_accel=accel, max_decel=[-x for x in accel],
            deadband_velocity=[0.0, 0.0, 0.0], velocity_timeout=float(limits['velocity_timeout_s'])),
        'collision_monitor': node(
            enable_stamped_cmd_vel=True, base_frame_id=base, odom_frame_id=odom,
            state_topic='collision_monitor_state', base_shift_correction=True,
            cmd_vel_in_topic='cmd_vel_smoothed', cmd_vel_out_topic=NAV_TOPIC, source_timeout=float(limits['scan_timeout_s']),
            transform_tolerance=0.3, stop_pub_timeout=0.4, polygons=['FootprintApproach'],
            FootprintApproach={'type': 'polygon', 'action_type': 'approach',
                               'footprint_topic': 'local_costmap/published_footprint', 'min_points': 1,
                               'time_before_collision': float(limits['collision_horizon_s']), 'simulation_time_step': 0.05, 'enabled': True},
            observation_sources=['scan'], scan={'type': 'scan', 'topic': 'scan', 'enabled': True}),
    }
    if arrival['goal_stopped']:
        server = params['controller_server']['ros__parameters']
        # Do not round a still-moving odometry sample to zero before the stop check.
        for axis in ('x', 'y'):
            key = f'min_{axis}_velocity_threshold'
            server[key] = min(server[key], arrival['goal_linear_mps'] / 2)
        server['goal_checker'].update(
            plugin='nav2_controller::StoppedGoalChecker', stateful=False,
            trans_stopped_velocity=arrival['goal_linear_mps'], rot_stopped_velocity=arrival['goal_angular_rps'])
    follow = params['controller_server']['ros__parameters']['FollowPath']
    override_owners = ('mppi', 'nmpc') if choice['controller'] == 'nmpc' else (choice['controller'],)
    for owner in override_owners:
        for suffix, value in plugin_overrides(owner, options):
            if suffix.endswith('.cost_weight'):
                critic, field = suffix.split('.')
                follow.setdefault(critic, {})[field] = value
            else:
                follow[suffix] = value
    if policy == 'axis':
        # The reference is the directed straight segment of the local path.
        # A long payload requires more run-up. Keep enough forward path in
        # the local controller; do not borrow a radius from the global planner.
        span = max(x for x, _ in model.footprint) - min(x for x, _ in model.footprint)
        length = max(1.25, round(1.25 * span, 3))
        tolerance = max(.05, min(.10, 2. * (resolution or .05)))
        if choice['controller'] == 'dwb':
            follow['critics'].append('MrpAxis')
            follow['MrpAxis.class'] = 'mrp_terminal::DwbAxisCritic'
            follow['MrpAxis.scale'] = float(options.get('dwb_axis_scale', EXTRA['dwb_axis_scale'][4]))
            follow['MrpAxis.straight_length'] = length
            follow['MrpAxis.straight_tolerance'] = tolerance
            follow['forward_prune_distance'] = max(2., length+.25)
        else:
            follow['critics'].append('MrpAxisCritic')
            follow['MrpAxisCritic'] = dict(cost_weight=float(options.get('mppi_axis_weight', EXTRA['mppi_axis_weight'][4])),
                                            straight_length=length, straight_tolerance=tolerance)
            follow['prune_distance'] = max(1.5, length+.25)
            follow.setdefault('PathAngleCritic', {})['mode'] = 1
            if 'mppi_prefer_forward_weight' not in options:
                follow['PreferForwardCritic']['cost_weight'] = 0.0
    if graceful:
        hz = float(options.get('graceful_control_hz', 20.))
        if hz > arrival['smoothing_hz']:
            raise ValueError('速度平滑频率不得低于 Graceful 控制频率')
        params['controller_server']['ros__parameters']['controller_frequency'] = hz
        follow['v_linear_max'] = min(top[0], follow['v_linear_max'])
        follow['v_angular_max'] = min(top[2], follow['v_angular_max'])
        if follow['v_linear_min'] > follow['v_linear_max']:
            raise ValueError('Graceful 最低线速度超过实际巡航上限')
    if choice['controller'] == 'rpp':
        server = params['controller_server']['ros__parameters']
        hz = float(options.get('rpp_control_hz', 20.))
        if hz > arrival['smoothing_hz']:
            raise ValueError('速度平滑频率不得低于 RPP 控制频率')
        server['controller_frequency'] = hz
        follow['rotate_to_heading_angular_vel'] = min(top[2], follow['rotate_to_heading_angular_vel'])
        follow['max_angular_accel'] = min(float(accel[2]), follow['max_angular_accel'])
        if options.get('rpp_center_budget'):
            if not arrival['goal_stopped']:
                raise ValueError('中心误差分配要求 RPP 和停速检查')
            offset = hypot(model.center_x, model.center_y)
            if offset:
                # Chord displacement <= offset * abs(delta_yaw). Round down to a microradian.
                half = arrival['goal_xy_m']/2
                server['goal_checker'].update(xy_goal_tolerance=half,
                    yaw_goal_tolerance=min(arrival['goal_yaw_rad'], int(half/offset*1e6)/1e6))
    if arrival['terminal_range_m']:
        if not arrival['goal_stopped']:
            raise ValueError('末段跟踪必须启用停速检查')
        if arrival['terminal_range_m'] <= arrival['goal_xy_m'] or options.get('navfn_final_heading') and choice['planner'] == 'navfn':
            raise ValueError('末段跟踪距离必须大于接管半径，并使用指定目标朝向')
        speed = next(follow[k] for k in ('max_vel_x', 'vx_max', 'desired_linear_vel') if k in follow)
        terminal_plugin = terminal_controller(model)
        cruise_plugin = follow.get('cruise_plugin', follow['plugin'])
        if cruise_plugin == terminal_plugin:
            cruise_plugin = 'nav2_mppi_controller::MPPIController'
        follow.update(cruise_plugin=cruise_plugin, plugin=terminal_plugin,
                      terminal_range=arrival['terminal_range_m'], terminal_band=params['controller_server']['ros__parameters']['goal_checker']['xy_goal_tolerance'],
                      terminal_position_gain=arrival['terminal_position_gain'],
                      terminal_heading_gain=arrival['terminal_heading_gain'],
                      terminal_speed=float(speed), terminal_yaw_rate=top[2], terminal_accel=accel[0],
                      terminal_angular_accel=accel[2])
        if terminal_plugin == 'mrp_terminal::OmniController' and policy != 'no_strafe':
            follow['terminal_damping'] = float(options.get('terminal_damping', 0.))
        if model.holonomic and policy != 'no_strafe':
            lateral_speed = min(options.get('terminal_lateral_speed', top[1]), top[1])
            lateral_gain = options.get('terminal_lateral_gain', arrival['terminal_position_gain'])
            follow.update(terminal_lateral=True, terminal_lateral_speed=float(lateral_speed),
                          terminal_lateral_gain=float(lateral_gain))
    if follow['plugin'] == 'mrp_terminal::NmpcController':
        follow.update(nmpc_steering_parameters(model, options))
        if choice['controller'] != 'nmpc':
            follow['terminal_cruise_first'] = True
        if policy == 'axis':
            follow.update(terminal_straight_length=length, terminal_straight_tolerance=tolerance)
        follow['terminal_band'] = params['controller_server']['ros__parameters']['goal_checker']['xy_goal_tolerance']
    if mounted:
        monitor = params['collision_monitor']['ros__parameters']
        template = monitor.pop('scan')
        monitor['observation_sources'] = list(mounted)
        for topic in mounted:
            monitor[topic] = dict(template, topic=topic)
    return params
