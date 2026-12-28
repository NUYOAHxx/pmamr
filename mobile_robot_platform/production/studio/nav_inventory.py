"""Read-only inventory derived from the same vehicle and Nav2 snapshot as the preview."""
import json
from functools import lru_cache
from math import hypot
from pathlib import Path

from tools.planar_field import HEARTBEAT_S, PRECISION_TIMEOUT_S, PROJECT_HOLD_S
from vehicle_core.course import DT
from vehicle_core.nav_config import arrival_limits
from vehicle_core.nav_config import (NAV_FIELDS, editor_profile, hybrid_radius, parameter_groups,
                                     planner_parameters, rotation_sample_floor, travel_policy)
from .nav_review import generated_values, inactive_fields


@lru_cache(maxsize=12)
def _metadata(path, mtime):
    return json.loads(path.read_text())['lattice_metadata']


def lattice_metadata(relative):
    path = Path(__file__).resolve().parents[1] / relative
    return _metadata(path, path.stat().st_mtime_ns)


def turning(model, settings, planner):
    reach = max(hypot(x, y) for x, y in model.footprint)
    if 'minimum_turning_radius' in planner:
        radius = planner['minimum_turning_radius']
        auto = hybrid_radius(model, settings['navigation'])
        source = '项目覆盖' if 'minimum_turning_radius' in settings['nav_tuning'] else '随包络计算'
        return dict(kind='hybrid', reach=reach, radius=radius, auto=auto, source=source,
                    curve_speed=min(model.forward, radius * model.yaw_rate))
    if 'lattice_filepath' in planner:
        meta = lattice_metadata(planner['lattice_filepath'])
        return dict(kind='lattice', reach=reach, radius=meta['turning_radius'], source='运动基元固定',
                    grid=meta['grid_resolution'], headings=meta['num_of_headings'])
    return dict(kind='grid', reach=reach, source='二维栅格搜索')


def inventory(draft, model, settings, params, preview, safety):
    """Keep requested values, actual generated leaves and unbound references separate."""
    turn = turning(model, settings, preview['planner'])
    inactive = inactive_fields(draft, model, preview)
    defaults = dict(editor_profile(model), **safety['defaults'])
    defaults.update(preview['arrival_defaults'])
    # The same holonomic model uses Smac 2D with MPPI but Hybrid with Graceful.
    # Query the actual planner family, not the template used for a blank vehicle.
    plan_defaults = planner_parameters(model, settings['navigation'])
    for key in ('tolerance', 'max_planning_time', 'minimum_turning_radius',
                'angle_quantization_bins', 'reverse_penalty'):
        if key in plan_defaults:
            defaults[key] = plan_defaults[key]
    if 'non_straight_penalty' in plan_defaults:
        defaults['smac_non_straight'] = plan_defaults['non_straight_penalty']
    main = preview['controllers']['FollowPath']
    for key in ('terminal_lateral_speed', 'terminal_lateral_gain'):
        if key in main and key not in draft.nav_tuning:
            defaults[key] = main[key]
    auto_yaw = (draft.controller == 'dwb' and 'yaw_samples' not in draft.nav_tuning
                and 'rot_stopped_velocity' in preview['goal'])
    if auto_yaw:
        defaults['yaw_samples'] = main['vtheta_samples']
    locked = {}
    if model.holonomic and draft.controller == 'graceful':
        defaults['travel_mode'] = 2
        locked['travel_mode'] = 'Graceful 只支持纵向运动与转向'
    if draft.controller == 'nmpc':
        defaults['terminal_range_m'] = main['terminal_range']
        locked['terminal_range_m'] = 'NMPC 自带末段控制，接管距离见节点配置'
    if draft.controller == 'graceful':
        locked['terminal_range_m'] = 'Graceful 不叠加平台末段控制'
    if travel_policy(model, settings) == 'axis':
        defaults['mppi_prefer_forward_weight'] = 0.
    fields = {}
    for key in NAV_FIELDS:
        values = {} if key in inactive else generated_values(key, preview)
        if key in preview.get('planar_overrides', {}):
            source = '进场实验 · 仅预演' if draft.hybrid_approach else '单点精停交接 · 仅预演'
            locked[key] = '关闭进场实验后恢复项目值' if draft.hybrid_approach else '关闭精停后恢复直达预设'
        elif key == 'local_resolution_m' and draft.nav_tuning.get(key) == defaults[key]:
            source = '固定值与当前地图相同'
        elif key in draft.nav_tuning:
            source = '项目覆盖'
        elif key == 'local_resolution_m':
            source = '跟随静态地图'
        elif key == 'yaw_samples' and auto_yaw:
            source = '角速度与停稳门槛推导'
        elif key in preview['arrival_defaults']:
            source = '交接默认'
        elif key == 'minimum_turning_radius' and turn['kind'] == 'hybrid':
            source = turn['source']
        elif not values:
            source = '未写入'
        elif key in ('local_inflation_m', 'global_inflation_m', 'window_m', 'mark_range_m',
                     'clear_range_m', 'collision_horizon_s'):
            source = '车辆与场景推导'
        else:
            source = '平台默认'
        fields[key] = dict(source=source, reason=inactive.get(key), locked=locked.get(key), writes=values)
    rows = []

    def add(group, key, label, value, source, unit=''):
        rows.append(dict(group=group, key=key, label=label, value=value, source=source, unit=unit))

    if draft.controller == 'dwb' and 'rot_stopped_velocity' in preview['goal']:
        floor = rotation_sample_floor(main['max_vel_theta'], main['vtheta_samples'])
        status = '达到或超过停稳门槛，可能振荡' if floor >= preview['goal']['rot_stopped_velocity'] else '低于停稳门槛'
        add('DWB 旋转采样', 'dwb.rotation_floor', '全速度窗口最小非零原地转速', floor, status, 'rad/s')
    if travel_policy(model, settings) == 'axis':
        scorer = main.get('MrpAxisCritic') or {k.removeprefix('MrpAxis.'):v for k,v in main.items()
                                              if k.startswith('MrpAxis.')}
        for k, label, how in [('straight_length', '直道判断前视长度', '随车辆与载荷包络计算'),
                              ('straight_tolerance', '直线最大偏离容差', '随全局栅格计算')]:
            if k in scorer:
                add('直道车头向前', k, label, scorer[k], how, 'm')
    for key, label, unit in [('length', '车长', 'm'), ('width', '车宽', 'm'), ('height', '车高', 'm'),
                             ('center_x', '几何中心 X', 'm'), ('center_y', '几何中心 Y', 'm'),
                             ('envelope_height', '含载荷高度', 'm'), ('envelope', '包络边界 x₀, y₀, x₁, y₁', 'm'),
                             ('payload', '载荷长宽高与中心偏移', 'm'), ('forward', '前进上限', 'm/s'),
                             ('reverse', '倒车上限', 'm/s'), ('lateral', '横移上限', 'm/s'),
                             ('yaw_rate', '转向上限', 'rad/s'), ('linear_accel', '线加速度', 'm/s²'),
                             ('angular_accel', '角加速度', 'rad/s²'), ('fine_speed', '精停上限', 'm/s')]:
        add('车辆与载荷', 'vehicle.'+key, label, getattr(model, key), '当前车辆', unit)
    if draft.structure and draft.structure.values.get('loaded'):
        from vehicle_core.mechanics import controls
        specs = controls(model.name)['controls']
        for key in ('load_speed_pct', 'load_accel_pct'):
            value = draft.structure.values.get(key, specs[key]['value'])
            add('车辆与载荷', 'vehicle.'+key, '带载速度比例' if key == 'load_speed_pct' else '带载加速度比例',
                value, '车辆设计 · 载荷', '%')
    for wheel in model.snapshot()['wheels']:
        for key, value in wheel.items():
            if key != 'name':
                add('轮组', f"{wheel['name']}.{key}", key, value, '当前车辆')
    for key, label, unit in [('padding_m','静态外扩','m'), ('radius_m','含净距外接半径','m'),
                             ('reaction_s','估计反应时间','s'), ('braking_m','制动距离','m'),
                             ('stopping_m','反应与制动距离','m'), ('stop_time_s','反应与制动时间','s'),
                             ('prediction_m','控制器前视距离','m'), ('minimum_window_m','局部窗口下限','m'),
                             ('minimum_mark_m','障碍标记距离下限','m')]:
        add('安全计算', 'safety.'+key, label, safety[key], '车辆与场景推导', unit)
    for key, value in safety['scan'].items():
        add('安全计算', 'scan.'+key, key, value, '传感器配置')
    xy, yaw = arrival_limits(preview.get('arrival_profile'))
    for key, label, value, unit in [('heartbeat_s', '心跳保护', HEARTBEAT_S, 's'), ('dt', '仿真步长', DT, 's'),
                                    ('precision_timeout_s','精停时限',PRECISION_TIMEOUT_S,'s'),
                                    ('center_m','最终中心误差上限',xy,'m'),
                                    ('heading_rad','最终航向误差上限',yaw,'rad'),
                                    ('hold_s','连续停稳时长',PROJECT_HOLD_S,'s')]:
        add('二维验收', 'planar.'+key, label, value, '平台固定', unit)
    return dict(turn=turn, fields=fields, rows=rows, nodes=parameter_groups(params),
                defaults={k: v for k, v in defaults.items() if k in NAV_FIELDS})
