"""Explain the gap between draft overrides and the generated vehicle configuration."""
from math import log
from vehicle_core.nav_fields import EXTRA
from vehicle_core.nav_config import RPP_SPEED, MPPI_BATCH, CONTROL_FIELDS, SAFETY_FIELDS, vehicle_profile, NAV_FIELDS, planner_family


def preview_values(model, params):
    server = params['controller_server']['ros__parameters']
    return dict(control_hz=server['controller_frequency'], forward=model.forward, planner=params['planner_server']['ros__parameters']['GridBased'],
                controllers={name: server[name] for name in server['controller_plugins']},
                progress=server['progress_checker'], goal=server['goal_checker'],
                costmaps={scope:params[scope+'_costmap'][scope+'_costmap']['ros__parameters']
                          for scope in ('local','global')},
                monitor=params['collision_monitor']['ros__parameters'],
                smoother=params['velocity_smoother']['ros__parameters'])


def generated_values(key, preview):
    """Resolve actual draft writes, including dotted DWB and nested MPPI critics."""
    field = NAV_FIELDS[key]
    path = field['binding']
    if key in ('graceful_control_hz', 'rpp_control_hz'):
        return {path: preview['control_hz']}
    if key == 'rpp_center_budget':
        return {'controller_server.goal_checker.'+k: preview['goal'][k] for k in ('xy_goal_tolerance','yaw_goal_tolerance')}
    if key == 'hybrid_forward':
        main = preview['controllers']['FollowPath']
        return {path: preview['planner']['motion_model_for_search'], **{
            'controller_server.FollowPath.'+k: main[k] for k in ('allow_reversing', 'use_rotate_to_heading') if k in main}}
    if key in ('goal_xy_m', 'goal_linear_mps'):
        prop = path.rsplit('.', 1)[1]
        return {path: preview['goal'][prop], **{
            f'controller_server.{name}.{prop}': data[prop]
            for name, data in preview['controllers'].items() if prop in data}}
    if key == 'terminal_range_m' and 'terminal_range' not in preview['controllers']['FollowPath']:
        return {'controller_server.FollowPath.plugin': preview['controllers']['FollowPath']['plugin']}
    if key == 'travel_mode':
        # Include the actual velocity window and the presence of the axis critic.
        return {'controller_server.controller_plugins': list(preview['controllers']), **{
            f'controller_server.{name}.{k}': data[k]
            for name, data in preview['controllers'].items()
            for k in ('motion_model', 'vx_min', 'vy_max', 'min_vel_x', 'min_vel_y', 'max_vel_y', 'critics', 'MrpAxis.scale', 'MrpAxis.class')
            if k in data}}
    if key == 'smac_cost':
        suffix = 'cost_penalty' if 'cost_penalty' in preview['planner'] else 'cost_travel_multiplier'
        path = 'planner_server.GridBased.' + suffix
    if key in ('mark_range_m', 'clear_range_m'):
        suffix = path.split('.')[-1]
        return {f'{scope}_costmap.obstacle_layer.{source}.{suffix}': layer[source][suffix]
                for scope, costmap in preview['costmaps'].items()
                for layer in [costmap['obstacle_layer']] for source in layer['observation_sources'].split()}
    if key == 'window_m':
        return {'local_costmap.'+k: preview['costmaps']['local'][k] for k in ('width', 'height')}
    roots = {'controller_server.goal_checker': preview['goal'], 'planner_server.GridBased': preview['planner'], 'controller_server.progress_checker': preview['progress'],
             'velocity_smoother': preview['smoother'], 'collision_monitor': preview['monitor'],
             **{scope+'_costmap': data for scope, data in preview['costmaps'].items()}}
    paths = [path]
    if path.startswith('controller_server.FollowPath.'):
        roots.update({'controller_server.'+name: data for name, data in preview['controllers'].items()})
        paths = [path.replace('FollowPath', name) for name in preview['controllers']]
    result = {}
    for binding in paths:
        for root, values in roots.items():
            if not binding.startswith(root+'.'):
                continue
            rest = binding[len(root)+1:]
            while isinstance(values, dict) and rest not in values and '.' in rest:
                name, rest = rest.split('.', 1)
                values = values.get(name)
            if isinstance(values, dict) and rest in values:
                result[binding] = values[rest]
    return result


def inactive_fields(draft, model, preview):
    main = preview['controllers']['FollowPath']
    inactive = {}
    for key in NAV_FIELDS:
        owner = NAV_FIELDS[key]['owner']
        if owner == 'hybrid' and 'motion_model_for_search' not in preview['planner'] and not (
                planner_family(draft.planner) == 'lattice' and key in ('reverse_penalty', 'smac_non_straight')):
            inactive[key] = '仅用于 Smac Hybrid'
        elif key == 'reverse_penalty' and preview['planner'].get('motion_model_for_search') == 'DUBIN':
            inactive[key] = 'Dubins 路径没有倒车段'
        elif key == 'reverse_penalty' and preview['planner'].get('allow_reverse_expansion') is False:
            inactive[key] = '当前 State Lattice 不展开倒车基元'
        elif owner and owner not in ('hybrid', planner_family(draft.planner), draft.controller) and not (
                (planner_family(draft.planner) == 'lattice' and owner == 'smac') or
                (draft.controller == 'nmpc' and owner == 'mppi')):
            inactive[key] = '仅用于 ' + owner.upper()
        elif (key.startswith('terminal_nmpc_') or key == 'terminal_fine_switch') and not main['plugin'].endswith('::NmpcController'):
            inactive[key] = '仅在双舵轮 NMPC 控制器下生效'
        elif key.startswith('terminal_lateral_') and key not in main:
            inactive[key] = '仅在三轴末段控制下生效'
        elif key == 'terminal_damping' and 'terminal_damping' not in main:
            inactive[key] = '仅在麦克纳姆或正交全向启用三轴末段控制时生效'
        elif main['plugin'].endswith('::NmpcController') and key in (
                'terminal_position_gain', 'terminal_heading_gain', 'terminal_lateral_gain', 'terminal_lateral_speed'):
            inactive[key] = 'NMPC 不使用通用末段控制增益或横移速度'
        elif key in ('terminal_position_gain', 'terminal_heading_gain') and 'terminal_range' not in main:
            inactive[key] = '未启用末段跟踪，原生控制器不读取此增益'
        elif key in ('goal_linear_mps', 'goal_angular_rps') and 'trans_stopped_velocity' not in preview['goal']:
            inactive[key] = '仅在到达判据选择位置、朝向与速度时启用'
        elif key in ('mppi_axis_weight', 'dwb_axis_scale') and not generated_values(key, preview):
            inactive[key] = '仅用于全向底盘的直道车头向前策略'
        elif key == 'travel_mode' and not model.holonomic:
            inactive[key] = '仅用于全向底盘'
        elif key in ('vy_samples', 'mppi_vy_std') and not main.get('max_vel_y', main.get('vy_max')):
            inactive[key] = '当前策略不横移'
        elif key in ('rpp_time_s', 'rpp_min_m', 'rpp_max_m') and not main.get('use_velocity_scaled_lookahead_dist'):
            inactive[key] = '固定前视不使用速度缩放'

    return inactive


def review(draft, model, preview):
    options = draft.nav_tuning
    main = preview['controllers']['FollowPath']
    profile = vehicle_profile(model)
    inactive = {k: v for k, v in inactive_fields(draft, model, preview).items() if k in options}
    changes = []
    braking = None
    convergence = None
    if 'terminal_range' in main and not main['plugin'].endswith('::NmpcController'):
        # For straight motion at v=k*d, d(t) decays exponentially. This is
        # not a prediction of the progress checker's last reset point.
        progress = preview['progress']
        start = min(progress['required_movement_radius'], main['terminal_range'])
        band = main['terminal_band']
        if start > band:
            seconds = log(start / band) / main['terminal_position_gain']
            convergence = dict(start=start, seconds=seconds, timeout=progress['movement_time_allowance'])

    def compare(key, label, default, actual, reason):
        requested = options.get(key, default)
        if key not in inactive and requested != actual:
            changes.append(dict(key=key, label=label, requested=requested, actual=actual,
                                source='草稿' if key in options else '默认', reason=reason))

    if main.get('terminal_lateral') and main['plugin'].endswith('::OmniController'):
        compare('terminal_lateral_speed', '末段横向速度上限 m/s', main['terminal_lateral_speed'],
                main['terminal_lateral_speed'], '车辆横移上限')
    if draft.controller == 'rpp':
        for key in ('rpp_rotate_speed', 'rpp_rotate_accel'):
            _, suffix, label, unit, default, *_ = EXTRA[key]
            compare(key, label+' '+unit, default, main[suffix], '车辆转向上限')
        # Lower bound only: assumes full longitudinal deceleration without delay.
        speed = main['desired_linear_vel']
        decel = abs(preview['smoother']['max_decel'][0])
        if decel > 0:
            approach = main.get('approach_velocity_scaling_dist', EXTRA['rpp_approach_dist_m'][4])
            braking = dict(distance=speed**2/(2*decel), approach=approach,
                           explicit='approach_velocity_scaling_dist' in main, decel=decel)
        compare('rpp_speed_mps', '巡航上限 m/s', RPP_SPEED, main['desired_linear_vel'], '车辆前进上限')
        for key, label, field in [('rpp_approach_mps', '接近目标最低速度 m/s', 'min_approach_linear_velocity'),
                                  ('rpp_regulated_mps', '调速下限 m/s', 'regulated_linear_scaling_min_speed'),
                                  ('rpp_cost_dist_m', '障碍调速距离 m', 'cost_scaling_dist')]:
            compare(key, label, CONTROL_FIELDS[key][0], main[field],
                    '局部膨胀半径' if field == 'cost_scaling_dist' else '巡航上限')
    elif draft.controller == 'graceful':
        speed = main['v_linear_max']
        decel = min(model.linear_accel, abs(preview['smoother']['max_decel'][0]))
        if decel > 0:
            braking = dict(distance=speed**2/(2*decel), approach=main['slowdown_radius'],
                           explicit='graceful_slowdown_m' in options, decel=decel)
        for key in ('graceful_speed_mps', 'graceful_yaw_rps'):
            _, suffix, label, unit, default, *_ = EXTRA[key]
            compare(key, label+' '+unit, default, main[suffix], '车辆运动上限')
    elif draft.controller in ('mppi', 'nmpc'):
        compare('batch_size', '每轮轨迹数', MPPI_BATCH, main['batch_size'], '低实时率模式')
    else:
        for i, (key, label, field) in enumerate([('vx_samples', '纵向采样', 'vx_samples'),
                                                ('vy_samples', '横向采样', 'vy_samples'),
                                                ('yaw_samples', '旋转采样', 'vtheta_samples')]):
            if i != 1 or main['max_vel_y']:
                reason = ('角速度与停稳门槛推导' if key == 'yaw_samples' and key not in options
                          and main[field] > profile['dwb_samples'][i] else '低实时率模式')
                compare(key, label, profile['dwb_samples'][i], main[field], reason)
    for scope, label in [('local', '局部'), ('global', '全局')]:
        key = scope + '_publish_hz'
        compare(key, label + '地图发布 Hz', SAFETY_FIELDS[key][0],
                preview['costmaps'][scope]['publish_frequency'], '低实时率模式')
    writes = [dict(key=key, label=NAV_FIELDS[key]['label'], requested=options[key],
                   generated=generated_values(key, preview)) for key in sorted(options) if key not in inactive]
    return dict(inactive=inactive, changes=changes, writes=writes, braking=braking, convergence=convergence)
