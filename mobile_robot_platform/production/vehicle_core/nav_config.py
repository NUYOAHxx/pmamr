"""Generate the Nav2 Jazzy parameter snapshot from the vehicle instance."""
import json
from copy import deepcopy
from math import ceil, hypot, isfinite
from pathlib import Path

NAV_TOPIC = 'cmd_vel'
NAV_XY_M = 0.10
PLANNING_SCAN = 'planning_scan'
SCENE_SCAN = 'scene_scan'


def separate_obstacles(settings):
    return 'fleet' in settings or bool(settings.get('parked'))
NAV_PUBLISHER = 'collision_monitor'
NAV_TYPE = 'geometry_msgs/msg/TwistStamped'

PLANNER_PACKAGES = {'navfn': 'nav2_navfn_planner', 'smac': 'nav2_smac_planner'}
CONTROLLER_PACKAGES = {'dwb': 'dwb_core', 'mppi': 'nav2_mppi_controller',
                       'rpp': 'nav2_regulated_pure_pursuit_controller'}


def navigation_selection(settings, model):
    choice = settings.get('navigation', {})
    if not isinstance(choice, dict) or choice.keys() - {'planner', 'controller'}:
        raise ValueError('navigation must contain only planner and controller')
    planner, controller = choice.get('planner', 'navfn'), choice.get('controller', 'dwb')
    if not isinstance(planner, str) or planner not in PLANNER_PACKAGES:
        raise ValueError('navigation.planner must be navfn or smac')
    if not isinstance(controller, str) or controller not in CONTROLLER_PACKAGES:
        raise ValueError('navigation.controller must be dwb, mppi or rpp')
    if controller == 'rpp' and model.holonomic:
        raise ValueError('RPP does not command lateral motion; use MPPI or DWB for holonomic vehicles')
    return {'planner': planner, 'controller': controller}


TUNING_LIMITS = {
    'travel_mode': (0, 2), 'tolerance': (.001, .5), 'max_planning_time': (.1, 30),
    'progress_timeout_s': (1, 180), 'dwb_sim_time_s': (.1, 5),
    'mppi_time_steps': (2, 200), 'rpp_lookahead_m': (.05, 3),
    'vx_samples': (2, 100), 'vy_samples': (2, 100), 'yaw_samples': (2, 100),
    'batch_size': (32, 4096), 'use_astar': (0, 1),
}


def tuning(settings):
    values = settings.get('nav_tuning', {})
    if not isinstance(values, dict) or values.keys() - TUNING_LIMITS.keys():
        raise ValueError('未知导航参数')
    for key, value in values.items():
        low, high = TUNING_LIMITS[key]
        integer = key.endswith('_samples') or key in ('mppi_time_steps', 'batch_size', 'use_astar', 'travel_mode')
        if (type(value) not in (float, int) or not low <= value <= high
                or (integer and value != int(value))):
            raise ValueError(f'{key} 范围 {low}–{high}' + ('，仅限整数' if integer else ''))
    return values


def travel_policy(model, settings):
    """Resolve the operator option when preparing a new run."""
    if not model.holonomic:
        return 'standard'
    return ('adaptive', 'omni', 'no_strafe')[int(tuning(settings).get('travel_mode', 0))]


def planner_parameters(model, choice, options=None):
    options = options or {}
    common = {'tolerance': float(options.get('tolerance', 0.05)), 'allow_unknown': False}
    if choice['planner'] == 'navfn':
        return dict(common, plugin='nav2_navfn_planner::NavfnPlanner', use_astar=bool(options.get("use_astar", model.holonomic)))
    if model.holonomic:
        return dict(common, plugin='nav2_smac_planner::SmacPlanner2D', max_planning_time=float(options.get("max_planning_time",4.0)))
    return dict(common, plugin='nav2_smac_planner::SmacPlannerHybrid', max_planning_time=float(options.get("max_planning_time",4.0)),
                angle_quantization_bins=72, minimum_turning_radius=0.40,
                motion_model_for_search='DUBIN' if choice['controller'] == 'rpp' else 'REEDS_SHEPP')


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
    lookahead = max(profile['dwb_sim_time_s'],.05*profile['mppi_time_steps'])*speed
    profile['window_m'] = max(5,ceil(2*(radius+max(braking,lookahead)+.2)))
    return profile


def alternative_controller(model, choice, top, bottom, accel, profile):
    if choice['controller'] == 'rpp':
        return {'plugin': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
                'desired_linear_vel': min(top[0], 0.4), 'lookahead_dist': float(profile['rpp_lookahead_m']),
                'use_rotate_to_heading': True, 'rotate_to_heading_angular_vel': min(top[2], 0.6),
                'max_angular_accel': accel[2], 'allow_reversing': False, 'transform_tolerance': 0.3,
                'use_collision_detection': True, 'max_allowed_time_to_collision_up_to_carrot': 1.0,
                'min_approach_linear_velocity': min(top[0], 0.05),
                'regulated_linear_scaling_min_speed': min(top[0], 0.15)}
    if choice['controller'] == 'mppi':
        return {'plugin': 'nav2_mppi_controller::MPPIController',
                'motion_model': 'Omni' if top[1] > 0 else 'DiffDrive',
                'time_steps': profile['mppi_time_steps'], 'model_dt': 0.05, 'batch_size': 1000, 'iteration_count': 1,
                'vx_max': top[0], 'vx_min': bottom[0], 'vy_max': top[1], 'wz_max': top[2],
                'ax_max': accel[0], 'ax_min': -accel[0], 'ay_max': accel[1], 'ay_min': -accel[1],
                'az_max': accel[2], 'vx_std': 0.20, 'vy_std': 0.20 if top[1] > 0 else 0.0,
                'wz_std': 0.35, 'transform_tolerance': 0.3,
                'critics': ['ConstraintCritic', 'CostCritic', 'GoalCritic', 'GoalAngleCritic',
                            'PathAlignCritic', 'PathFollowCritic', 'PathAngleCritic'],
                'CostCritic': {'consider_footprint': True, 'collision_cost': 1000000.0}}
    return None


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


def nav_parameters(case):
    base, odom = case.frame('base_link'), case.frame('odom')
    model = case.model
    top = [float(model.forward), float(model.lateral), float(model.yaw_rate)]
    bottom = [-float(model.reverse), -float(model.lateral), -float(model.yaw_rate)]
    if model.holonomic and not model.steering:
        # DWB/MPPI expose independent axes. Derive pure-axis limits from the
        # actual rolling rows; combined twists still need wheel saturation.
        for axis, column in enumerate(zip(*model.fixed_rows())):
            cap = min(w.radius * w.max_rad_s / abs(gain)
                      for w, gain in zip(model.wheels, column) if gain)
            top[axis] = min(top[axis], cap)
            bottom[axis] = max(bottom[axis], -cap)
    # Restrict only the navigation controller. Precision and bay manoeuvres
    # use the original wheel geometry and a separate command owner.
    policy = travel_policy(model, case.settings)
    if policy == 'adaptive' and case.settings.get('travel_policy') == 'forward':
        policy = 'forward'  # previously frozen, navigation without lateral motion
    full_top, full_bottom = top.copy(), bottom.copy()
    forward = policy in ('adaptive', 'forward', 'no_strafe')
    if forward:
        bottom[0] = bottom[1] = top[1] = 0.0
    accel = [float(model.linear_accel), float(model.linear_accel) if top[1] else 0.0, float(model.angular_accel)]
    choice = navigation_selection(case.settings, model)
    profile = vehicle_profile(model, case.settings)
    if case.settings.get('fleet', {}).get('pullouts'):
        # The winning vehicle may have to wait through a 45 s retreat.
        profile['progress_timeout_s'] = max(50., profile['progress_timeout_s'])
    vx_samples, vy_samples, yaw_samples = profile['dwb_samples']
    if forward:
        vy_samples = 1
    controller = alternative_controller(model, choice, top, bottom, accel, profile)
    options = tuning(case.settings)
    if choice['controller'] == 'mppi':
        controller['batch_size'] = int(options.get('batch_size', 1000))
    slow = case.settings.get('low_rtf',False)
    if slow:
        vx_samples,vy_samples,yaw_samples = min(vx_samples,15),min(vy_samples,7),min(yaw_samples,13)
        if choice['controller']=='mppi':
            controller['batch_size'] = min(controller['batch_size'], 512)

    def node(**parameters):
        return {'ros__parameters': dict(use_sim_time=True, **parameters)}

    def costmap(local):
        layers = ['static_layer', 'obstacle_layer', 'inflation_layer']
        params = dict(global_frame=odom if local else 'map', robot_base_frame=base,
                      update_frequency=10.0 if local else 3.0, publish_frequency=5.0 if local else 2.0,
                      resolution=0.05, transform_tolerance=0.3, footprint=json.dumps(model.footprint),
                      footprint_padding=case.settings.get('clearance_m', {}).get('static', .01),
                      track_unknown_space=not local, plugins=layers,
                      always_send_full_costmap=True,
                      static_layer={'plugin': 'nav2_costmap_2d::StaticLayer', 'map_topic': '/map',
                                    'map_subscribe_transient_local': True, 'enabled': True},
                      obstacle_layer={'plugin': 'nav2_costmap_2d::ObstacleLayer', 'observation_sources': 'scan',
                                      'enabled': True, 'combination_method': 1,
                                      'scan': {'topic': 'scan',
                                               'data_type': 'LaserScan', 'marking': True,
                                               'clearing': True, 'inf_is_valid': True, 'max_obstacle_height': float(model.envelope_height),
                                               'obstacle_min_range': 0.0, 'raytrace_min_range': 0.0,
                                               'obstacle_max_range': 10.0, 'raytrace_max_range': 11.5}},
                      inflation_layer={'plugin': 'nav2_costmap_2d::InflationLayer',
                                       'inflation_radius': float(profile['local_inflation_m' if local else 'global_inflation_m']),
                                       'cost_scaling_factor': 4.0})
        if separate_obstacles(case.settings):
            layers.insert(-1, 'vehicle_layer')
            params['obstacle_layer']['scan']['topic'] = SCENE_SCAN
            params['vehicle_layer'] = deepcopy(params['obstacle_layer'])
            params['vehicle_layer']['scan']['topic'] = PLANNING_SCAN
        if local:
            params.update(rolling_window=True, width=profile['window_m'], height=profile['window_m'])
        if slow:
            params['publish_frequency'] = 2.0 if local else 1.0
        return node(**params)

    params = {
        'bt_navigator': node(global_frame='map', robot_base_frame=base, odom_topic='odom',
                             bt_loop_duration=10, default_server_timeout=20, wait_for_service_timeout=1000,
                             navigators=['navigate_to_pose'], navigate_to_pose={
                                 'plugin': 'nav2_bt_navigator::NavigateToPoseNavigator'}),
        'controller_server': node(
            controller_frequency=20.0, enable_stamped_cmd_vel=True, odom_topic='odom',
            costmap_update_timeout=0.3, failure_tolerance=0.3, use_realtime_priority=False,
            min_x_velocity_threshold=0.0001, min_y_velocity_threshold=0.001, min_theta_velocity_threshold=0.0001,
            progress_checker_plugins=['progress_checker'], goal_checker_plugins=['goal_checker'],
            controller_plugins=['FollowPath'], progress_checker={
                'plugin': 'nav2_controller::SimpleProgressChecker', 'required_movement_radius': 0.12,
                'movement_time_allowance': float(profile['progress_timeout_s'])}, goal_checker={
                'plugin': 'nav2_controller::SimpleGoalChecker', 'xy_goal_tolerance': NAV_XY_M,
                'yaw_goal_tolerance': 0.12, 'stateful': True},
            FollowPath=controller if controller is not None else {
                'plugin': 'dwb_core::DWBLocalPlanner', 'min_vel_x': bottom[0], 'max_vel_x': top[0],
                'min_vel_y': bottom[1], 'max_vel_y': top[1], 'max_vel_theta': top[2],
                'min_speed_xy': 0.0, 'max_speed_xy': max(top[0], top[1], -bottom[0]), 'min_speed_theta': 0.0,
                'acc_lim_x': accel[0], 'acc_lim_y': accel[1], 'acc_lim_theta': accel[2],
                'decel_lim_x': -accel[0], 'decel_lim_y': -accel[1], 'decel_lim_theta': -accel[2],
                'vx_samples': vx_samples, 'vy_samples': vy_samples,
                'vtheta_samples': yaw_samples, 'sim_time': float(profile['dwb_sim_time_s']),
                'linear_granularity': 0.025, 'angular_granularity': 0.025, 'transform_tolerance': 0.3,
                'xy_goal_tolerance': 0.10, 'trans_stopped_velocity': 0.03,
                'critics': ['RotateToGoal', 'Oscillation', 'ObstacleFootprint', 'GoalAlign', 'PathAlign',
                            'PathDist', 'GoalDist'],
                # Official Carter Jazzy DWB look-ahead and final rotation tuning;
                # use the production footprint critic instead of point-based BaseObstacle.
                'ObstacleFootprint.scale': 0.02, 'PathAlign.scale': 24.0, 'GoalAlign.scale': 20.0,
                'PathAlign.forward_point_distance': 0.1, 'GoalAlign.forward_point_distance': 0.1,
                'PathDist.scale': 28.0, 'GoalDist.scale': 20.0, 'RotateToGoal.scale': 24.0,
                'RotateToGoal.slowing_factor': 5.0, 'RotateToGoal.lookahead_time': -1.0,
                'debug_trajectory_details': False, 'stateful': True, 'short_circuit_trajectory_evaluation': True}),
        'local_costmap': {'local_costmap': costmap(True)},
        'global_costmap': {'global_costmap': costmap(False)},
        'planner_server': node(expected_planner_frequency=10.0 if choice['planner'] == 'navfn' else 2.0,
                               planner_plugins=['GridBased'], GridBased=planner_parameters(model, choice, options)),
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
            enable_stamped_cmd_vel=True, smoothing_frequency=30.0, odom_topic='odom', feedback='OPEN_LOOP',
            scale_velocities=bool(top[1]), odom_duration=0.1,
            max_velocity=top, min_velocity=bottom, max_accel=accel, max_decel=[-x for x in accel],
            deadband_velocity=[0.0, 0.0, 0.0], velocity_timeout=0.35),
        'collision_monitor': node(
            enable_stamped_cmd_vel=True, base_frame_id=base, odom_frame_id=odom,
            state_topic='collision_monitor_state', base_shift_correction=True,
            cmd_vel_in_topic='cmd_vel_smoothed', cmd_vel_out_topic=NAV_TOPIC, source_timeout=0.5,
            transform_tolerance=0.3, stop_pub_timeout=0.4, polygons=['FootprintApproach'],
            FootprintApproach={'type': 'polygon', 'action_type': 'approach',
                               'footprint_topic': 'local_costmap/published_footprint', 'min_points': 1,
                               'time_before_collision': 1.0, 'simulation_time_step': 0.05, 'enabled': True},
            observation_sources=['scan'], scan={'type': 'scan', 'topic': 'scan', 'enabled': True}),
    }
    if policy == 'adaptive':
        # Both plugins use the same footprint, planner and collision monitor.
        # Smoothing must accommodate manoeuvres and brake them on switch-back.
        server = params['controller_server']['ros__parameters']
        server['controller_plugins'].append('Maneuver')
        maneuver = deepcopy(server['FollowPath'])
        lateral_accel = float(model.linear_accel)
        if choice['controller'] == 'dwb':
            samples = profile['dwb_samples'][1]
            maneuver.update(min_vel_x=full_bottom[0], min_vel_y=full_bottom[1],
                            max_vel_y=full_top[1], acc_lim_y=lateral_accel,
                            decel_lim_y=-lateral_accel, vy_samples=min(samples,7) if slow else samples,
                            max_speed_xy=max(full_top[0], full_top[1], -full_bottom[0]))
        else:
            maneuver.update(motion_model='Omni', vx_min=full_bottom[0], vy_max=full_top[1],
                            vy_std=.20, ay_max=lateral_accel, ay_min=-lateral_accel)
        server['Maneuver'] = maneuver
        smoother = params['velocity_smoother']['ros__parameters']
        smoother.update(max_velocity=full_top, min_velocity=full_bottom, scale_velocities=True)
        smoother['max_accel'][1] = lateral_accel
        smoother['max_decel'][1] = -lateral_accel
    return params
