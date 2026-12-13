"""Generate the Nav2 Jazzy parameter snapshot from the vehicle instance."""
import json

NAV_TOPIC = 'cmd_vel'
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


def planner_parameters(model, choice):
    common = {'tolerance': 0.05, 'allow_unknown': False}
    if choice['planner'] == 'navfn':
        return dict(common, plugin='nav2_navfn_planner::NavfnPlanner', use_astar=model.holonomic)
    if model.holonomic:
        return dict(common, plugin='nav2_smac_planner::SmacPlanner2D', max_planning_time=4.0)
    return dict(common, plugin='nav2_smac_planner::SmacPlannerHybrid', max_planning_time=4.0,
                angle_quantization_bins=72, minimum_turning_radius=0.40,
                motion_model_for_search='DUBIN' if choice['controller'] == 'rpp' else 'REEDS_SHEPP')


def alternative_controller(model, choice, top, bottom, accel):
    if choice['controller'] == 'rpp':
        return {'plugin': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
                'desired_linear_vel': min(top[0], 0.4), 'lookahead_dist': 0.5,
                'use_rotate_to_heading': True, 'rotate_to_heading_angular_vel': min(top[2], 0.6),
                'max_angular_accel': accel[2], 'allow_reversing': False, 'transform_tolerance': 0.3,
                'use_collision_detection': True, 'max_allowed_time_to_collision_up_to_carrot': 1.0,
                'min_approach_linear_velocity': min(top[0], 0.05),
                'regulated_linear_scaling_min_speed': min(top[0], 0.15)}
    if choice['controller'] == 'mppi':
        return {'plugin': 'nav2_mppi_controller::MPPIController',
                'motion_model': 'Omni' if model.holonomic else 'DiffDrive',
                'time_steps': 40, 'model_dt': 0.05, 'batch_size': 1000, 'iteration_count': 1,
                'vx_max': top[0], 'vx_min': bottom[0], 'vy_max': top[1], 'wz_max': top[2],
                'ax_max': accel[0], 'ax_min': -accel[0], 'ay_max': accel[1], 'ay_min': -accel[1],
                'az_max': accel[2], 'vx_std': 0.20, 'vy_std': 0.20 if model.holonomic else 0.0,
                'wz_std': 0.35, 'transform_tolerance': 0.3,
                'critics': ['ConstraintCritic', 'CostCritic', 'GoalCritic', 'GoalAngleCritic',
                            'PathAlignCritic', 'PathFollowCritic', 'PathAngleCritic'],
                'CostCritic': {'consider_footprint': True, 'collision_cost': 1000000.0}}
    return None


def nav_parameters(case):
    base, odom = case.frame('base_link'), case.frame('odom')
    model = case.model
    top = [float(model.forward), float(model.lateral), float(model.yaw_rate)]
    bottom = [-float(model.reverse), -float(model.lateral), -float(model.yaw_rate)]
    accel = [float(model.linear_accel), float(model.linear_accel) if model.holonomic else 0.0, float(model.angular_accel)]
    choice = navigation_selection(case.settings, model)
    controller = alternative_controller(model, choice, top, bottom, accel)

    def node(**parameters):
        return {'ros__parameters': dict(use_sim_time=True, **parameters)}

    def costmap(local):
        layers = ['obstacle_layer', 'inflation_layer'] if local else ['static_layer', 'obstacle_layer', 'inflation_layer']
        params = dict(global_frame=odom if local else 'map', robot_base_frame=base,
                      update_frequency=10.0 if local else 3.0, publish_frequency=5.0 if local else 2.0,
                      resolution=0.05, transform_tolerance=0.3, footprint=json.dumps(model.footprint),
                      footprint_padding=0.01, track_unknown_space=not local, plugins=layers,
                      obstacle_layer={'plugin': 'nav2_costmap_2d::ObstacleLayer', 'observation_sources': 'scan',
                                      'scan': {'topic': 'scan', 'data_type': 'LaserScan', 'marking': True,
                                               'clearing': True, 'inf_is_valid': True, 'max_obstacle_height': 0.65,
                                               'obstacle_max_range': 10.0, 'raytrace_max_range': 11.5}},
                      inflation_layer={'plugin': 'nav2_costmap_2d::InflationLayer', 'inflation_radius': 0.45,
                                       'cost_scaling_factor': 4.0})
        if local:
            params.update(rolling_window=True, width=5, height=5)
        else:
            params['static_layer'] = {'plugin': 'nav2_costmap_2d::StaticLayer', 'map_topic': '/map',
                                      'map_subscribe_transient_local': True}
        return node(**params)

    return {
        'bt_navigator': node(global_frame='map', robot_base_frame=base, odom_topic='odom',
                             navigators=['navigate_to_pose'], navigate_to_pose={
                                 'plugin': 'nav2_bt_navigator::NavigateToPoseNavigator'}),
        'controller_server': node(
            controller_frequency=20.0, enable_stamped_cmd_vel=True, odom_topic='odom',
            min_x_velocity_threshold=0.0001, min_y_velocity_threshold=0.001, min_theta_velocity_threshold=0.0001,
            progress_checker_plugins=['progress_checker'], goal_checker_plugins=['goal_checker'],
            controller_plugins=['FollowPath'], progress_checker={
                'plugin': 'nav2_controller::SimpleProgressChecker', 'required_movement_radius': 0.12,
                'movement_time_allowance': 18.0 if model.steering else 12.0}, goal_checker={
                'plugin': 'nav2_controller::SimpleGoalChecker', 'xy_goal_tolerance': 0.10,
                'yaw_goal_tolerance': 0.12, 'stateful': True},
            FollowPath=controller if controller is not None else {
                'plugin': 'dwb_core::DWBLocalPlanner', 'min_vel_x': bottom[0], 'max_vel_x': top[0],
                'min_vel_y': bottom[1], 'max_vel_y': top[1], 'max_vel_theta': top[2],
                'min_speed_xy': 0.0, 'max_speed_xy': max(top[0], top[1], -bottom[0]), 'min_speed_theta': 0.0,
                'acc_lim_x': accel[0], 'acc_lim_y': accel[1], 'acc_lim_theta': accel[2],
                'decel_lim_x': -accel[0], 'decel_lim_y': -accel[1], 'decel_lim_theta': -accel[2],
                'vx_samples': 21 if model.holonomic else 25, 'vy_samples': 9 if model.holonomic else 1,
                'vtheta_samples': 17 if model.holonomic else 21, 'sim_time': 2.0 if model.steering else 1.7,
                'linear_granularity': 0.025, 'angular_granularity': 0.025, 'transform_tolerance': 0.3,
                'xy_goal_tolerance': 0.10, 'trans_stopped_velocity': 0.03,
                'critics': ['RotateToGoal', 'Oscillation', 'ObstacleFootprint', 'GoalAlign', 'PathAlign',
                            'PathDist', 'GoalDist'],
                # Official Carter Jazzy DWB look-ahead and final rotation tuning;
                # use the production footprint critic instead of point-based BaseObstacle.
                'ObstacleFootprint.scale': 0.02, 'PathAlign.scale': 24.0, 'GoalAlign.scale': 20.0,
                'PathAlign.forward_point_distance': 0.1, 'GoalAlign.forward_point_distance': 0.1,
                'PathDist.scale': 28.0, 'GoalDist.scale': 20.0, 'RotateToGoal.scale': 24.0,
                'RotateToGoal.slowing_factor': 5.0, 'short_circuit_trajectory_evaluation': True}),
        'local_costmap': {'local_costmap': costmap(True)},
        'global_costmap': {'global_costmap': costmap(False)},
        'planner_server': node(expected_planner_frequency=10.0 if choice['planner'] == 'navfn' else 2.0,
                               planner_plugins=['GridBased'], GridBased=planner_parameters(model, choice)),
        'smoother_server': node(smoother_plugins=['simple_smoother'], simple_smoother={
            'plugin': 'nav2_smoother::SimpleSmoother'}),
        'behavior_server': node(
            enable_stamped_cmd_vel=True, local_frame=odom, global_frame='map', robot_base_frame=base,
            local_costmap_topic='local_costmap/costmap_raw', local_footprint_topic='local_costmap/published_footprint',
            behavior_plugins=['spin', 'backup', 'drive_on_heading', 'wait'],
            spin={'plugin': 'nav2_behaviors::Spin'}, backup={'plugin': 'nav2_behaviors::BackUp'},
            drive_on_heading={'plugin': 'nav2_behaviors::DriveOnHeading'}, wait={'plugin': 'nav2_behaviors::Wait'},
            max_rotational_vel=model.yaw_rate, min_rotational_vel=0.15, rotational_acc_lim=model.angular_accel),
        'velocity_smoother': node(
            enable_stamped_cmd_vel=True, smoothing_frequency=30.0, odom_topic='odom', feedback='OPEN_LOOP',
            scale_velocities=model.holonomic,
            max_velocity=top, min_velocity=bottom, max_accel=accel, max_decel=[-x for x in accel],
            deadband_velocity=[0.0, 0.0, 0.0], velocity_timeout=0.35),
        'collision_monitor': node(
            enable_stamped_cmd_vel=True, base_frame_id=base, odom_frame_id=odom,
            cmd_vel_in_topic='cmd_vel_smoothed', cmd_vel_out_topic=NAV_TOPIC, source_timeout=0.5,
            transform_tolerance=0.3, stop_pub_timeout=0.4, polygons=['FootprintApproach'],
            FootprintApproach={'type': 'polygon', 'action_type': 'approach',
                               'footprint_topic': 'local_costmap/published_footprint', 'min_points': 1,
                               'time_before_collision': 0.6, 'simulation_time_step': 0.05, 'enabled': True},
            observation_sources=['scan'], scan={'type': 'scan', 'topic': 'scan', 'enabled': True}),
    }
