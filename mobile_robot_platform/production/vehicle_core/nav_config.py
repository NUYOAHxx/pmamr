"""Generate the Nav2 Jazzy parameter snapshot from the vehicle instance."""
import json

NAV_TOPIC = 'cmd_vel'
NAV_PUBLISHER = 'collision_monitor'
NAV_TYPE = 'geometry_msgs/msg/TwistStamped'


def nav_parameters(case):
    base, odom = case.frame('base_link'), case.frame('odom')
    model = case.model
    top = [float(model.forward), float(model.lateral), float(model.yaw_rate)]
    bottom = [-float(model.reverse), -float(model.lateral), -float(model.yaw_rate)]
    accel = [float(model.linear_accel), float(model.linear_accel) if model.holonomic else 0.0, float(model.angular_accel)]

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
            FollowPath={
                'plugin': 'dwb_core::DWBLocalPlanner', 'min_vel_x': bottom[0], 'max_vel_x': top[0],
                'min_vel_y': bottom[1], 'max_vel_y': top[1], 'max_vel_theta': top[2],
                'min_speed_xy': 0.0, 'max_speed_xy': max(top[0], top[1], -bottom[0]), 'min_speed_theta': 0.0,
                'acc_lim_x': accel[0], 'acc_lim_y': accel[1], 'acc_lim_theta': accel[2],
                'decel_lim_x': -accel[0], 'decel_lim_y': -accel[1], 'decel_lim_theta': -accel[2],
                'vx_samples': 21 if model.holonomic else 25, 'vy_samples': 9 if model.holonomic else 1,
                'vtheta_samples': 17 if model.holonomic else 21, 'sim_time': 2.0 if model.steering else 1.5,
                'linear_granularity': 0.025, 'angular_granularity': 0.025, 'transform_tolerance': 0.3,
                'xy_goal_tolerance': 0.10, 'trans_stopped_velocity': 0.03,
                'critics': ['RotateToGoal', 'Oscillation', 'ObstacleFootprint', 'GoalAlign', 'PathAlign',
                            'PathDist', 'GoalDist'],
                'ObstacleFootprint.scale': 0.02, 'PathAlign.scale': 24.0, 'GoalAlign.scale': 20.0,
                'PathDist.scale': 28.0, 'GoalDist.scale': 20.0, 'RotateToGoal.scale': 24.0}),
        'local_costmap': {'local_costmap': costmap(True)},
        'global_costmap': {'global_costmap': costmap(False)},
        'planner_server': node(planner_plugins=['GridBased'], GridBased={
            'plugin': 'nav2_navfn_planner::NavfnPlanner', 'tolerance': 0.05, 'allow_unknown': False,
            'use_astar': model.holonomic}),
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
