from math import radians
from types import SimpleNamespace

from test_carter import selection
from test_production import Files
from vehicle_core.course import prepare, verify_run, write_json
from vehicle_core.export_nav2 import OUTPUT, catalog
from vehicle_core.model import MODELS, load_model
from vehicle_core.nav_config import nav_parameters, vehicle_profile


def render(model, options=None):
    settings = {} if options is None else {'navigation': options}
    case = SimpleNamespace(model=model, settings=settings, frame=lambda frame: 'test/' + frame)
    params = nav_parameters(case)
    planner = params['planner_server']['ros__parameters']['GridBased']
    controller = params['controller_server']['ros__parameters']['FollowPath']
    return params, planner, controller


class NavSelection(Files):
    def test_dwb_can_sample_pure_rotation_inside_the_stopped_band(self):
        from vehicle_core.nav_config import dwb_rotation_samples, rotation_sample_floor
        self.assertAlmostEqual(rotation_sample_floor(1., 20), 1/19)
        self.assertAlmostEqual(rotation_sample_floor(1., 21), 1/10)
        self.assertEqual(dwb_rotation_samples(20, .6, .05), 20)
        self.assertEqual(dwb_rotation_samples(20, 1.05, .002), 100)
        settings = dict(navigation=dict(planner='navfn', controller='dwb'), nav_tuning={})
        case = SimpleNamespace(model=MODELS['mecanum'], frame=str, settings=settings)
        for opts, expected in [({}, 26), ({'goal_stopped': 0}, 20), ({'yaw_samples': 20}, 20)]:
            settings['nav_tuning'] = opts
            server = nav_parameters(case)['controller_server']['ros__parameters']
            self.assertEqual(server['FollowPath']['vtheta_samples'], expected)
            if not opts:
                self.assertEqual(server['goal_checker']['rot_stopped_velocity'], .05)
                self.assertLess(rotation_sample_floor(server['FollowPath']['max_vel_theta'], expected), .05)

    def test_path_reserve_tightens_node_limits_without_moving_the_goal(self):
        options = dict(goal_xy_m=.05, goal_yaw_rad=.08, path_xy_reserve_m=.02, path_yaw_reserve_rad=.03)
        for planner, controller, model in [('smac2d', 'rpp', 'differential'), ('lattice', 'mppi', 'mecanum')]:
            settings = dict(navigation=dict(planner=planner, controller=controller), nav_tuning=options.copy())
            case = SimpleNamespace(model=MODELS[model], frame=str, settings=settings)
            server = nav_parameters(case)['controller_server']['ros__parameters']
            self.assertAlmostEqual(server['goal_checker']['xy_goal_tolerance'], .03)
            self.assertAlmostEqual(server['goal_checker']['yaw_goal_tolerance'], .05)
            self.assertEqual(settings['nav_tuning'], options)
            for change in [dict(path_xy_reserve_m=.05), dict(path_yaw_reserve_rad=.08),
                           dict(terminal_range_m=.85), dict(rpp_center_budget=1)]:
                settings['nav_tuning'] = options | change
                with self.assertRaises(ValueError):
                    nav_parameters(case)

    def test_diff_lattice_uses_global_grid_not_local_resolution(self):
        import json
        settings = dict(clearance_m={'static': .1}, navigation=dict(planner='lattice', controller='mppi'),
                        nav_tuning={'local_resolution_m': .04})
        case = SimpleNamespace(model=MODELS['differential'], frame=str, settings=settings)
        for resolution in (.01, .025, .05):
            with self.subTest(resolution=resolution):
                case.project = {'resolution': resolution}
                planner = nav_parameters(case)['planner_server']['ros__parameters']['GridBased']
                lattice = json.loads((OUTPUT.parents[1] / planner['lattice_filepath']).read_text())
                meta = lattice['lattice_metadata']
                self.assertEqual(meta['grid_resolution'], resolution)
                self.assertEqual(meta['motion_model'], 'diff')
                self.assertEqual(meta['turning_radius'], .5)
                self.assertEqual({p['start_angle_index'] for p in lattice['primitives']}, set(range(56 if resolution == .025 else 16)))
                for p in lattice['primitives']:
                    for coord in p['poses'][-1][:2]:
                        self.assertAlmostEqual(coord / resolution, round(coord / resolution), places=4)
        case.project = {'resolution': .03}
        with self.assertRaisesRegex(ValueError, '运动基元'):
            nav_parameters(case)

    def test_lookup_budget_is_scaled_with_static_cell_size(self):
        from vehicle_core.nav_config import planner_parameters
        for planner, bins, cells in [('lattice', 72, 400), ('smac', 72, 400), ('smac', 360, 130)]:
            for cell in (.01, .025, .05):
                grid = planner_parameters(MODELS['differential'], {'planner':planner},
                                          {'angle_quantization_bins':bins}, resolution=cell)
                self.assertAlmostEqual(grid.get('lookup_table_size', 20.) / cell, cells)

    def test_forward_graceful_lattice_does_not_request_reverse_primitives(self):
        from vehicle_core.nav_config import planner_parameters
        for name in ('differential', 'dual_steer'):
            model = MODELS[name]
            for controller in ('graceful', 'mppi'):
                planner = planner_parameters(model, dict(planner='lattice', controller=controller), resolution=.025)
                self.assertEqual(planner['allow_reverse_expansion'], controller != 'graceful')

    def test_non_differential_lattice_matches_static_resolution_and_motion(self):
        import json
        from vehicle_core.nav_config import planner_parameters
        for name, kind in [('mecanum', 'omni'), ('orthogonal_omni', 'omni'), ('dual_steer', 'diff')]:
            for mm in (10, 25, 50):
                with self.subTest(model=name, grid=mm):
                    params = planner_parameters(MODELS[name], {'planner': 'lattice'}, resolution=mm / 1000.)
                    self.assertEqual(params['plugin'], 'nav2_smac_planner::SmacPlannerLattice')
                    lattice = json.loads((OUTPUT.parents[1] / params['lattice_filepath']).read_text())
                    meta = lattice['lattice_metadata']
                    self.assertEqual((meta['motion_model'], meta['grid_resolution']), (kind, mm / 1000.))
                    self.assertEqual(len(lattice['primitives']), meta['number_of_trajectories'])
                    self.assertEqual({p['start_angle_index'] for p in lattice['primitives']},
                                     set(range(meta['num_of_headings'])))
                    for primitive in lattice['primitives']:
                        for coord in primitive['poses'][-1][:2]:
                            self.assertAlmostEqual(coord * 1000 / mm, round(coord * 1000 / mm), places=4)

    def test_direct_nmpc_tuning_and_audit_without_terminal_switch(self):
        from ros2_ws.src.mrp_bringup.mrp_bringup.nav_audit import targets
        from vehicle_core.nav_config import is_official_controller
        for distance in (0., .85):
            settings = dict(navigation=dict(planner='lattice', controller='nmpc'),
                            nav_tuning=dict(travel_mode=1, terminal_range_m=distance,
                                terminal_nmpc_samples=128, terminal_nmpc_horizon=40, terminal_nmpc_lookahead=.75))
            params = nav_parameters(SimpleNamespace(model=MODELS['dual_steer'], settings=settings, frame=str))
            follow = params['controller_server']['ros__parameters']['FollowPath']
            self.assertFalse(is_official_controller(follow['plugin']))
            self.assertEqual([follow['terminal_nmpc_'+field] for field in ('samples','horizon','lookahead')], [128,40,.75])
            self.assertIn('FollowPath.terminal_wheel_x', targets(params)['controller_server'])


    def test_terminal_is_opt_in_and_keeps_requested_limits_and_clearance(self):
        from vehicle_core.nav_config import DIRECT_APPROACH
        model = MODELS['differential']
        for controller in ('mppi', 'rpp', 'dwb'):
            settings = dict(clearance_m={'static':.1}, navigation={'planner':'navfn','controller':controller},
                            nav_tuning=dict(DIRECT_APPROACH[controller]))
            case = SimpleNamespace(model=model, settings=settings, frame=lambda frame:'test/'+frame)
            params = nav_parameters(case)
            server = params['controller_server']['ros__parameters']
            follow = server['FollowPath']
            self.assertEqual(follow['plugin'],'mrp_terminal::Controller')
            self.assertEqual(follow['cruise_plugin'],render(model,settings['navigation'])[2]['plugin'])
            self.assertEqual(follow['terminal_band'],server['goal_checker']['xy_goal_tolerance'])
            self.assertEqual(follow['terminal_band'],.00001)
            self.assertEqual(server['goal_checker']['yaw_goal_tolerance'],radians(.01))
            cost = params['local_costmap']['local_costmap']['ros__parameters']
            self.assertEqual((cost['resolution'],cost['footprint_padding']),(.01,.1))
            for override in ({'goal_stopped':0},{'navfn_final_heading':1},{'terminal_range_m':.00001}):
                settings['nav_tuning'] = dict(DIRECT_APPROACH[controller], **override)
                with self.assertRaises(ValueError):
                    nav_parameters(case)

    def test_continuous_turn_preserves_centre_budget_and_checks_path_before_reuse(self):
        import xml.etree.ElementTree as ET
        from vehicle_core.nav_config import CONTINUOUS_TURN, native_arrival
        from vehicle_core.course import TREE_NAME
        self.settings.update(navigation=dict(planner='smac', controller='rpp'), nav_tuning=CONTINUOUS_TURN)
        write_json(self.course, self.settings)
        prepare(self.course, self.run_dir)
        params = nav_parameters(verify_run(self.run_dir))['controller_server']['ros__parameters']
        self.assertLess(params['min_x_velocity_threshold'], params['goal_checker']['trans_stopped_velocity'])
        self.assertLess(params['goal_checker']['trans_stopped_velocity'], .8 * params['FollowPath']['terminal_band'] / 2)
        self.assertFalse(native_arrival(dict(center_error_m=0., yaw_error_rad=0.), True, CONTINUOUS_TURN))
        sequence = ET.parse(self.run_dir / TREE_NAME).find('.//PipelineSequence')
        reuse, compute = sequence.find('RateController/Fallback')
        self.assertIsNotNone(reuse.find('Inverter/GlobalUpdatedGoal'))
        self.assertEqual(reuse.find('IsPathValid').get('path'), compute.get('path'))
        self.assertEqual(compute.tag, 'ComputePathToPose')
        self.assertEqual(compute.get('path'), sequence.find('FollowPath').get('path'))
        self.assertIsNone(sequence.find('.//Wait'))

    def test_planner_overrides_are_typed_and_plugin_specific(self):
        from vehicle_core.nav_config import planner_parameters, tuning
        values = tuning({'nav_tuning': {'navfn_final_heading': 1, 'smac_iterations': 3456.,
                                        'smac_non_straight': 1.4}})
        for lateral in (False, True):
            model = SimpleNamespace(holonomic=lateral)
            navfn = planner_parameters(model, {'planner': 'navfn'}, values)
            self.assertIs(navfn['use_final_approach_orientation'], True)
            self.assertNotIn('max_iterations', navfn)
            smac = planner_parameters(model, {'planner': 'smac'}, values)
            self.assertNotIn('use_final_approach_orientation', smac)
            self.assertIs(type(smac['max_iterations']), int)
            self.assertEqual(smac['max_iterations'], 3456)
            self.assertEqual(smac.get('non_straight_penalty'), None if lateral else 1.4)

    def test_readback_compares_frozen_parameters_and_cleans_clients(self):
        from concurrent.futures import Future
        from unittest.mock import Mock, patch
        from ros2_ws.src.mrp_bringup.mrp_bringup.nav_audit import readback, targets
        prepare(self.course, self.run_dir)
        case = verify_run(self.run_dir)
        groups = targets(nav_parameters(case))
        bridge = Mock(case=case, run_dir=self.run_dir, sample={'stamp_ns': 100})

        def create(_, path):
            node = path.removesuffix('/get_parameters')
            def reply(request):
                future = Future()
                values = [SimpleNamespace(type=1, value=groups[node].get(k)) for k in request.names]
                if any(key not in groups[node] for key in request.names):
                    values = []  # Jazzy rejects the entire batch
                future.set_result(SimpleNamespace(values=values))
                return future
            client = Mock()
            client.call_async.side_effect = reply
            return client

        bridge.create_client.side_effect = create
        with patch.dict('sys.modules', {'rcl_interfaces.srv': SimpleNamespace(GetParameters=SimpleNamespace(Request=SimpleNamespace)),
                                        'rclpy.parameter': SimpleNamespace(parameter_value_to_python=lambda raw: raw.value)}):
            audit = readback(bridge)
            self.assertEqual(audit['status'], 'matched')
            self.assertEqual(bridge.destroy_client.call_count, 6)
            global_grid = groups['global_costmap/global_costmap']
            self.assertEqual(global_grid['resolution'], case.planning_grid.resolution)
            for key in ('inflation_layer.inflation_radius', 'obstacle_layer.scan.raytrace_max_range'):
                global_grid[key] += .1
                self.assertIn('global_costmap/global_costmap.'+key, readback(bridge)['differences'])
                global_grid[key] -= .1
            local = groups['local_costmap/local_costmap']
            original = local['resolution']
            local['resolution'] = original * 2
            self.assertIn('local_costmap/local_costmap.resolution', readback(bridge)['differences'])
            local['resolution'] = original
            groups['controller_server']['FollowPath.max_vel_x'] = .123
            audit = readback(bridge)
            self.assertEqual(audit['status'], 'mismatch')
            self.assertEqual(audit['differences']['controller_server.FollowPath.max_vel_x']['actual'], .123)
            del groups['controller_server']['FollowPath.sim_time']
            audit = readback(bridge)
            self.assertEqual(audit['status'], 'mismatch')
            self.assertEqual(audit['missing'], ['controller_server.FollowPath.sim_time'])
            del groups['controller_server']['FollowPath.max_vel_x']
            self.assertEqual(readback(bridge)['status'], 'partial')
            (self.run_dir/'nav2.yaml').write_text('older configuration')
            self.assertEqual(readback(bridge)['status'], 'unavailable')

    def test_readback_separates_unset_declarations_from_missing_generated_values(self):
        from concurrent.futures import Future
        from unittest.mock import Mock, patch
        from ros2_ws.src.mrp_bringup.mrp_bringup.nav_audit import readback, targets
        prepare(self.course, self.run_dir)
        frozen = verify_run(self.run_dir)
        types = [2, 0]
        case = SimpleNamespace(model=frozen.model, settings=frozen.settings, frame=frozen.frame,
                               planning_grid=frozen.planning_grid, inventory=True)
        groups = targets(nav_parameters(case))
        bridge = Mock(case=case, run_dir=self.run_dir, sample={'stamp_ns': 10})

        def create(_, path):
            node, operation = path.rsplit('/', 1)
            def reply(req):
                future = Future()
                if operation == 'list_parameters':
                    extra = ['configured', 'optional'] if node == 'collision_monitor' else []
                    result = SimpleNamespace(result=SimpleNamespace(names=list(groups[node])+extra))
                elif operation == 'get_parameter_types':
                    self.assertEqual(req.names, ['configured', 'optional'])
                    result = SimpleNamespace(types=types)
                else:
                    self.assertNotIn('optional', req.names)
                    values = {**groups[node], 'configured': 42}
                    result = SimpleNamespace(values=[SimpleNamespace(type=1, value=values[k]) for k in req.names
                                                     if k in values])
                future.set_result(result)
                return future
            client = Mock()
            client.call_async.side_effect = reply
            return client

        services = SimpleNamespace(**{k: SimpleNamespace(Request=SimpleNamespace)
                                      for k in ('GetParameters', 'ListParameters', 'GetParameterTypes')})
        bridge.create_client.side_effect = create
        with patch.dict('sys.modules', {'rcl_interfaces.srv': services,
                                        'rclpy.parameter': SimpleNamespace(parameter_value_to_python=lambda raw: raw.value)}):
            audit = readback(bridge)
            self.assertEqual(audit['status'], 'matched')
            self.assertEqual(audit['errors'], {})
            self.assertEqual(audit['unset'], ['collision_monitor.optional'])
            self.assertEqual(audit['observed']['collision_monitor.configured'], 42)
            self.assertNotIn('collision_monitor.configured', audit['generated_keys'])
            types = [2]
            incomplete = readback(bridge)
            self.assertEqual(incomplete['status'], 'partial')
            self.assertEqual(incomplete['missing'], [])
            self.assertIn('collision_monitor/types', incomplete['errors'])
            types = [2, 0]
            del groups['controller_server']['FollowPath.sim_time']
            partial = readback(bridge)
            self.assertEqual(partial['status'], 'partial')
            self.assertEqual(partial['missing'], ['controller_server.FollowPath.sim_time'])

    def test_complete_yaml_catalog(self):
        files = dict(catalog())
        self.assertEqual(len(files), 39)
        self.assertEqual(set(OUTPUT.glob('*/*.yaml')), {OUTPUT / path for path in files})
        for path, contents in files.items():
            with self.subTest(path=path):
                self.assertEqual((OUTPUT / path).read_text(), contents)
                self.assertIn('robot_base_frame: "robot01/base_link"', contents)
                self.assertEqual(contents.count('footprint: "['), 2)
                if path.stem.endswith('_rpp'):
                    self.assertIn(path.parent.name, ('differential', 'carter'))
                if path.stem.endswith('_nmpc'):
                    self.assertEqual(path.parent.name, 'dual_steer')

    def test_default_preserves_navfn_and_dwb(self):
        _, planner, controller = render(MODELS['differential'])
        self.assertEqual(planner['plugin'], 'nav2_navfn_planner::NavfnPlanner')
        self.assertEqual(controller['plugin'], 'dwb_core::DWBLocalPlanner')

    def test_all_controllers_use_high_precision_final_target(self):
        model = MODELS['differential']
        for planner in ('navfn', 'smac', 'lattice'):
            for controller in ('dwb', 'mppi', 'rpp', 'graceful'):
                with self.subTest(planner=planner, controller=controller):
                    params, _, _ = render(model, {'planner': planner, 'controller': controller})
                    goal = params['controller_server']['ros__parameters']['goal_checker']
                    self.assertEqual(goal['plugin'], 'nav2_controller::StoppedGoalChecker')
                    self.assertAlmostEqual(goal['xy_goal_tolerance'], 0.00001)
                    self.assertAlmostEqual(goal['yaw_goal_tolerance'], radians(.01))

    def test_strategy_catalog_varies_by_vehicle(self):
        from vehicle_core.nav_config import default_strategy, strategy_catalog
        differential = default_strategy(MODELS['differential'])
        self.assertEqual((differential['planner'], differential['controller']), ('lattice', 'mppi'))
        self.assertEqual(default_strategy(MODELS['mecanum'])['controller'], 'mppi')
        self.assertEqual(default_strategy(MODELS['mecanum'])['name'], 'State Lattice Omni + MPPI Omni')
        self.assertEqual(default_strategy(MODELS['dual_steer'])['controller'], 'nmpc')
        self.assertEqual(default_strategy(MODELS['dual_steer'])['docking'], 'NMPC / 低速对正 + 舵轮控制')
        self.assertTrue(any(s['controller'] == 'rpp' for s in strategy_catalog(MODELS['differential'])))
        self.assertFalse(any(s['controller'] == 'rpp' for s in strategy_catalog(MODELS['mecanum'])))
        self.assertFalse(any(s['controller'] == 'graceful' for s in strategy_catalog('carter')))
        # Graceful stays available on holonomic chassis as downward-compatible
        # diff emulation (lateral banned via travel_mode=2).
        for name in ('mecanum', 'orthogonal_omni', 'dual_steer'):
            graceful = next(s for s in strategy_catalog(MODELS[name]) if s['controller'] == 'graceful')
            self.assertEqual(graceful['nav_tuning']['travel_mode'], 2, name)
        self.assertEqual([s['controller'] for s in strategy_catalog(MODELS['dual_steer'])], ['nmpc', 'graceful'])
        self.assertIn('舵轮控制', default_strategy(MODELS['dual_steer'])['note'])

    def test_smac_mppi_use_vehicle_compatible_navigation_models(self):
        for model in (*MODELS.values(), load_model(selection())):
            with self.subTest(vehicle=model.name):
                params, planner, controller = render(model, {'planner': 'smac', 'controller': 'mppi'})
                self.assertTrue(planner['plugin'].endswith('SmacPlanner2D' if model.holonomic else 'SmacPlannerHybrid'))
                if not model.holonomic:
                    self.assertEqual(planner['motion_model_for_search'], 'REEDS_SHEPP')
                if model.holonomic:
                    self.assertEqual(planner['max_planning_time'], 2.0)
                    self.assertEqual(planner['tolerance'], 0.05)
                else:
                    self.assertEqual(planner['max_planning_time'], 4.0)
                    self.assertEqual(planner['tolerance'], 0.02)
                    self.assertTrue(planner['cache_obstacle_heuristic'])
                    self.assertEqual(planner['analytic_expansion_ratio'], 3.5)
                self.assertIn('PreferForwardCritic', controller['critics'])
                self.assertEqual(controller['motion_model'], 'Omni' if model.holonomic else 'DiffDrive')
                self.assertEqual(controller['vy_max'], model.lateral)
                self.assertEqual(controller['vx_min'], -model.reverse)
                self.assertEqual(controller['az_max'], model.angular_accel)
                self.assertTrue(controller['CostCritic']['consider_footprint'])
                self.assertTrue(params['controller_server']['ros__parameters']['enable_stamped_cmd_vel'])
                self.assertEqual(params['collision_monitor']['ros__parameters']['cmd_vel_out_topic'], 'cmd_vel')

    def test_rpp_direction_and_collision_guards(self):
        model = MODELS['differential']
        for name in ('navfn', 'smac'):
            with self.subTest(planner=name):
                _, planner, controller = render(model, {'planner': name, 'controller': 'rpp'})
                self.assertTrue(controller['plugin'].endswith('::RegulatedPurePursuitController'))
                self.assertEqual(controller['allow_reversing'], name == 'smac')
                self.assertNotEqual(controller['allow_reversing'], controller['use_rotate_to_heading'])
                self.assertTrue(controller['use_collision_detection'])
                self.assertLessEqual(controller['desired_linear_vel'], 0.5)
                self.assertEqual(controller['lookahead_dist'], vehicle_profile(model)['rpp_lookahead_m'])
                self.assertLessEqual(controller['max_angular_accel'], model.angular_accel)
                self.assertEqual(controller['rotate_to_heading_min_angle'], 0.785)
                self.assertTrue(controller['use_cost_regulated_linear_velocity_scaling'])
                self.assertFalse(controller['use_velocity_scaled_lookahead_dist'])
                if name == 'smac':
                    self.assertEqual(planner['motion_model_for_search'], 'REEDS_SHEPP')
                    self.assertEqual(planner['minimum_turning_radius'], 0.30)
                    self.assertEqual(planner['reverse_penalty'], 5.0)

    def test_rpp_fixed_lookahead_and_slow_vehicle(self):
        model = load_model(dict(model='differential', overrides=dict(forward=.05)))
        settings = {'navigation': {'controller': 'rpp'}}
        case = SimpleNamespace(model=model, settings=settings, frame=lambda name: 'test/' + name)
        for options in ({}, {'rpp_lookahead_m': .9}):
            settings['nav_tuning'] = options
            params = nav_parameters(case)
            controller = params['controller_server']['ros__parameters']['FollowPath']
            inflation = params['local_costmap']['local_costmap']['ros__parameters']['inflation_layer']
            self.assertEqual(controller['inflation_cost_scaling_factor'], inflation['cost_scaling_factor'])
            self.assertLessEqual(controller['cost_scaling_dist'], inflation['inflation_radius'])
            self.assertFalse(controller['use_velocity_scaled_lookahead_dist'])
            if options:
                self.assertEqual(controller['lookahead_dist'], .9)
            for key in ('min_approach_linear_velocity', 'regulated_linear_scaling_min_speed'):
                self.assertLessEqual(controller[key], model.forward)
        settings['nav_tuning'] = {'rpp_time_s': 1.8}
        params = nav_parameters(case)
        controller = params['controller_server']['ros__parameters']['FollowPath']
        self.assertTrue(controller['use_velocity_scaled_lookahead_dist'])

    def test_invalid_or_incompatible_selection_fails_before_creating_run(self):
        self.settings['vehicle'] = {'model': 'mecanum'}
        for options in (None, {'planner': 'unsupported'}, {'controller': []}, {'controller': 'rpp'}, {'extra': True}):
            with self.subTest(options=options):
                self.settings['navigation'] = options
                write_json(self.course, self.settings)
                with self.assertRaises(ValueError):
                    prepare(self.course, self.run_dir)
                self.assertFalse(self.run_dir.exists())

    def test_prepare_freezes_independent_selection(self):
        self.settings['navigation'] = {'planner': 'smac'}
        write_json(self.course, self.settings)
        prepare(self.course, self.run_dir)
        self.assertEqual(verify_run(self.run_dir).settings['navigation'], {'planner': 'smac', 'controller': 'dwb'})
        config = (self.run_dir / 'nav2.yaml').read_text()
        self.assertIn('plugin: "nav2_smac_planner::SmacPlannerHybrid"', config)
        self.assertIn('plugin: "dwb_core::DWBLocalPlanner"', config)
        self.assertIn(f'robot_base_frame: "{self.settings["robot"]}/base_link"', config)

    def test_recommended_state_lattice_defaults_load_real_nav2_shapes(self):
        from vehicle_core.nav_config import default_strategy
        catalog()
        expected = {
            'differential': ('mppi', 'DiffDrive'),
            'mecanum': ('mppi', 'Omni'),
            'orthogonal_omni': ('mppi', 'Omni'),
            'dual_steer': ('nmpc', 'Omni'),
        }
        for name, (controller, motion) in expected.items():
            with self.subTest(name=name):
                model = MODELS[name]
                strategy = default_strategy(model)
                self.assertEqual((strategy['planner'], strategy['controller']), ('lattice', controller))
                text = (OUTPUT / name / f'lattice_{controller}.yaml').read_text()
                if name == 'differential':
                    self.assertIn('plugin: "nav2_smac_planner::SmacPlannerLattice"', text)
                    self.assertIn('plugin: "nav2_mppi_controller::MPPIController"', text)
                    self.assertNotIn('mrp_terminal::', text)
                else:
                    self.assertIn('plugin: "nav2_smac_planner::SmacPlannerLattice"', text)
                self.assertIn(f'motion_model: "{motion}"', text)
                self.assertNotIn('Maneuver:', text)
                if name == 'dual_steer':
                    self.assertIn('plugin: "mrp_terminal::NmpcController"', text)
                    self.assertIn('terminal_wheel_x: [0.245, -0.245]', text)
                    self.assertIn('terminal_wheel_y: [0.2, -0.2]', text)
                    self.assertIn('terminal_steer_rate: [1.5707963267948966, 1.5707963267948966]', text)
                    self.assertIn('terminal_wheel_max_speed: [18.0, 18.0]', text)
                    self.assertIn('terminal_nmpc_horizon: 30', text)
                    self.assertIn('terminal_lateral: true', text)
