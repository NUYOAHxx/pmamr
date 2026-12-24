from types import SimpleNamespace
import unittest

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
            self.assertEqual(follow['terminal_band'],.00005)
            self.assertEqual(server['goal_checker']['yaw_goal_tolerance'],.0001)
            cost = params['local_costmap']['local_costmap']['ros__parameters']
            self.assertEqual((cost['resolution'],cost['footprint_padding']),(.01,.1))
            for override in ({'goal_stopped':0},{'navfn_final_heading':1},{'terminal_range_m':.00001}):
                settings['nav_tuning'] = dict(DIRECT_APPROACH[controller], **override)
                with self.assertRaises(ValueError):
                    nav_parameters(case)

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
            node = path.split('/')[0]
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
            self.assertEqual(bridge.destroy_client.call_count, 4)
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

    def test_complete_yaml_catalog(self):
        files = dict(catalog())
        self.assertEqual(len(files), 24)
        self.assertEqual(set(OUTPUT.glob('*/*.yaml')), {OUTPUT / path for path in files})
        for path, contents in files.items():
            with self.subTest(path=path):
                self.assertEqual((OUTPUT / path).read_text(), contents)
                self.assertIn('robot_base_frame: "robot01/base_link"', contents)
                self.assertEqual(contents.count('footprint: "['), 2)
                if path.stem.endswith('_rpp'):
                    self.assertIn(path.parent.name, ('differential', 'carter'))

    def test_default_preserves_navfn_and_dwb(self):
        _, planner, controller = render(MODELS['differential'])
        self.assertEqual(planner['plugin'], 'nav2_navfn_planner::NavfnPlanner')
        self.assertEqual(controller['plugin'], 'dwb_core::DWBLocalPlanner')

    def test_smac_mppi_use_vehicle_compatible_navigation_models(self):
        for model in (*MODELS.values(), load_model(selection())):
            with self.subTest(vehicle=model.name):
                params, planner, controller = render(model, {'planner': 'smac', 'controller': 'mppi'})
                self.assertTrue(planner['plugin'].endswith('SmacPlanner2D' if model.holonomic else 'SmacPlannerHybrid'))
                if not model.holonomic:
                    self.assertEqual(planner['motion_model_for_search'], 'REEDS_SHEPP')
                self.assertEqual(controller['motion_model'], 'DiffDrive')
                self.assertEqual(controller['vy_max'], 0.)
                self.assertEqual(controller['vx_min'], 0. if model.holonomic else -model.reverse)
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
                self.assertLessEqual(controller['desired_linear_vel'], 0.8)
                self.assertEqual(controller['lookahead_dist'], vehicle_profile(model)['rpp_lookahead_m'])
                self.assertLessEqual(controller['max_angular_accel'], model.angular_accel)
                self.assertEqual(controller['rotate_to_heading_min_angle'], 1.05)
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
            self.assertEqual(controller['use_velocity_scaled_lookahead_dist'], not options)
            if options:
                self.assertEqual(controller['lookahead_dist'], .9)
            for key in ('min_approach_linear_velocity', 'regulated_linear_scaling_min_speed'):
                self.assertLessEqual(controller[key], model.forward)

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
