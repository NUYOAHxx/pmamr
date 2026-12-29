"""Studio navigation overrides through the production Nav2 serializer."""
from types import SimpleNamespace
import unittest

from vehicle_core.model import MODELS, load_model
from vehicle_core.nav_config import editor_profile, nav_parameters, parameter_yaml, tuning, tuning_defaults

try:
    import yaml
except ImportError:  # Production core can run without PyYAML.
    yaml = None


class NavigationEditor(unittest.TestCase):
    def render(self, controller, options, model=MODELS['differential'], slow=False, planner='smac'):
        settings = dict(navigation=dict(controller=controller, planner=planner),
                        nav_tuning=options, low_rtf=slow)
        case = SimpleNamespace(model=model, settings=settings, frame=lambda name: 'robot01/' + name)
        params = nav_parameters(case)
        text = parameter_yaml(params)
        if yaml is not None:
            self.assertEqual(yaml.safe_load(text), params)
        return (params['planner_server']['ros__parameters']['GridBased'],
                params['controller_server']['ros__parameters'], text)

    def test_graceful_budgets_reach_each_planner_and_progress_checker(self):
        from vehicle_core.nav_config import point_strategies, station_strategies, strategy_catalog

        for model in MODELS.values():
            for catalog in (strategy_catalog, point_strategies, station_strategies):
                for entry in catalog(model):
                    if entry['controller'] != 'graceful':
                        continue
                    name = entry['planner']
                    with self.subTest(model=model.name, catalog=catalog.__name__, planner=name):
                        planner, server, _ = self.render('graceful', entry['nav_tuning'], model, planner=name)
                        self.assertEqual(server['failure_tolerance'], 1.)
                        progress = server['progress_checker']
                        self.assertEqual(progress['required_movement_radius'], .005)
                        self.assertEqual(progress['movement_time_allowance'], 20.)
                        if name == 'navfn':
                            self.assertNotIn('max_planning_time', entry['nav_tuning'])
                            self.assertNotIn('max_planning_time', planner)
                        else:
                            self.assertEqual(planner['max_planning_time'], 8.)

    def test_station_rpp_scales_by_speed_only_when_applied(self):
        from vehicle_core.nav_config import station_strategies
        for baseline in (False, True):
            entry = next(s for s in station_strategies(MODELS['differential'], baseline=baseline)
                         if s['default'])
            _, server, _ = self.render('rpp', entry['nav_tuning'], planner='navfn')
            follow = server['FollowPath']
            self.assertEqual(follow['use_velocity_scaled_lookahead_dist'], not baseline)
            if not baseline:
                self.assertEqual([follow[key] for key in ('min_lookahead_dist', 'lookahead_time',
                                                          'max_lookahead_dist')], [.2, 1., .6])
            _, fixed, _ = self.render('rpp', dict(entry['nav_tuning'], rpp_lookahead_m=.48), planner='navfn')
            self.assertFalse(fixed['FollowPath']['use_velocity_scaled_lookahead_dist'])
            self.assertEqual(fixed['FollowPath']['lookahead_dist'], .48)

    def test_hybrid_and_dwb_weights(self):
        values = dict(angle_quantization_bins=96, smac_cost=3, dwb_obstacle_scale=.04,
                      dwb_path_align_scale=15, dwb_goal_align_scale=12, dwb_path_dist_scale=19,
                      dwb_goal_dist_scale=22, dwb_rotate_scale=30)
        planner, server, text = self.render('dwb', values)
        self.assertIs(type(planner['angle_quantization_bins']), int)
        self.assertIn('angle_quantization_bins: 96\n', text)
        self.assertIn('cost_penalty: 3.0\n', text)
        for critic, value in [('ObstacleFootprint', .04), ('PathAlign', 15.), ('GoalAlign', 12.),
                              ('PathDist', 19.), ('GoalDist', 22.), ('RotateToGoal', 30.)]:
            self.assertEqual(server['FollowPath'][critic + '.scale'], value)
            self.assertIn(f'{critic}.scale: {value}\n', text)
        navfn, _, _ = self.render('dwb', values, planner='navfn')
        self.assertFalse({'cost_penalty', 'angle_quantization_bins'} & navfn.keys())

    def test_dwb_oscillation_reset_is_opt_in(self):
        key = 'Oscillation.oscillation_reset_angle'
        _, server, _ = self.render('dwb', {})
        self.assertNotIn(key, server['FollowPath'])
        _, server, _ = self.render('dwb', {'dwb_oscillation_angle_rad': .05})
        self.assertEqual(server['FollowPath'][key], .05)
        with self.assertRaises(ValueError):
            self.render('dwb', {'dwb_oscillation_angle_rad': 0.})

    def test_omni_mppi_single_controller(self):
        values = dict(mppi_goal_weight=7, mppi_path_follow_weight=8.5, batch_size=900,
                      smac_cost=4, angle_quantization_bins=96, dwb_obstacle_scale=.3)
        planner, server, text = self.render('mppi', values, MODELS['mecanum'], slow=True)
        self.assertIn('cost_travel_multiplier: 4.0\n', text)
        self.assertNotIn('angle_quantization_bins', planner)
        self.assertNotIn('ObstacleFootprint.scale', text)
        self.assertEqual(server['controller_plugins'], ['FollowPath'])
        for name in server['controller_plugins']:
            plugin = server[name]
            self.assertEqual(plugin['batch_size'], 512)
            self.assertEqual(plugin['GoalCritic']['cost_weight'], 7.)
            self.assertEqual(plugin['PathFollowCritic']['cost_weight'], 8.5)
            self.assertTrue(plugin['CostCritic']['consider_footprint'])

    def test_rpp_caps_and_defaults(self):
        values = dict(rpp_approach_mps=.15, rpp_regulated_mps=.3, rpp_cost_dist_m=.1)
        _, server, text = self.render('rpp', values)
        self.assertIn('min_approach_linear_velocity: 0.15\n', text)
        self.assertIn('regulated_linear_scaling_min_speed: 0.3\n', text)
        self.assertIn('cost_scaling_dist: 0.1\n', text)
        self.assertTrue(server['FollowPath']['use_collision_detection'])
        model = load_model(dict(model='differential', overrides=dict(forward=.05)))
        _, server, _ = self.render('rpp', dict(values, rpp_cost_dist_m=2), model)
        plugin = server['FollowPath']
        self.assertEqual(plugin['min_approach_linear_velocity'], .05)
        self.assertEqual(plugin['regulated_linear_scaling_min_speed'], .05)
        self.assertLess(plugin['cost_scaling_dist'], 2)
        defaults = tuning_defaults(model)
        self.assertEqual(defaults['smac_cost'], 2.)
        self.assertEqual(tuning_defaults(MODELS['mecanum'])['smac_cost'], 2.)
        self.assertEqual(defaults['angle_quantization_bins'], 72)
        self.assertEqual(defaults['rpp_approach_mps'], .05)
        self.assertEqual(defaults['rpp_regulated_mps'], .25)
        self.assertEqual(defaults['rpp_cost_dist_m'], .6)
        self.assertEqual(defaults['rpp_min_m'], .3)
        self.assertEqual(defaults['rpp_max_m'], .9)
        self.assertEqual(defaults['rpp_speed_mps'], .5)
        self.assertEqual(defaults['dwb_path_dist_scale'], 32.)
        self.assertEqual(defaults['dwb_linear_step_m'], .05)
        self.assertEqual(defaults['mppi_wz_std'], .2)
        self.assertEqual(defaults['batch_size'], 1000)
        profile = editor_profile(model)
        self.assertEqual(profile['rpp_rotate_speed'], 1.8)
        self.assertEqual(profile['rpp_rotate_angle'], .785)
        self.assertEqual(profile['mppi_path_align_weight'], 10.)
        self.assertEqual(profile['mppi_path_angle_weight'], 2.2)

    def test_sweep_changes_generated_critic_and_resets_fixed_mode(self):
        from vehicle_core.experiments import comparison_grid
        plan = dict(all=False, nav=False, axes=[[0,0,1]]*3)
        for controller,key,values in [('dwb','dwb_path_dist_scale',[12.,18.]),
                                      ('mppi','mppi_goal_weight',[2.,6.]),
                                      ('rpp','rpp_min_m',[.12,.25]),
                                      ('dwb','smac_cost',[1.5,2.5])]:
            plan['sweep'] = dict(key=key,values=values)
            rows = comparison_grid('differential',[840,510,612],'smac',controller,plan,
                                   tuning_values={'rpp_lookahead_m':.5})['rows']
            self.assertEqual([r['nav_tuning'][key] for r in rows],values)
            if controller == 'rpp':
                self.assertNotIn('rpp_lookahead_m',rows[0]['nav_tuning'])
            self.assertNotEqual(*(self.render(controller,r['nav_tuning']) for r in rows))

    def test_safety_layers_and_monitor(self):
        opts = dict(local_decay=3.5,global_decay=6,local_inflation_m=.9,global_inflation_m=1.1,
                    window_m=12,local_resolution_m=.04,mark_range_m=8.,clear_range_m=9.,
                    local_update_hz=12.,global_update_hz=4.,local_publish_hz=6.,global_publish_hz=3.,
                    scan_timeout_s=.3,velocity_timeout_s=.25,collision_horizon_s=3.)
        case = SimpleNamespace(model=MODELS['differential'],frame=lambda n:'robot02/'+n,
                               settings=dict(navigation=dict(controller='rpp'),nav_tuning=opts,fleet={}))
        params=nav_parameters(case)
        for scope, decay, inflation in [('local',3.5,.9),('global',6.,1.1)]:
            key=scope+'_costmap'
            layer=params[key][key]['ros__parameters']
            self.assertEqual(layer['inflation_layer']['inflation_radius'],inflation)
            self.assertEqual(layer['inflation_layer']['cost_scaling_factor'],decay)
            self.assertEqual(layer['update_frequency'],opts[scope+'_update_hz'])
            self.assertEqual(layer['publish_frequency'],opts[scope+'_publish_hz'])
            for name in ('obstacle_layer','vehicle_layer'):
                scan=layer[name]['scan']
                self.assertTrue(scan['marking'] and scan['clearing'])
                self.assertEqual((scan['obstacle_max_range'],scan['raytrace_max_range']),(8.,9.))
                self.assertTrue(scan['topic'].startswith('/robot02/'))
        local=params['local_costmap']['local_costmap']['ros__parameters']
        self.assertEqual((local['width'],local['height'],local['resolution']),(12,12,.04))
        self.assertIs(type(local['width']),int)
        self.assertEqual(params['controller_server']['ros__parameters']['FollowPath']['inflation_cost_scaling_factor'],3.5)
        monitor=params['collision_monitor']['ros__parameters']
        self.assertEqual(monitor['FootprintApproach']['time_before_collision'],3.)
        self.assertEqual(monitor['source_timeout'],.3)
        self.assertEqual(params['velocity_smoother']['ros__parameters']['velocity_timeout'],.25)
        case.settings['low_rtf']=True
        slow=nav_parameters(case)
        for scope,cap in [('local_costmap',2.),('global_costmap',1.)]:
            self.assertEqual(slow[scope][scope]['ros__parameters']['publish_frequency'],cap)
        self.render('rpp',opts)

    def test_window_uses_active_controller_without_shrinking_existing_defaults(self):
        from vehicle_core.nav_config import safety_configuration, vehicle_profile
        model = MODELS['differential']
        def report(controller, **options):
            settings = dict(navigation=dict(controller=controller, planner='navfn'),
                            clearance_m=dict(static=.1), nav_tuning=options)
            return safety_configuration(model, settings, vehicle_profile(model, settings))
        self.assertEqual(report('dwb')['effective']['window_m'], 9)
        dwb = report('dwb', window_m=6, local_resolution_m=.025)
        self.assertEqual(dwb['minimum_window_m'], 6)
        self.assertFalse(dwb['errors'])
        self.assertEqual(report('mppi')['minimum_window_m'], 9)
        self.assertTrue(report('mppi', window_m=6)['errors'])
        self.assertEqual(report('mppi', mppi_time_steps=34)['minimum_window_m'], 6)

    def test_safety_cross_checks(self):
        for option in [dict(mark_range_m=1.),dict(clear_range_m=9.),dict(clear_range_m=13),
                       dict(local_publish_hz=11),dict(window_m=5.5),dict(window_m=60,local_resolution_m=.02),
                       dict(local_inflation_m=.2),dict(collision_horizon_s=.99),dict(scan_timeout_s=.6)]:
            with self.subTest(option=option), self.assertRaises(ValueError):
                self.render('dwb',option)

    def test_invalid_values(self):
        for key, value in [('angle_quantization_bins', 73), ('angle_quantization_bins', 72.5),
                           ('angle_quantization_bins', 362), ('smac_cost', False),
                           ('dwb_obstacle_scale', 0), ('dwb_rotate_scale', -1),
                           ('mppi_goal_weight', float('nan')), ('mppi_path_follow_weight', 101),
                           ('rpp_cost_dist_m', float('inf')), ('rpp_approach_mps', '0.2'),
                           ('rpp_regulated_mps', 0), ('use_collision_detection', 0)]:
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                tuning({'nav_tuning': {key: value}})
