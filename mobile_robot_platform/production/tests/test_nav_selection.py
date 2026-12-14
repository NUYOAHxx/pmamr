from types import SimpleNamespace
import unittest

from test_carter import selection
from test_production import Files
from vehicle_core.course import prepare, verify_run, write_json
from vehicle_core.export_nav2 import OUTPUT, catalog
from vehicle_core.model import MODELS, load_model
from vehicle_core.nav_config import nav_parameters


def render(model, options=None):
    settings = {} if options is None else {'navigation': options}
    case = SimpleNamespace(model=model, settings=settings, frame=lambda frame: 'test/' + frame)
    params = nav_parameters(case)
    planner = params['planner_server']['ros__parameters']['GridBased']
    controller = params['controller_server']['ros__parameters']['FollowPath']
    return params, planner, controller


class NavSelection(Files):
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
                self.assertEqual(controller['motion_model'], 'Omni' if model.holonomic else 'DiffDrive')
                self.assertEqual(controller['vy_max'], model.lateral)
                self.assertEqual(controller['vx_min'], -model.reverse)
                self.assertEqual(controller['az_max'], model.angular_accel)
                self.assertTrue(controller['CostCritic']['consider_footprint'])
                self.assertTrue(params['controller_server']['ros__parameters']['enable_stamped_cmd_vel'])
                self.assertEqual(params['collision_monitor']['ros__parameters']['cmd_vel_out_topic'], 'cmd_vel')

    def test_rpp_is_forward_only_and_can_use_either_global_planner(self):
        model = MODELS['differential']
        for name in ('navfn', 'smac'):
            with self.subTest(planner=name):
                _, planner, controller = render(model, {'planner': name, 'controller': 'rpp'})
                self.assertTrue(controller['plugin'].endswith('::RegulatedPurePursuitController'))
                self.assertFalse(controller['allow_reversing'])
                self.assertTrue(controller['use_collision_detection'])
                self.assertLessEqual(controller['desired_linear_vel'], model.forward)
                if name == 'smac':
                    self.assertEqual(planner['motion_model_for_search'], 'DUBIN')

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
