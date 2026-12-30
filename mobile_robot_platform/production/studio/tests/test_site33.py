"""Regression checks for single-point acceptance and worker evidence."""
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from studio.planar import runtime_manifest
from studio.projects import Draft
from tools.planar_brake_trial import cancellation_window
from vehicle_core.model import MODELS
from vehicle_core.nav_config import point_strategies, station_strategies


class Site33(TestCase):
    def test_manifest_changes_with_checker(self):
        with TemporaryDirectory() as folder:
            root = Path(folder)
            checker = root/'vehicle_core/nav_config.py'
            checker.parent.mkdir()
            checker.write_text('old')
            old = runtime_manifest(root)
            checker.write_text('current')
            self.assertNotEqual(old, runtime_manifest(root))
            self.assertIn(sha256(checker.read_bytes()).hexdigest(), runtime_manifest(root))

    def test_axle_budget_and_explicit_override(self):
        model = MODELS['differential']
        draft = Draft.model_construct(mode='single', single_goal=True, precision_stop=False,
                                      controller='graceful', planner='navfn', nav_tuning={})
        limits = draft.arrival_defaults(model)
        self.assertAlmostEqual(limits['goal_xy_m'] + abs(model.center_x)*limits['goal_yaw_rad'], .001)
        draft.nav_tuning['goal_xy_m'] = .0004
        self.assertEqual(draft.planar_options(model)['goal_xy_m'], .0004)

    def test_grid_reserve_only_before_handoff(self):
        for controller in ('rpp', 'dwb'):
            d = Draft.model_construct(mode='single', single_goal=True, precision_stop=True,
                                      controller=controller, planner='smac2d', nav_tuning={})
            def options():
                return d.planar_options(MODELS['differential'], resolution=.025)
            self.assertEqual(options()['path_xy_reserve_m'], .036)
            self.assertEqual(options()['goal_xy_m'], .1)
            d.nav_tuning['path_xy_reserve_m'] = .025
            self.assertEqual(options()['path_xy_reserve_m'], .025)
            d.nav_tuning.clear()
            d.precision_stop = False
            self.assertNotIn('path_xy_reserve_m', options())

    def test_default_point_uses_continuous_terminal(self):
        d = Draft.model_construct(mode='single', single_goal=True, precision_stop=False,
                                  controller='dwb', planner='navfn', nav_tuning={})
        options = d.planar_options(MODELS['differential'], resolution=.025)
        self.assertEqual(options['terminal_range_m'], .2)
        self.assertTrue(options['goal_stopped'])
        d.platform_continuous = False
        self.assertNotIn('terminal_range_m', d.planar_options(MODELS['differential'], resolution=.025))

        def slowdown(catalog):
            return next(s['nav_tuning']['graceful_slowdown_m'] for s in catalog(MODELS['mecanum'])
                        if s['planner'] == 'smac' and s['controller'] == 'graceful')
        self.assertEqual(slowdown(point_strategies), .32)
        self.assertEqual(slowdown(station_strategies), .18)

    def test_success_race_only_while_cancel_pending(self):
        trace = dict(samples=[[1.], [1.1], [1.2]], nav2_action_succeeded=True)
        self.assertFalse(cancellation_window(trace))
        trace['cancel_race'] = dict(request_s=1.1, result_s=1.2, goal_id='01'*16, status=4, error_code=0)
        self.assertEqual(cancellation_window(trace), {1.1})
        trace['cancel_race']['status'] = 5
        with self.assertRaises(ValueError):
            cancellation_window(trace)
