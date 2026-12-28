from pathlib import Path
import tempfile
import unittest

from studio.projects import FAB, Projects


class TravelPresets(unittest.TestCase):
    def setUp(self):
        home = tempfile.TemporaryDirectory()
        self.addCleanup(home.cleanup)
        self.store = Projects(Path(home.name), Path(home.name) / 'runs', [FAB])
        self.template = self.store.template(next(iter(self.store.sources)))

    def draft(self, name, planner, controller, options):
        return self.template['new_project'].model_copy(update=dict(
            model=name, planner=planner, controller=controller, nav_tuning=options))

    def test_lateral_presets_enable_straight_heading_except_graceful(self):
        for catalog in ('strategy_catalog', 'point_strategies', 'station_strategies'):
            for name, entries in self.template[catalog].items():
                for item in entries:
                    with self.subTest(catalog=catalog, model=name, preset=item['name']):
                        options = item.get('nav_tuning', {})
                        if name == 'differential':
                            self.assertNotIn('travel_mode', options)
                            continue
                        controller = item['controller']
                        draft = self.draft(name, item['planner'], controller, options)
                        preview = self.store.navigation_preview(draft)
                        follow = preview['controllers']['FollowPath']
                        smoother = preview['smoother']
                        if controller == 'graceful':
                            self.assertEqual(options['travel_mode'], 2)
                            self.assertIn('禁止横移', item['note'])
                            self.assertFalse(follow['allow_backward'])
                            self.assertEqual(smoother['min_velocity'][:2], [0., 0.])
                            self.assertEqual(smoother['max_velocity'][1], 0.)
                            continue
                        self.assertEqual(options['travel_mode'], 0)
                        self.assertIn('直道车头向前', item['note'])
                        self.assertLess(smoother['min_velocity'][0], 0.)
                        self.assertGreater(smoother['max_velocity'][1], 0.)
                        if controller == 'dwb':
                            self.assertIn('MrpAxis', follow['critics'])
                            self.assertGreater(follow['MrpAxis.scale'], 0.)
                        else:
                            self.assertIn('MrpAxisCritic', follow['critics'])
                            self.assertGreater(follow['MrpAxisCritic']['cost_weight'], 0.)
                            if controller == 'nmpc':
                                self.assertEqual(follow['terminal_straight_length'],
                                                 follow['MrpAxisCritic']['straight_length'])

    def test_saved_values_survive_reload_and_only_missing_mode_uses_default(self):
        for name in ('mecanum', 'orthogonal_omni', 'dual_steer'):
            self.assertEqual(self.template['profiles'][name]['travel_mode'], 0)
            for mode in (None, 0, 1, 2):
                with self.subTest(model=name, mode=mode):
                    options = {'mppi_axis_weight': 5.}
                    if mode is not None:
                        options['travel_mode'] = mode
                    saved = self.store.save(self.draft(name, 'lattice', 'mppi', options.copy()))
                    loaded = self.store.saved_draft(saved['id'], saved['revision'])
                    follow = self.store.navigation_preview(loaded)['controllers']['FollowPath']
                    self.assertEqual(loaded.nav_tuning, options)
                    self.assertEqual(follow['motion_model'], 'DiffDrive' if mode == 2 else 'Omni')
                    if mode in (None, 0):
                        self.assertEqual(follow['MrpAxisCritic']['cost_weight'], 5.)
                    else:
                        self.assertNotIn('MrpAxisCritic', follow['critics'])

    def test_incompatible_modes_are_rejected_without_rewriting_the_project(self):
        legacy = self.draft('dual_steer', 'smac', 'graceful', {})
        preview = self.store.navigation_preview(legacy, explain=True)
        self.assertEqual(preview['inventory']['defaults']['travel_mode'], 2)
        self.assertEqual(preview['smoother']['max_velocity'][1], 0.)
        self.assertEqual(legacy.nav_tuning, {})
        for controller, mode in [('graceful', 0), ('graceful', 1), ('nmpc', 2)]:
            with self.subTest(controller=controller, mode=mode):
                draft = self.draft('dual_steer', 'smac', controller, {'travel_mode': mode})
                with self.assertRaisesRegex(ValueError, 'Graceful|NMPC'):
                    self.store.navigation_preview(draft)
                self.assertEqual(draft.nav_tuning, {'travel_mode': mode})
