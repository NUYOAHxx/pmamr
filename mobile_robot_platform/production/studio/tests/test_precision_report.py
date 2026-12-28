"""Check the evidence boundaries before publishing paired trial results."""
import json
import tempfile
import unittest
from pathlib import Path

from studio.point_matrix import BatchCapacity
from studio.precision_matrix import cases
from studio.precision_report import canonical, records, source, verify_trial
from studio.precision_view import outcome


class EvidenceTests(unittest.TestCase):
    def test_slice_seed_groups_and_exportable_combinations(self):
        from contextlib import redirect_stderr
        from io import StringIO
        from studio.slice_matrix import parse_args
        base = ['--source', 'unused', '--out', 'unused', '--case', 'differential/smac/graceful']
        self.assertEqual(parse_args(base)[0].seed, [80, 81, 82])
        self.assertEqual(parse_args(base + ['--seed', '1', '2', '--seed', '3'])[0].seed, [1, 2, 3])
        for invalid in (['--seed', '1', '--seed', '1'], ['--mode', 'both', '--hybrid-approach', 'turn'],
                        ['--mode', 'off', '--link-grid-goal']):
            with self.subTest(invalid=invalid), redirect_stderr(StringIO()), self.assertRaises(SystemExit):
                parse_args(base + invalid)
        self.assertTrue(parse_args([*base[:-1], 'differential/smac2d/graceful', '--mode', 'off',
                                    '--link-grid-goal'])[0].link_grid_goal)

    def test_batch_concurrency_reserves_headroom_without_changing_results(self):
        capacity = BatchCapacity(4)
        with self.assertRaises(TimeoutError):
            capacity.measure(lambda: (_ for _ in ()).throw(TimeoutError()))
        self.assertEqual(capacity.active, 0)
        fast = capacity.measure(lambda: dict(passed=True, max_sample_gap_ms=199.99))
        self.assertEqual(fast['next_batch_limit'], 4)
        slow = capacity.measure(lambda: dict(passed=True, max_sample_gap_ms=238.02))
        self.assertTrue(slow['passed'])
        self.assertEqual((slow['batch_limit'], slow['next_batch_limit']), (4, 2))
        failure = dict(passed=False, longest_step={'gap_ms': 328.63}, max_sample_gap_ms=23,
                       failures=['Simulator missed heartbeat: 328.6 ms > 250 ms'])
        failed = capacity.measure(lambda: failure)
        self.assertEqual((failed['batch_limit'], failed['next_batch_limit']), (2, 1))
        self.assertEqual(failed['failures'], failure['failures'])
        self.assertFalse(failed['passed'])
        self.assertEqual(capacity.measure(lambda: dict(passed=True))['batch_limit'], 1)

    def test_backoff_does_not_cancel_inflight_worlds_or_count_one_wave_twice(self):
        from concurrent.futures import ThreadPoolExecutor
        from threading import Barrier
        capacity, wave = BatchCapacity(4), Barrier(4, timeout=3)
        def slow():
            wave.wait()
            return dict(passed=True, max_sample_gap_ms=220)
        with ThreadPoolExecutor(max_workers=4) as pool:
            results = list(pool.map(capacity.measure, [slow]*4))
        self.assertEqual(capacity.limit, 2)
        self.assertEqual(capacity.active, 0)
        self.assertTrue(all(r['passed'] and r['batch_limit'] == 4 for r in results))

    def test_slice_tuning_targets_only_active_non_safety_fields(self):
        from studio.slice_matrix import strategy_for, tuning_overrides
        from vehicle_core.model import MODELS
        model = MODELS['mecanum']
        strategy = strategy_for(model.name, 'smac2d', 'graceful')
        values = {'graceful_max_m': .9, 'graceful_initial_yaw': 1.3}
        self.assertEqual(tuning_overrides(strategy, model, values), values)
        self.assertEqual(strategy['nav_tuning']['graceful_initial_yaw'], .42)
        with self.assertRaises(ValueError):
            tuning_overrides(strategy_for(model.name, 'navfn', 'mppi'), model, {'graceful_initial_yaw': 1.3})
        self.assertEqual(strategy['nav_tuning']['graceful_max_m'], .45)
        for invalid in (None, [], {'goal_xy_m': .09}, {'mppi_temperature': .16},
                        {'collision_monitor': 0}, {'graceful_max_m': True},
                        {'graceful_max_m': float('nan')}, {'graceful_max_m': 5},
                        {'graceful_initial_yaw': 0}, {'graceful_initial_yaw': 3.15}):
            with self.assertRaises(ValueError):
                tuning_overrides(strategy, model, invalid)

    def test_untouched_dwb_is_not_the_single_point_preset(self):
        from studio.projects import Draft
        from studio.slice_matrix import MODELS, configure_trial
        d = Draft.model_construct(model='differential', single_goal=True)
        for precision in (False, True):
            configure_trial(d, 'navfn', 'dwb', precision, False, False, base_dwb=True)
            self.assertEqual(d.nav_tuning, {'local_resolution_m': .025})
            self.assertEqual(d.planar_options(MODELS[d.model])['goal_xy_m'], .1 if precision else .003)
            configure_trial(d, 'navfn', 'dwb', precision, False, False)
            self.assertEqual(d.nav_tuning['dwb_goal_dist_scale'], 42)
        with self.assertRaisesRegex(ValueError, 'base_dwb'):
            configure_trial(d, 'navfn', 'mppi', True, False, False, base_dwb=True)

    def test_slice_export_rejects_duplicate_inputs_missing_and_outside_traces(self):
        from studio.precision_report import slice_records
        from unittest.mock import Mock
        store = Mock()
        hashes = {'map.png': 'test'}
        store.source.return_value = None, {'map_hashes': hashes, 'slice': {}}
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)
            inputs = dict(cases=['mecanum/smac2d/graceful'], seeds=[1], mode='off',
                          hashes=hashes, slice={}, kind='near')
            sample = dict(model='mecanum', planner='smac2d', controller='graceful',
                          seed=1, mode='off', passed=False, failures=['missing'], stage='navigation')
            def read(rows, **options):
                (path/'inputs.json').write_text(json.dumps(inputs | options))
                (path/'summary.jsonl').write_text('\n'.join(map(json.dumps, rows)))
                return list(slice_records(store, 'test', path))
            self.assertEqual(read([sample])[0]['evidence'], 'no_trace')
            with self.assertRaisesRegex(ValueError, 'Invalid base DWB batch'):
                read([sample], base_dwb=True)
            with self.assertRaisesRegex(ValueError, 'Missing trace'):
                read([dict(sample, passed=True)])
            with self.assertRaisesRegex(ValueError, 'Incomplete'):
                read([])
            with self.assertRaisesRegex(ValueError, 'duplicate'):
                read([sample, sample])
            with self.assertRaisesRegex(ValueError, 'duplicate'):
                read([sample], seeds=[1, 1])
            with self.assertRaisesRegex(ValueError, 'Invalid trace path'):
                read([dict(sample, trace='../mecanum-smac2d-graceful-1.json')])

    def test_current_view_uses_measured_off_rows_and_strict_on_rows(self):
        from studio.precision_view import paired_rows
        from unittest.mock import patch
        old = [dict(mode='on'), dict(mode='off')]
        current = [dict(mode='off', arrival_profile='point-3mm-v1')]
        with patch('studio.precision_view.read', side_effect=[old, current]):
            self.assertEqual(list(paired_rows('base', '', 'update')), [old[0], current[0]])
        with patch('studio.precision_view.read', side_effect=[old, old[1:]]):
            with self.assertRaisesRegex(ValueError, 'point-3mm-v1'):
                list(paired_rows('base', '', 'update'))

    def test_combining_measurements_requires_same_layout_and_plugins(self):
        from studio.precision_view import dataset, METRICS
        from unittest.mock import patch
        row = dict(mode='on', model='differential', planner='navfn', controller='dwb', preset='{}',
                   layout='{"grid_mm":25}', name='NavFn + DWB', batch='first', site='open',
                   planner_plugin='NavFn', controller_plugin='DWB', cruise_plugin='',
                   passed='False', failures='[]', **dict.fromkeys(METRICS, ''))
        for changes, error in ((dict(layout=''), 'layout'), (dict(layout='{"grid_mm":10}'), 'layout'),
                               (dict(controller_plugin='other'), 'plugins'), (dict(preset='{"x":1}'), 'presets')):
            off = dict(row, mode='off', arrival_profile='point-3mm-v1', **changes)
            with patch('studio.precision_view.read', side_effect=[[row], [off]]):
                with self.assertRaisesRegex(ValueError, error):
                    dataset('pair', 'base', {}, 'current')

    def test_each_pair_uses_the_same_preset(self):
        items = list(cases(['open', 'near']))
        self.assertEqual(len(items), 196)
        for i in range(0, len(items), 2):
            self.assertEqual(items[i][:-1], items[i+1][:-1])
            self.assertEqual((items[i][-1], items[i+1][-1]), ('off', 'on'))

    def test_preserve_unspecified_declarations_and_fail_on_partial_readback(self):
        with tempfile.TemporaryDirectory() as root:
            path = Path(root)
            row = dict(trace='a.json', key='frozen', plugins_matched=True, tuning={})
            (path/'domain-1.jsonl').write_text(json.dumps(row))
            audit = dict(status='matched', checked=1, generated_keys=['controller.v'],
                         observed={'controller.v': 1., 'map.topic': '/planar_123456789a/map'})
            trace = dict(project_key='frozen', tuning={}, navigation_readback=audit)
            (path/'a.json').write_text(json.dumps(trace))
            [(actual, explicit, inherited, original)] = list(records(path))
            self.assertEqual(original, trace)
            self.assertEqual(row, actual)
            self.assertEqual(explicit, {'controller.v': 1.})
            self.assertEqual(inherited, {'map.topic': '/{ns}/map'})
            self.assertEqual(canonical('/defaults_12345678/map'), inherited['map.topic'])
            audit['errors'] = {'controller': 'incomplete list'}
            (path/'a.json').write_text(json.dumps(trace))
            with self.assertRaisesRegex(ValueError, 'Inconsistent evidence'):
                list(records(path))

    def test_export_rejects_wrong_switch_target_verdict_and_missing_stop_evidence(self):
        import math
        from unittest.mock import patch
        from vehicle_core.model import MODELS, Pose
        model = MODELS['differential']
        goal = model.base(Pose(5., 2.5, math.radians(120)))
        trace = dict(goal=[goal.x, goal.y, goal.yaw])
        row = dict(model=model.name, planner='navfn', controller='dwb', mode='on',
                   requested_precision=True, site='open', goal=[5., 2.5, 120.], passed=True,
                   exit_code=0, tuning={})
        path = Path('test.json')
        for change in (dict(requested_precision=False), dict(site='near')):
            with self.assertRaisesRegex(ValueError, 'Wrong target'):
                verify_trial(path, trace, row | change)
        with patch('tools.planar_matrix.result', return_value={}), patch(
                'studio.point_matrix.measurement', return_value={'passed': False}):
            with self.assertRaisesRegex(ValueError, 'disagree on passed'):
                verify_trial(path, trace, row)
        with patch('tools.planar_matrix.result', return_value={}), patch(
                'studio.point_matrix.measurement', return_value={'passed': True}):
            with self.assertRaisesRegex(ValueError, '停稳采样证据'):
                verify_trial(path, trace, row)

    def test_only_same_plugin_with_omitted_value_is_comparable(self):
        field = 'controller_server.FollowPath.'
        row = dict(controller='nmpc', controller_plugin='mrp_terminal::NmpcController',
                   cruise_plugin='nav2_mppi_controller::MPPIController')
        probes = [dict(controller='mppi', supplied=[field+'critics'], defaults={field+'temperature': .3})]
        check = lambda key, v: source(field+key, v, row, probes)
        self.assertEqual(check('temperature', .3), ('写入值与默认相同', '0.3'))
        self.assertEqual(check('temperature', .18), ('写入值与默认不同', '0.3'))
        self.assertEqual(check('critics', []), ('显式装配或安全配置', ''))
        self.assertEqual(check('terminal_fine_switch', .1), ('平台控制器或评分项', ''))
        self.assertEqual(check('MrpAxisCritic.cost_weight', 8.), ('平台控制器或评分项', ''))
        self.assertEqual(check('unknown', 0.), ('无同插件默认读回', ''))

    def test_result_labels_never_count_a_failed_correction_as_a_pass(self):
        row = dict(passed='False', precision_started='True', corrected='True', failures='Static clearance')
        self.assertEqual(outcome(row), '净距')
        self.assertEqual(outcome(dict(row, failures='Simulator missed heartbeat')), '心跳')
        self.assertEqual(outcome(dict(row, passed='True')), '修正')
        self.assertEqual(outcome(dict(row, passed='True', corrected='False')), '停稳')
