"""Check the evidence boundaries before publishing paired trial results."""
from contextlib import redirect_stdout
from io import StringIO
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from studio.point_matrix import BatchCapacity
from studio.precision_matrix import cases
from studio.precision_report import canonical, records, source, verify_trial
from studio.precision_view import outcome


class FixedReportTests(unittest.TestCase):
    """Run the real compiler, summary, trace checks and export with a failed worker fixture."""
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.defaults = self.root/'defaults.jsonl'
        self.defaults.write_text(json.dumps(dict(planner='navfn', controller='dwb', supplied=[], defaults={})))
        one_strategy = patch('studio.precision_matrix.cases', side_effect=lambda sites: (
            (m, s, site, mode) for m, s, site, mode in cases(sites)
            if (m, s['planner'], s['controller']) == ('differential', 'navfn', 'dwb')))
        one_strategy.start()
        self.addCleanup(one_strategy.stop)

    @staticmethod
    def worker(path, packet, spec, domain, **kwargs):
        from tools.planar_matrix import result
        from vehicle_core.model import load_model, Pose
        model = load_model(packet['vehicle'])
        def base(point):
            p = model.base(Pose(*point))
            return [p.x, p.y, p.yaw]
        params = {'planner_server.GridBased.plugin': 'nav2_navfn_planner::NavfnPlanner',
                  'controller_server.FollowPath.plugin': 'dwb_core::DWBLocalPlanner',
                  'controller_server.goal_checker.xy_goal_tolerance': spec.overrides['goal_xy_m'],
                  'controller_server.goal_checker.yaw_goal_tolerance': spec.overrides['goal_yaw_rad']}
        if spec.overrides.get('terminal_range_m'):
            params['controller_server.FollowPath.cruise_plugin'] = params['controller_server.FollowPath.plugin']
            params['controller_server.FollowPath.plugin'] = 'mrp_terminal::Controller'
        trace = dict(scene='project', project_key=packet['key'], model=spec.model,
                     planner=spec.planner, controller=spec.controller, tuning=spec.overrides,
                     start_base=base(packet['start']), destination=packet['target'], goal=base(packet['target']),
                     final_error_m=1., yaw_error_rad=0., failures=['timeout'], navigation_passed=False,
                     navigation_readback=dict(status='matched', checked=len(params), generated_keys=list(params),
                                              observed={**params, 'map.topic': '/map'}),
                     arrival_profile=packet.get('arrival_profile'))
        path.write_text(json.dumps(trace))
        return result(path, 1, 'project', spec.planner, spec.controller, spec.overrides,
                      model=spec.model, precision=spec.precision)

    def batch(self, name, *flags):
        from studio.precision_matrix import main
        out = self.root/name
        args = ['precision_matrix', '--jobs', '1', '--out', str(out), *flags]
        with patch('sys.argv', args), patch('studio.point_matrix.run', self.worker), redirect_stdout(StringIO()):
            self.assertEqual(main(), 1)
        return out

    def test_site_matrix_to_csv_and_offline_view_with_retry(self):
        from studio.precision_report import export
        from studio.precision_view import read, render
        folder = self.batch('first')
        retry = self.batch('serial', '--retry', str(folder), '--retry-mode', 'on')
        out = self.root/'report'
        self.assertEqual(export(folder, self.defaults, out, retry), (6, 10, 2))
        hashes = json.loads((folder/'settings.json').read_text())['map_hashes']
        for suffix in ('', '-parameters', '-inherited'):
            for row in read(out, suffix):
                self.assertEqual(row['scene'], 'site')
                self.assertEqual(json.loads(row['map_hashes']), hashes)
                self.assertFalse(row.get('layout'))
        page = out/'report.html'
        render([('trial', out)], page)
        html = page.read_text()
        data = json.loads(html.split('const {batches,catalog}=')[1].splitlines()[0])['batches'][0]
        self.assertEqual(data['off_profile'], 'point-1mm-v2')
        self.assertIn('普通点 ≤ 1 mm / 1°', html)
        self.assertEqual(data['sites'], ['site-open', 'site-near'])
        self.assertEqual(data['start'], [1.5, 6., 0.])
        self.assertEqual(data['goals'], [[5., 6., 0.], [7.5, 7.05, 90.]])
        self.assertEqual(data['map_hashes'], hashes)
        self.assertIn('site-nearonserial', data['groups'][0]['runs'])
        self.assertNotIn('7.485', html)

    def test_point_flag_export_is_independent_of_checker_and_strict_verdict(self):
        from studio.precision_report import measurement, export
        folder = self.batch('off-only', '--mode', 'off')
        log = folder/'domain-65.jsonl'
        first, *other = log.read_text().splitlines()
        row = json.loads(first)
        from studio.planar_evidence import project_verdict
        from studio.precision_report import site_packet
        from studio.projects import Projects, SITE
        store = Projects(self.root/'project', self.root/'runs', [SITE])
        # The failed worker fixture has no motion frames. Keep the real
        # verdict calculation and the exporter's independent comparison.
        check = patch('studio.planar_evidence.verify_project_trace', return_value=None)
        check.start()
        self.addCleanup(check.stop)
        project_verdict(row, json.loads((folder/row['trace']).read_text()), site_packet(store, row))
        self.assertIs(row['acceptance']['point_passed'], False)
        row['acceptance']['point_passed'] = True
        log.write_text('\n'.join([json.dumps(row), *other]))
        with self.assertRaisesRegex(ValueError, 'acceptance'):
            export(folder, self.defaults, self.root/'forged')
        # Exercise the CSV projection independently of the failing worker.
        row.update(passed=True, task_passed=True, failures=[], exit_code=0)
        limits = {'controller_server.goal_checker.xy_goal_tolerance': .012,
                  'controller_server.goal_checker.yaw_goal_tolerance': .06}
        result = measurement(row, 'first', limits)
        self.assertEqual(result['checker_mm'], 12.)
        self.assertIs(result['point_passed'], True)
        self.assertIs(result['platform_passed'], False)
        self.assertEqual(result['arrival_profile'], 'point-1mm-v2')

    def test_original_v1_hash_and_override_survive_export(self):
        from math import radians
        from studio.precision_report import export, site_packet
        from studio.precision_view import read
        from studio.projects import Projects, SITE

        with patch.multiple('studio.projects', POINT_ARRIVAL='point-3mm-v1',
                            POINT_XY_M=.003, POINT_YAW_RAD=radians(3)):
            old = self.batch('v1', '--mode', 'off')
        out = self.root/'v1-report'
        export(old, self.defaults, out)
        for row in read(out):
            self.assertEqual(row['arrival_profile'], 'point-3mm-v1')
            self.assertEqual(float(row['checker_mm']), 3.)
            self.assertEqual(row['point_passed'], '')
        data = json.loads((old/'domain-65.jsonl').read_text().splitlines()[0])
        data['preset']['goal_xy_m'] = .012
        store = Projects(self.root/'project', self.root/'runs', [SITE])
        packet = site_packet(store, data)
        self.assertEqual(packet['settings']['nav_tuning']['goal_xy_m'], .012)
        self.assertEqual(packet['arrival_profile'], 'point-3mm-v1')

    def test_no_relabelling_settings_rows_or_frozen_keys(self):
        from studio.precision_report import export
        folder = self.batch('site')
        old = self.batch('legacy', '--scene', 'fab')
        out = self.root/'report'
        with self.assertRaisesRegex(ValueError, 'Retry scene'):
            export(folder, self.defaults, out, old)
        settings = folder/'settings.json'
        saved = json.loads(settings.read_text())
        for change in (dict(scene='fab'), dict(site=['open', 'near']), dict(layout={'grid_mm': 25}),
                       dict(map_hashes=None), dict(map_hashes={**saved['map_hashes'], 'fab_map_true.yaml': 'a'*64})):
            settings.write_text(json.dumps(saved | change))
            with self.subTest(change=change), self.assertRaises(ValueError):
                export(folder, self.defaults, out)
        settings.write_text(json.dumps(saved))
        log = folder/'domain-65.jsonl'
        row, *rest = log.read_text().splitlines()
        first = json.loads(row)
        for change in (dict(scene='fab'), dict(site='open'), dict(start=[7.485, 1.6, 90.]),
                       dict(map_hashes={}), dict(goal=[5., 2.5, 120.])):
            log.write_text('\n'.join([json.dumps(first | change), *rest]))
            with self.subTest(change=change), self.assertRaises(ValueError):
                export(folder, self.defaults, out)
        # Matching keys between trace and row alone cannot bind the map.
        first['key'] = json.loads((old/'domain-65.jsonl').read_text().splitlines()[0])['key']
        log.write_text('\n'.join([json.dumps(first), *rest]))
        path = folder/first['trace']
        path.write_text(json.dumps(dict(json.loads(path.read_text()), project_key=first['key'])))
        with self.assertRaisesRegex(ValueError, 'snapshot'):
            export(folder, self.defaults, out)
        self.assertFalse(out.exists())

    def test_split_switches_need_same_map_in_all_three_tables(self):
        from studio.precision_report import export, write
        from studio.precision_view import dataset, read, render
        first, update, old = (self.root/name for name in ('site-csv', 'off-csv', 'fab-csv'))
        export(self.batch('on', '--mode', 'on'), self.defaults, first)
        export(self.batch('off', '--mode', 'off'), self.defaults, update)
        export(self.batch('fab', '--scene', 'fab'), self.defaults, old)
        paired = dataset('pair', first, {}, update)
        self.assertEqual((paired['scene'], paired['off_profile']), ('site', 'point-1mm-v2'))
        with self.assertRaisesRegex(ValueError, 'scene'):
            dataset('pair', old, {}, update)
        for suffix in ('', '-parameters', '-inherited'):
            rows = list(read(update, suffix))
            file = update/f'precision{suffix}-gt25.csv'
            hashes = json.loads(rows[0]['map_hashes'])
            for field in hashes:
                wrong = dict(rows[0], map_hashes=json.dumps({**hashes, field: '1'*64}))
                write(file, [wrong, *rows[1:]])
                with self.subTest(suffix=suffix, file=field), self.assertRaisesRegex(ValueError, 'hashes'):
                    dataset('pair', first, {}, update)
            write(file, [r for r in read(old, suffix) if r['mode'] == 'off'])
            with self.subTest(suffix=suffix), self.assertRaisesRegex(ValueError, 'scene'):
                dataset('pair', first, {}, update)
            write(file, rows)
        for suffix in ('-parameters', '-inherited'):
            rows = list(read(update, suffix))
            file = update/f'precision{suffix}-gt25.csv'
            for version in ('', 'point-3mm-v1'):
                write(file, [dict(rows[0], arrival_profile=version), *rows[1:]])
                with self.assertRaisesRegex(ValueError, 'profile'):
                    dataset('pair', first, {}, update)
            write(file, rows)
        render([('pair', first)], self.root/'paired.html', update)
        self.assertTrue((self.root/'paired.html').is_file())

    def test_historical_csv_without_scene_never_becomes_site_evidence(self):
        from studio.precision_report import export, write
        from studio.precision_view import dataset, read, render
        out = self.root/'old'
        export(self.batch('fab', '--scene', 'fab'), self.defaults, out)
        for suffix in ('', '-parameters', '-inherited'):
            rows = [{k: v for k, v in r.items() if k not in ('scene', 'layout', 'start', 'goal')}
                    for r in read(out, suffix)]
            write(out/f'precision{suffix}-gt25.csv', rows)
        batch = dataset('site', out, {})
        self.assertEqual(batch['scene'], 'fab')
        self.assertIn('合成', batch['label'])
        self.assertEqual(batch['start'], (7.485, 1.6, 90.))
        self.assertEqual(batch['goals'], [(5., 2.5, 120.), (6.6, 3.6, 120.)])
        current = self.root/'current'
        export(self.batch('site'), self.defaults, current)
        with self.assertRaisesRegex(ValueError, 'separate reports'):
            render([('one', out), ('two', current)], self.root/'mixed.html')
        rows = list(read(out))
        for change in (dict(site='site-open'), dict(scene='site'), dict(goal='[5,6,0]')):
            write(out/'precision-gt25.csv', [dict(rows[0], **change), *rows[1:]])
            with self.subTest(change=change), self.assertRaises(ValueError):
                dataset('pair', out, {})


class EvidenceTests(unittest.TestCase):
    def test_frozen_viewer_pairs_match_the_trial_catalog(self):
        from studio.precision_report import point_poses
        from studio.precision_view import PAIRS
        for scene, (start, goals) in PAIRS.items():
            for site, goal in goals.items():
                self.assertEqual(point_poses(scene, site), (start, goal))

    def test_slice_seed_groups_and_exportable_combinations(self):
        from contextlib import redirect_stderr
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
            self.assertEqual(d.planar_options(MODELS[d.model])['goal_xy_m'], .1 if precision else .001)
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
        old = [dict(mode='on'), dict(mode='off')]
        current = [dict(mode='off', arrival_profile='point-3mm-v1')]
        with patch('studio.precision_view.read', side_effect=[old, current]):
            self.assertEqual(list(paired_rows('base', '', 'update')), [old[0], current[0]])
        with patch('studio.precision_view.read', side_effect=[old, old[1:]]):
            with self.assertRaisesRegex(ValueError, 'point-3mm-v1'):
                list(paired_rows('base', '', 'update'))

    def test_combining_measurements_requires_same_layout_and_plugins(self):
        from studio.precision_view import dataset, METRICS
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

    def test_v2_needs_audited_point_pass_not_checker_or_platform(self):
        from studio.precision_report import point_verdict
        from studio.point_matrix import trial_passed
        row = dict(mode='off', scene='site', arrival_profile='point-1mm-v2',
                   passed=True, platform_passed=False, point_comparison_passed=True,
                   acceptance=dict(point_profile='point-1mm-v2', point_passed=True))
        self.assertTrue(trial_passed(row))
        self.assertIs(point_verdict(row), True)
        for value in (False, None, 1, 'True'):
            self.assertFalse(trial_passed(dict(row, acceptance=dict(point_profile='point-1mm-v2', point_passed=value))))
        self.assertFalse(trial_passed(dict(row, passed=False)))
        self.assertFalse(trial_passed(dict(row, precision_started=True)))
        self.assertIsNone(point_verdict(dict(row, acceptance=dict(point_passed=True))))
        self.assertIsNone(point_verdict(dict(row, precision_started=True)))
        self.assertFalse(trial_passed(dict(row, arrival_profile='point-3mm-v1')))
        self.assertFalse(trial_passed(dict(row, mode='on', arrival_profile=None)))
        csv_row = dict(row, passed='True', platform_passed='False', point_comparison_passed='True',
                       corrected='False', precision_started='False')
        self.assertEqual(outcome(csv_row), '未复核')
        self.assertEqual(outcome(dict(csv_row, point_passed='True')), '普通点通过')
        self.assertEqual(outcome(dict(csv_row, point_passed='False')), '普通点未通过')
        self.assertEqual(outcome(dict(csv_row, point_passed='True', precision_started='True')), '未复核')
        self.assertEqual(outcome(dict(csv_row, arrival_profile='point-3mm-v1', point_passed='True')), '仅对照达标')

    def test_site_comparison_is_not_a_platform_result(self):
        from studio.point_matrix import trial_passed
        row = dict(scene='site', passed='True', corrected='False', precision_started='False')
        self.assertEqual(outcome(row), '未复核')
        self.assertEqual(outcome(dict(row, platform_passed='False', point_comparison_passed='True')), '仅对照达标')
        self.assertEqual(outcome(dict(row, platform_passed='True')), '通过')
        for value in (False, None, 1, 'True'):
            self.assertFalse(trial_passed(dict(scene='site', passed=True, platform_passed=value)))
        self.assertTrue(trial_passed(dict(scene='site', passed=True, platform_passed=True)))
        self.assertTrue(trial_passed(dict(scene='fab', passed=True)))
