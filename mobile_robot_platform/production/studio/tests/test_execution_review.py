"""Site-only input checks. No worker, live station, simulator, or asset fixture."""
import csv
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

from studio import execution_review as audit
from studio.bridge import KitBridge
from studio.preflight import check_navigation, execution_blockers, inspect_run
from studio.projects import Draft, Projects, SITE, site_fleet_plan
from vehicle_core import course, nav_config as nav, supply
from vehicle_core.model import MODELS, Pose


class ExecutionReview(TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.home = Path(tmp.name).resolve()
        self.store = Projects(self.home, self.home / 'runs', [SITE])
        self.base = self.store.template(next(iter(self.store.sources)))['draft']
        self.before = self.store.db.read_bytes()

    def tearDown(self):
        self.assertEqual(self.store.db.read_bytes(), self.before)
        self.assertEqual(list(self.store.runs.iterdir()), [])

    def draft(self, **values):
        return Draft.model_validate({**self.base.model_dump(), **values})

    def check(self, draft, locked=None):
        before = draft.model_dump_json()
        with patch('subprocess.Popen', side_effect=AssertionError('no workers')), \
             patch('vehicle_core.course.freeze', side_effect=AssertionError('no RUN')):
            row = audit.review(self.store, draft, fixed_targets=locked)
        self.assertEqual(before, draft.model_dump_json())
        self.assertEqual(row['status'], 'blocked')
        self.assertFalse(row['authorized'] or row['runnable'] or row['formal_acceptance'])
        self.assertTrue({'authorization', 'station', 'frozen_run'} <= row['blockers'].keys())
        json.dumps(row, allow_nan=False)
        return row

    def test_map_registration_wrong_source_hash_and_missing_placement(self):
        row = self.check(self.draft(source='unregistered'))
        self.assertIn('input', row['blockers'])
        with patch.dict(audit.MAP_HASHES, map_pgm='0'*64):
            self.assertIn('摘要', self.check(self.base)['blockers']['input'])
        for flag in ('missing_start', 'missing_goal'):
            row = self.check(self.draft(**{flag: True}))
            self.assertFalse(row['planar_compiled'] or row['formal_projected'])
            self.assertIn('planar', row['blockers'])

    def test_restricted_pose_is_rejected_without_relaxing_or_moving_it(self):
        fixed = [4.28, 8.86, -2.5307274]
        for model in ('differential', 'mecanum', 'orthogonal_omni', 'dual_steer'):
            with self.subTest(model=model):
                row = self.check(self.draft(model=model, goal=fixed, precision_stop=True),
                                 [('地图终点', fixed)])
                target, = row['targets']
                self.assertEqual(target['target'], fixed)
                self.assertEqual((row['static_mm'], row['peer_mm']), (100., 50.))
                self.assertFalse(row['fixed_verified'] or target['footprint_ok'])
                self.assertTrue({'clearance', 'planar', 'formal_projection'} <= row['blockers'].keys())
                if model == 'dual_steer':
                    self.assertIsNone(target['available_mm'])
                else:
                    self.assertAlmostEqual(target['available_mm'], 1.47, delta=.02)
        reduced = self.check(self.draft(goal=fixed, static_clearance_m=.001))
        self.assertIn('reduced_clearance', reduced['blockers'])
        self.assertIn('target_changed', self.check(self.base, [('地图终点', fixed)])['blockers'])

    def test_compiler_cannot_substitute_a_different_valid_point_or_heading(self):
        original = audit.compile_project
        for new in ([9., 6., 0.], [5., 6., .01]):
            def changed(*args):
                view, packet, model = original(*args)
                packet['stops'] = [('地图终点', new)]
                view['key'] = audit.project_key(packet)
                return view, packet, model

            with patch.object(audit, 'compile_project', changed):
                row = self.check(self.base)
            self.assertEqual(row['targets'][0]['target'], [5., 6., 0.])
            self.assertIn('target_changed', row['blockers'])
            self.assertFalse(row['fixed_verified'])

    def test_keepout_cannot_trigger_new_station_search(self):
        fixed = [2.8, 11.8, -1.832595714594046]
        draft = self.draft(single_goal=False, stops=[dict(id='A1', goal_center_map=fixed, gap_mm=150)],
                           precision_stop=True, keepouts=[[2.75, 11.75, 2.85, 11.85]])
        row = self.check(draft)
        self.assertEqual(row['targets'][0]['target'], fixed)
        self.assertIn('clearance', row['blockers'])
        self.assertFalse(row['planar_compiled'] or row['formal_projected'])
        wall = self.check(self.draft(keepouts=[[3., -6., 3.5, 17.8]]))
        self.assertTrue(wall['targets'][0]['footprint_ok'])
        self.assertIn('preflight', wall['blockers'])

    def test_native_point_and_precision_compare_controller_and_arrival_separately(self):
        row = self.check(self.draft(precision_stop=False))
        self.assertTrue(row['fixed_verified'])
        self.assertIn('usd', row['blockers'])
        self.assertEqual(row['machine_roots'], 0)
        self.assertEqual(row['acceptance']['planar_mm_deg'], [3., 3.])
        self.assertEqual(row['acceptance']['formal_mm_deg'], [.01, .01])
        self.assertIn('arrival_limits', row['execution_blockers'])
        self.assertFalse(row['formal_run_blockers'])
        params, = row['navigation']
        self.assertEqual(params['changes']['controller_server.goal_checker.xy_goal_tolerance'],
                         dict(planar=.003, formal=.00001))
        for side in ('planar', 'formal'):
            self.assertEqual(len(params[side]['costmaps']), 2)
            for costmap in params[side]['costmaps'].values():
                self.assertEqual((costmap['resolution'], costmap['footprint_padding']), (.025, .1))
        fine = self.check(self.draft(precision_stop=True))
        self.assertEqual(fine['near_handoff_mm'], 200.)
        self.assertTrue(fine['formal_legs'][0]['direct'])
        self.assertIn('post_nav_motion', fine['differences'])
        self.assertNotIn('arrival_limits', fine['differences'])
        self.assertNotIn('post_nav_motion', row['differences'])

    def test_lattice_identity_and_graceful_freeze_block(self):
        lattice = self.check(self.draft(planner='lattice'))
        params, = lattice['navigation']
        self.assertEqual(params['formal']['identity']['lattice'], params['planar']['identity']['lattice'])
        self.assertIn('nav2_smac_planner', params['required_packages'])
        graceful = self.check(self.draft(controller='graceful'))
        self.assertTrue(graceful['planar_compiled'])
        self.assertIn('Graceful', graceful['blockers']['controller'])
        self.assertFalse(graceful['navigation'])

    def test_nmpc_handoff_is_not_a_formal_direct_goal_tolerance(self):
        for planner in ('navfn', 'lattice', 'smac'):
            draft = self.draft(model='dual_steer', planner=planner, controller='nmpc',
                               single_goal=False, precision_stop=True, nav_tuning=dict(travel_mode=0.),
                               stops=[dict(id='A1', goal_center_map=[5., 6., 0.], gap_mm=150)])
            row = self.check(draft)
            self.assertIn('post_nav_motion', row['execution_blockers'])
            params, = row['navigation']
            self.assertEqual(len(params['changes']), 3)
            self.assertEqual(set(params['reasons'].values()), {'nmpc_handoff'})
            self.assertEqual(params['changes']['controller_server.FollowPath.terminal_band'],
                             dict(planar=.003, formal=.00001))
            self.assertEqual(row['acceptance'], dict(formal_hold_s=.5, formal_mm_deg=[.01, .01],
                                                     planar_mm_deg=[.01, .01]))
            self.assertEqual(params['formal']['goal_checker']['yaw_goal_tolerance'], nav.GOAL_YAW_RAD)
            self.assertIn('nav2_mppi_controller', params['required_packages'])

    def test_fleet_scan_explanation_is_limited_to_the_actual_layer_values(self):
        draft = self.draft(mode='fleet', fleet_plan=site_fleet_plan(self.base))
        row = self.check(draft)
        self.assertEqual(set(row['execution_blockers']), {'fleet_scans'})
        self.assertFalse(row['formal_run_blockers'])
        self.assertEqual(row['fleet_scan_fields'], {'robot01': 32, 'robot02': 32})
        for p in row['navigation']:
            self.assertEqual(len(p['changes']), 32)
            self.assertEqual(set(p['reasons'].values()), {'fleet_scans'})
            for scope in ('local_costmap', 'global_costmap'):
                prefix = f'{scope}/{scope}.'
                self.assertEqual(p['changes'][prefix+'vehicle_layer.scan.topic']['formal'],
                                 f"/{p['robot']}/planning_scan")
                self.assertEqual(p['changes'][prefix+'obstacle_layer.scan.topic']['formal'],
                                 f"/{p['robot']}/scene_scan")
        original = course.formal_parameters
        def wrong_topic(case):
            params = original(case)
            local = params['local_costmap']['local_costmap']['ros__parameters']
            local['vehicle_layer']['scan']['topic'] = '/wrong/planning_scan'
            return params
        with patch.object(course, 'formal_parameters', wrong_topic):
            changed = self.check(draft)
        for p in changed['navigation']:
            self.assertEqual(p['reasons']['local_costmap/local_costmap.vehicle_layer.scan.topic'], 'other')
        self.assertEqual(changed['fleet_scan_fields'], {'robot01': 31, 'robot02': 31})

    def test_entry_changes_gate_not_center_and_formal_exit_is_required(self):
        stop = dict(id='P01', goal_center_map=[5., 6., 0.], gap_mm=120)
        row = self.check(self.draft(single_goal=False, stops=[stop], entry_mm=200, precision_stop=True))
        p, = row['planar_legs']
        f, = row['formal_legs']
        for leg in (p, f):
            self.assertEqual(leg['target'], stop['goal_center_map'])
            self.assertEqual(leg['gate'], [4.8, 6., 0.])
            self.assertFalse(leg['machine'])
        self.assertFalse(p['departure'])
        self.assertTrue(f['departure'])
        self.assertGreater(len(f['entry_options']), 1)
        self.assertIn('departure', row['differences'])
        off = self.check(self.draft(single_goal=False, stops=[stop], entry_mm=200, precision_stop=False))
        self.assertIn('preflight', off['blockers'])
        machine = dict(id='P01', machine_root='/unregistered', station_map=[5., 6., 0.], gap_mm=120)
        invalid = self.check(self.draft(single_goal=False, stops=[machine]))
        self.assertIn('机台', invalid['blockers']['input'])

    def test_route_repeats_order_back_home_and_locked_centers(self):
        stops = [dict(id=k, goal_center_map=[x, 6., 0.], gap_mm=120) for k, x in [('A', 5.), ('B', 9.)]]
        draft = self.draft(precision_stop=True, single_goal=False, stops=stops,
                           route=dict(ids=['A', 'B'], return_home=True, cycles=2))
        locked = [('A', [5., 6., 0.]), ('B', [9., 6., 0.]), ('返回起点', list(self.base.start))] * 2
        row = self.check(draft, locked)
        self.assertTrue(row['fixed_verified'])
        self.assertTrue({'entry', 'departure', 'post_nav_motion'} <= set(row['differences']))
        self.assertEqual([bool(v['gate']) for v in row['planar_legs']], [True, True, False]*2)
        self.assertTrue(all(v['direct'] and not v['gate'] for v in row['formal_legs']))
        self.assertIn('target_changed', self.check(draft, locked[::-1])['blockers'])
        locks = audit._locks({draft.model: stops})
        self.assertTrue(audit._snapshot(self.store, draft, locks)['fixed_verified'])
        with self.assertRaises(ValueError):
            audit._locks({draft.model: stops + stops})
        for changed in [dict(start=(1.6, 6., 0.)), dict(stops=stops[:1]),
                        dict(stops=[dict(stops[0], goal_center_map=[5., 6., .001]), stops[1]])]:
            mismatch = audit._snapshot(self.store, Draft.model_validate(draft.model_dump() | changed), locks)
            self.assertIn('target_changed', mismatch['blockers'])
            self.assertFalse(mismatch['planar_compiled'])

    def test_fleet_has_distinct_costmap_layers_and_blocks_endpoint_collision(self):
        plan = site_fleet_plan(self.base, precision=True)
        draft = self.draft(mode='fleet', fleet_plan=plan)
        row = self.check(draft)
        self.assertTrue(row['fixed_verified'])
        self.assertIn('fleet_dispatch', row['differences'])
        self.assertEqual(len(row['navigation']), 2)
        for p in row['navigation']:
            key = 'local_costmap/local_costmap.plugins'
            self.assertIn('vehicle_layer', p['changes'][key]['formal'])
            self.assertNotIn('vehicle_layer', p['changes'][key]['planar'])
        jobs = [list(job) for job in plan.jobs]
        jobs[1][3:6] = jobs[0][3:6]
        conflict = self.check(self.draft(mode='fleet', fleet_plan=dict(plan.model_dump(), jobs=jobs)))
        self.assertFalse(conflict['planar_compiled'] or conflict['formal_projected'])
        self.assertIn('unsafe parking', conflict['blockers']['formal_projection'])
        for change in (dict(auto=True, zones=[dict(kind='junction')]), dict(missing_goals=[1]), dict(supply=True)):
            bad = self.check(self.draft(mode='fleet', fleet_plan=plan.model_dump() | change))
            self.assertIn('input', bad['blockers'])

    def test_auto_channel_is_a_distinct_rehearsal_and_not_a_run_veto(self):
        from studio.site_fleet import example
        draft = example(self.store, 'crossing', precision=False)
        ordinary = self.check(draft)
        draft.fleet_plan.auto = True
        row = self.check(draft)
        self.assertTrue(row['fixed_verified'], row['blockers'])
        self.assertNotEqual(row['planar_key'], ordinary['planar_key'])
        self.assertEqual(row['targets'], ordinary['targets'])
        self.assertFalse(row['auto_channel']['formal_acceptance'])
        self.assertEqual(row['auto_channel']['intent_conflicts'], [['robot01', 'robot02']])
        self.assertEqual(row['formal_auto_zones']['grid_sha256'], row['grid_sha256'])
        self.assertEqual(row['formal_schedule']['robot02'], ['robot01'])
        self.assertEqual(row['reservations']['robot02']['after'], [])
        self.assertEqual(set(row['execution_blockers']), {'auto_channel', 'fleet_scans'})
        self.assertFalse(row['formal_run_blockers'])
        self.assertIn('auto_channel', row['differences'])
        self.assertEqual([len(p['changes']) for p in row['navigation']], [32, 32])
        draft.fleet_plan.precision_stop = True
        self.assertEqual(set(execution_blockers(draft, for_acceptance=False)), {'fleet_precision'})

    def test_auto_channel_cannot_claim_formal_acceptance_even_with_a_recomputed_key(self):
        draft = self.draft(mode='fleet', fleet_plan=site_fleet_plan(self.base))
        draft.fleet_plan.auto = True
        compile_project = audit.compile_project
        def forged(*args):
            view, packet, model = compile_project(*args)
            packet['auto_channel']['formal_acceptance'] = True
            view['key'] = audit.project_key(packet)
            return view, packet, model

        with patch.object(audit, 'compile_project', forged):
            row = self.check(draft)
        self.assertFalse(row['fixed_verified'] or row['planar_compiled'])
        self.assertIn('自动通道', row['blockers']['planar'])

    def test_package_domain_and_one_shot_ownership_cannot_be_bypassed(self):
        row = self.check(self.base)
        packages = row['navigation'][0]['required_packages']
        info = dict(online=True, reason='offline', packages=packages, ros_domain_id=98)
        with patch.dict(os.environ, ROS_DOMAIN_ID='98'):
            for case in (dict(online=False), dict(ros_domain_id=87), dict(packages=[])):
                with self.assertRaises(ValueError):
                    check_navigation(dict(packages=packages), info | case)
        timeline = Mock()
        bridge = SimpleNamespace(token='fresh', panel=SimpleNamespace(_run=None), pending='', timeline=timeline)
        with self.assertRaisesRegex(ValueError, '刷新'):
            KitBridge.command(bridge, 'play', 'case', 'stale')
        with self.assertRaisesRegex(ValueError, '其他任务'):
            KitBridge.command(bridge, 'play', 'case', 'fresh')
        with self.assertRaisesRegex(ValueError, '刷新'):
            KitBridge.command(bridge, 'play', 'case', 'fresh')
        timeline.play.assert_not_called()

    def test_supply_dispatch_requires_receipts_and_measured_clearance(self):
        # Synthetic timestamps and SITE centres exercise the actual formal
        # verifier. No acknowledgements are sent or stored.
        a, b = supply.A, supply.B
        model = MODELS['differential']
        def stop(x):
            return dict(goal_center_map=[x, 6., 0.], comparison=dict(target=dict(id=str(x))))

        settings = {
            a: dict(clearance_m=dict(vehicle=.05), start_center_map=[7., 7.15, 0.],
                    fleet=dict(supply=True, patrol=[stop(10)])),
            b: dict(fleet=dict(supply=True, patrol=[stop(x) for x in (3, 5, 7, 9)])),
        }
        def box(x):
            return model.envelope_pose(model.base(Pose(x, 6., 0.)))

        frames = dict(first=0, dispatch=[11, 21, 41, 71], arrival=[19, 29, 49, 79],
                      resume=81, parked=box(9))
        events = [dict(action=s['action'], source=s['source'], stamp_ns=i*10)
                  for i, s in enumerate(audit.SUPPLY['steps'], 1)]
        models = {a: model, b: model}
        supply.verify(events, frames, settings, models)
        for change in (dict(dispatch=[11, 21, 40, 71]), dict(arrival=[19, 31, 49, 79]),
                       dict(resume=79), dict(parked=box(7)), dict(alternate=True)):
            with self.assertRaises(ValueError):
                supply.verify(events, frames | change, settings, models)
        for invalid in (events[:-1], events[:-1] + [dict(events[-1], source='operator')]):
            with self.assertRaises(ValueError):
                supply.verify(invalid, frames, settings, models)
        self.assertFalse(audit.SUPPLY['authorized'])

    def test_report_is_not_launch_permission(self):
        folder = self.home / 'report'
        self.assertEqual(audit.main(['--out', str(folder), '--require-ready']), 2)
        report = course.read_json(folder / 'report.json')
        self.assertFalse(report['runnable'] or report['authorized'] or report['machine_docking_verified'])
        with (folder / 'targets.csv').open() as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(len(rows), 24)
        self.assertEqual(sum(r['footprint_ok'] == 'False' for r in rows), 4)
        self.assertTrue(all(r['runnable'] == 'False' for r in rows))

    def test_compact_preserves_keys_and_fields_without_repeating_targets(self):
        folder = self.home / 'compact'
        args = ['--out', str(folder), '--require-ready', '--compact']
        self.assertEqual(audit.main(args), 2)
        self.assertFalse((folder / 'report.json').exists())
        for name in ('parity.csv', 'targets.csv', 'nav2.csv'):
            self.assertNotIn(b'\r', (folder / name).read_bytes())
        summary = course.read_json(folder / 'summary.json')
        self.assertNotIn('cases', summary)
        self.assertEqual(summary['counts']['target_rows'], 24)
        with (folder / 'parity.csv').open() as f:
            cases = {row['case']: row for row in csv.DictReader(f)}
        self.assertEqual(cases['fleet']['fields'], '32|32')
        for label, reason in [('fleet', 'fleet_scans'), ('site-point', 'arrival_limits')]:
            self.assertEqual(cases[label]['execution_blockers'], reason)
            self.assertEqual(cases[label]['formal_run_blockers'], '')
            self.assertEqual(cases[label]['formal_acceptance'], 'False')
            self.assertIn(reason, summary['acceptance_only'])
        self.assertEqual(cases['site-point']['planar_key'], self.check(self.base)['planar_key'])
        self.assertIn('route_entry', cases['tour-six']['execution_blockers'])
        with (folder / 'nav2.csv').open() as f:
            self.assertEqual(sum(r['reason'] == 'fleet_scans' for r in csv.DictReader(f)), 64)
        with patch('sys.stderr'), self.assertRaises(SystemExit):
            audit.main(args)


class FormalSitePreflight(TestCase):
    """Exercise both Studio checks, substituting only the USD-backed RUN verifier."""
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.parent = Path(tmp.name)
        self.store = Projects(self.parent, self.parent / 'runs', [SITE])
        self.draft = self.store.template(next(iter(self.store.sources)))['draft']
        self.root = self.parent / 'run'
        self.root.mkdir()
        (self.root / 'manifest.json').write_text('{}')
        _, self.case = next(audit._single(self.store, self.draft, self.parent))
        self.write_inputs(self.root, self.case)
        self.inputs = {self.root: self.case}
        self.enterContext(patch('studio.preflight.verify_run', side_effect=lambda p, **kw: self.inputs[p]))
        self.enterContext(patch('subprocess.Popen', side_effect=AssertionError('no workers')))

    def write_inputs(self, folder, case):
        case.settings.update(arrival_criterion=course.ARRIVAL_CRITERION,
                             travel_policy=nav.travel_policy(case.model, case.settings))
        (folder / course.PARAMS_NAME).write_text(nav.parameter_yaml(nav.nav_parameters(case)))
        tree = SITE.parent / 'nav2' / course.navigation_tree(case.settings)
        (folder / course.TREE_NAME).write_bytes(tree.read_bytes())

    def inspect(self, *, play=False):
        return inspect_run(self.parent, self.root.name, attached=play)

    def metadata(self, **changes):
        course.write_json(self.root / 'studio.json', dict(draft=self.draft.model_dump() | changes))

    def test_independent_formal_run_needs_no_draft_but_keeps_safety_checks(self):
        for play in (False, True):
            self.assertEqual(self.inspect(play=play)['count'], 1)
        with patch.dict(self.case.settings['clearance_m'], static=.099), self.assertRaisesRegex(ValueError, '100 mm'):
            self.inspect(play=True)
        with patch.dict(self.case.settings, comparison=dict(variant='studio')), self.assertRaisesRegex(ValueError, 'studio.json'):
            self.inspect()
        course.write_json(self.root / 'studio.json', {})
        with self.assertRaisesRegex(ValueError, '快照无效'):
            self.inspect()

    def test_direct_allowed_but_recheck_intent_and_current_yaml_on_play(self):
        self.metadata(precision_stop=False)
        self.assertIn('arrival_limits', self.inspect()['acceptance_blockers'])
        self.assertEqual(self.inspect()['count'], 1)
        self.assertEqual(self.inspect(play=True)['count'], 1)
        (self.root / course.TREE_NAME).write_text('<root/>')
        with self.assertRaisesRegex(ValueError, '行为树'):
            self.inspect(play=True)
        self.write_inputs(self.root, self.case)
        self.metadata(precision_stop=True)
        for play in (False, True):
            with self.assertRaisesRegex(ValueError, '追加二维精停'):
                self.inspect(play=play)
        self.metadata()
        params = self.root / course.PARAMS_NAME
        params.write_text(params.read_text().replace('footprint_padding: 0.1', 'footprint_padding: 0.01'))
        with self.assertRaisesRegex(ValueError, '冻结 Nav2'):
            self.inspect(play=True)
        del self.case.settings['arrival_criterion']
        with self.assertRaisesRegex(ValueError, '验收标准'):
            self.inspect()

    def test_target_intent_and_preflight_only_options_cannot_disappear(self):
        for change, reason in [
                (dict(source='unregistered'), '来源'),
                (dict(missing_goal=True), '未放置'),
                (dict(goal=[5., 6., .001]), '固定终点'), (dict(controller='mppi'), '控制器'),
                (dict(drive_rise_ms=10), 'drive_rise_ms'), (dict(controller='graceful'), 'Graceful'),
                (dict(link_grid_goal=True), 'link_grid_goal'), (dict(static_clearance_m=.099), '100 mm'),
                (dict(keepouts=[[2., 1., 3., 2.]]), '禁行区'), (dict(nav_tuning=dict(goal_xy_m=.003)), '导航参数')]:
            self.metadata(**change)
            with self.subTest(change=change), self.assertRaisesRegex(ValueError, reason):
                self.inspect(play=True)
        self.metadata()
        self.case.settings['comparison'] = dict(entry_distance_m=.2)
        with self.assertRaisesRegex(ValueError, '切入退站'):
            self.inspect()

    def test_freeze_shared_generator_rejects_reduced_clearance_and_planar_flags(self):
        settings = self.case.settings
        for override, reason in [
                (dict(clearance_m=dict(static=.099, vehicle=.05)), '100 mm'),
                (dict(precision_stop=True), '精停'), (dict(fleet=dict(precision_stop=True)), '精停'),
                (dict(auto_channel=dict(formal_acceptance=False)), '自动通道'),
                (dict(comparison=dict(precision_stop=True)), '精停'),
                (dict(entry_mm=200), '退站'), (dict(arrival_profile=nav.POINT_ARRIVAL), '0.01 mm'),
                (dict(navigation=dict(controller='graceful')), '重采样')]:
            with self.subTest(reason=reason), patch.dict(settings, override), self.assertRaisesRegex(ValueError, reason):
                course.formal_parameters(self.case)
        with patch.dict(self.case.assets, {'site_yaml': self.case.assets['map_yaml'],
                                          'map_yaml': Path('restricted.yaml')}, clear=True), \
                patch.dict(settings['clearance_m'], static=.099), self.assertRaisesRegex(ValueError, '100 mm'):
            course.formal_parameters(self.case)
        target = self.parent / 'denied'
        with patch.dict(self.case.assets, {k:v for k,v in self.case.assets.items() if k != 'usd'}, clear=True), \
                self.assertRaisesRegex(ValueError, '现场 USD'):
            course.freeze(self.case, target)
        self.assertFalse(target.exists())

    def test_mission_checks_outer_intent_and_later_goals(self):
        (self.root / 'manifest.json').unlink()
        self.enterContext(patch('studio.bridge.first_case', return_value=self.case))
        stops = [dict(id=k, goal_center_map=[x, 6., 0.], gap_mm=120) for k, x in [('A', 5.), ('B', 9.)]]
        draft = dict(single_goal=False, stops=stops, route=dict(ids=['A','B']))
        jobs = [dict(goal_center_map=s['goal_center_map'], comparison=dict(target=s)) for s in stops]
        mission = dict(robots=dict(robot01=self.case.settings), tasks=jobs)
        course.write_json(self.root / 'mission.json', mission)
        leg = self.root / 'leg0001'
        leg.mkdir()
        self.inputs[leg] = self.case
        self.write_inputs(leg, self.case)
        self.metadata(**draft, precision_stop=True)
        for play in (False, True):
            with self.assertRaisesRegex(ValueError, '逐站切入和退站'):
                self.inspect(play=play)
        self.metadata(**draft)
        self.assertEqual(self.inspect()['count'], 1)
        jobs[1]['goal_center_map'] = [9., 6., .1]
        course.write_json(self.root / 'mission.json', mission)
        with self.assertRaisesRegex(ValueError, '站序'):
            self.inspect(play=True)

    def test_batch_and_matrix_do_not_silently_drop_requested_motion(self):
        (self.root / 'manifest.json').unlink()
        course.write_json(self.root / 'batch.json', [dict(run='r00001')])
        self.enterContext(patch('vehicle_core.batch.roster', return_value=[dict(run='r00001')]))
        member = self.root / 'r00001'
        member.mkdir()
        self.inputs[member] = self.case
        stop = dict(id='A1', goal_center_map=list(self.draft.goal), gap_mm=150)
        self.metadata(stops=[stop], single_goal=False, entry_mm=200)
        with self.assertRaisesRegex(ValueError, '必须退站'):
            self.inspect()
        course.write_json(self.root / 'studio.json',
                          dict(drafts=[self.draft.model_dump(), dict(self.draft.model_dump(), precision_stop=True)]))
        with self.assertRaisesRegex(ValueError, 'V002.*追加二维精停'):
            self.inspect(play=True)
        # Standalone formal docking matrices explicitly request insertion AND exit.
        draft = self.draft.model_copy(update=dict(single_goal=False, entry_mm=200))
        draft = Draft.model_validate(dict(draft.model_dump(), stops=[stop]))
        course.write_json(self.root / 'studio.json', dict(drafts=[draft.model_dump()]))
        _, docking = next(audit._single(self.store, draft, self.parent))
        docking.settings['comparison']['variant'] = 'V001'
        docking.settings['nav_tuning'] = draft.nav_tuning
        self.inputs[member] = docking
        self.write_inputs(member, docking)
        self.assertEqual(self.inspect()['profiles'][0]['requested_mm'], 200)
        docking.settings['comparison']['entry_distance_m'] = .1
        with self.assertRaisesRegex(ValueError, '切入退站'):
            self.inspect(play=True)

    def test_fleet_precision_is_per_plan_and_never_inherited_from_single(self):
        plan = site_fleet_plan(self.draft)
        draft = self.draft.model_copy(update=dict(mode='fleet', fleet_plan=plan, precision_stop=True))
        self.assertEqual(set(execution_blockers(draft)), {'fleet_scans'})
        self.assertFalse(execution_blockers(draft, for_acceptance=False))
        (self.root / 'manifest.json').unlink()
        course.write_json(self.root / 'fleet.json', {})
        self.enterContext(patch('studio.bridge.first_case', return_value=self.case))
        self.enterContext(patch('vehicle_core.fleet.members', return_value=['robot01','robot02']))
        for automatic in (False, True):
            plan.auto = automatic
            self.metadata(mode='fleet', fleet_plan=plan.model_dump(), precision_stop=True)
            projection = {}
            for name, case in audit._fleet(self.store, draft, self.parent, projection):
                folder = self.root / name
                folder.mkdir(exist_ok=True)
                self.inputs[folder] = case
                self.write_inputs(folder, case)
            if automatic:
                with self.assertRaisesRegex(ValueError, 'traffic.json'):
                    self.inspect()
                analysis = dict(zones=self.inputs[self.root/'robot01'].settings['fleet']['zones'],
                                grid_sha256=projection['formal_auto_zones']['grid_sha256'])
                course.write_json(self.root / 'traffic.json', analysis)
            for play in (False, True):
                report = self.inspect(play=play)
                self.assertEqual(report['count'], 2)
                self.assertFalse(report['formal_acceptance'])
                self.assertIn('fleet_scans', report['acceptance_blockers'])
                self.assertEqual('auto_channel' in report['acceptance_blockers'], automatic)
        course.write_json(self.root / 'traffic.json', dict(analysis, grid_sha256='wrong'))
        with self.assertRaisesRegex(ValueError, '规划地图'):
            self.inspect(play=True)
        self.metadata(mode='fleet', fleet_plan=dict(plan.model_dump(), precision_stop=True))
        with self.assertRaisesRegex(ValueError, '全队追加精停'):
            self.inspect(play=True)
