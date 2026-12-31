"""Site-only input checks. No worker, live station, simulator, or asset fixture."""
import csv
import json
import math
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
        self.base = self.store.template(next(iter(self.store.sources)))['draft'].model_copy(update={'platform_continuous': False})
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

    def test_site_floor_at_planar_compile_including_masked_map_and_fleet(self):
        for options in ({}, dict(keepouts=[[2., 1., 3., 2.]]),
                        dict(mode='fleet', fleet_plan=site_fleet_plan(self.base))):
            with self.subTest(mode=list(options)):
                with self.assertRaisesRegex(ValueError, '100 mm'):
                    audit.compile_project(self.store, self.draft(static_clearance_m=.099999, **options))
                for margin in (.100, .110):
                    row = self.check(self.draft(static_clearance_m=margin, **options))
                    self.assertTrue(row['fixed_verified'], row['blockers'])
                    for p in row['navigation']:
                        for side in ('planar', 'formal'):
                            self.assertEqual({c['footprint_padding'] for c in p[side]['costmaps'].values()},
                                             {margin})

    def test_rehashed_packet_cannot_drop_precision_or_gates(self):
        draft = self.draft(precision_stop=True, single_goal=False, route=dict(ids=['A', 'B']),
                           stops=[dict(id=k, goal_center_map=[x, 6., 0.], gap_mm=120)
                                  for k, x in [('A', 5.), ('B', 9.)]])
        compile_project = audit.compile_project
        for swap in (dict(precision_stop=False), dict(entries=[]), dict(continuous=False),
                     dict(arrival_profile=nav.POINT_ARRIVAL)):
            def forged(*args):
                view, data, model = compile_project(*args)
                data.update(swap)
                view['key'] = audit.project_key(data)
                return view, data, model
            with self.subTest(swap=swap), patch.object(audit, 'compile_project', forged):
                row = self.check(draft)
                self.assertIn('planar', row['blockers'])
                self.assertFalse(row['planar_compiled'])

    def test_rehashed_motion_and_fleet_scan_contracts_are_independently_checked(self):
        compile_project = audit.compile_project
        stop = dict(id='A', goal_center_map=list(self.base.goal), gap_mm=120)
        for kind, draft in (
                ('gate', self.draft(stops=[stop], single_goal=False, entry_mm=200, precision_stop=True)),
                ('profile', self.draft(controller='graceful')),
                ('precision', self.draft(mode='fleet', fleet_plan=site_fleet_plan(self.base, precision=True))),
                ('scan', self.draft(mode='fleet', fleet_plan=site_fleet_plan(self.base)))):
            def forged(*args):
                view, data, model = compile_project(*args)
                if kind == 'gate':
                    data['entries'][0]['gate'][0] += .001
                elif kind == 'profile':
                    del data['settings']['planar_profile']
                elif kind == 'precision':
                    data['members'][1]['precision_stop'] = False
                else:
                    packet = data['members'][1]
                    packet['settings']['fleet'] = {}
                    member = course.Case(dict(packet['settings'], robot='robot02'), {},
                                         self.store.grid(draft.source, image=False)[0],
                                         audit.load_model(packet['vehicle']))
                    packet['navigation_identity'] = nav.navigation_identity(
                        member.model, nav.nav_parameters(member), member.robot)
                view['key'] = audit.project_key(data)
                return view, data, model
            with self.subTest(kind=kind), patch.object(audit, 'compile_project', forged):
                row = self.check(draft)
                if kind == 'scan':
                    self.assertIn('合并扫描', row['blockers'].get('navigation_robot02', ''))
                    self.assertEqual([p['robot'] for p in row['navigation']], ['robot01'])
                else:
                    self.assertIn('planar', row['blockers'])
                    self.assertFalse(row['planar_compiled'])

    def test_native_point_and_precision_compare_controller_and_arrival_separately(self):
        row = self.check(self.draft(precision_stop=False))
        self.assertTrue(row['fixed_verified'])
        self.assertIn('usd', row['blockers'])
        self.assertEqual(row['machine_roots'], 0)
        self.assertEqual(row['acceptance']['planar_mm_deg'], [1., 1.])
        self.assertEqual(row['acceptance']['formal_mm_deg'], [1., 1.])
        self.assertFalse(row['formal_run_blockers'])
        params, = row['navigation']
        self.assertFalse(params['changes'])
        self.assertEqual(params['planar']['yaml_sha256'], params['formal']['yaml_sha256'])
        self.assertEqual(params['planar']['tree_sha256'], params['formal']['tree_sha256'])
        for side in ('planar', 'formal'):
            self.assertEqual(len(params[side]['costmaps']), 2)
            for costmap in params[side]['costmaps'].values():
                self.assertEqual((costmap['resolution'], costmap['footprint_padding']), (.025, .1))
        fine = self.check(self.draft(precision_stop=True))
        self.assertEqual(fine['near_handoff_mm'], 200.)
        self.assertFalse(fine['formal_legs'][0]['direct'])
        self.assertNotIn('post_nav_motion', fine['differences'])
        self.assertNotIn('arrival_limits', fine['differences'])
        self.assertNotIn('post_nav_motion', row['differences'])

    def test_site_point_compilers_agree_on_motion_tree_and_final_pose(self):
        from studio.rehearsal import compile_project
        from evaluation.verify import arrival_limits
        for model in ('differential', 'mecanum', 'orthogonal_omni', 'dual_steer'):
            for controller in ('dwb', 'mppi', 'rpp'):
                if controller == 'rpp' and model != 'differential':
                    continue  # RPP has no lateral command
                for enabled in (False, True):
                    with self.subTest(model=model, controller=controller, precision=enabled):
                        draft = self.draft(model=model, controller=controller, planner='navfn',
                                           start=[3.,6.,0.], goal=[5.,6.,0.], nav_tuning={},
                                           precision_stop=enabled, platform_continuous=True)
                        _, packet, _ = compile_project(self.store, draft)
                        _, case = next(audit._single(self.store, draft, self.home))
                        params, left = audit._preview_parameters(case, packet)
                        report = audit._navigation(case, packet, params, left)
                        frozen = dict(case.settings, arrival_criterion=course.ARRIVAL_CRITERION)
                        self.assertEqual(frozen['goal_center_map'], packet['stops'][0][1])
                        self.assertEqual(frozen.get('precision_stop', False), enabled)
                        self.assertEqual(arrival_limits(frozen), nav.arrival_limits(packet.get('arrival_profile')))
                        self.assertFalse(report['changes'])
                        self.assertEqual(params['yaml_sha256'], report['formal']['yaml_sha256'])
                        self.assertEqual(packet['navigation_tree'], report['formal']['tree_sha256'])

    def test_lattice_identity_and_graceful_freeze_block(self):
        lattice = self.check(self.draft(planner='lattice'))
        params, = lattice['navigation']
        self.assertEqual(params['formal']['identity']['lattice'], params['planar']['identity']['lattice'])
        self.assertIn('nav2_smac_planner', params['required_packages'])
        graceful = self.check(self.draft(controller='graceful'))
        self.assertTrue(graceful['planar_compiled'])
        self.assertTrue(graceful['formal_projected'])
        self.assertNotIn('controller', graceful['blockers'])
        self.assertIn('robot01', graceful['planar_parameters'])
        self.assertEqual(graceful['navigation'][0]['tree'], 'graceful.xml')
        self.assertIn('mrp_resample_goal_bt_node', graceful['navigation'][0]['required_packages'])

    def test_graceful_needs_a_runtime_path_sample_before_follow(self):
        from tools.nav2_planar import sample_final_segment
        def pose(x):
            return SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=x, y=0.)))
        row = self.check(self.draft(controller='graceful'))
        radius = row['planar_parameters']['robot01']['goal_checker']['xy_goal_tolerance']
        from xml.etree import ElementTree as xml
        candidate = row['offline_candidates']['robot01']
        self.assertFalse(candidate['authorized'])
        self.assertEqual(candidate['plugin_lib_names'], ['mrp_resample_goal_bt_node'])
        tree = xml.fromstring(candidate['tree'])
        plan, sample = tree.find('.//RateController/Sequence')
        self.assertEqual(sample.tag, 'MrpResampleGoal')
        self.assertEqual(plan.get('path'), sample.get('input'))
        self.assertEqual(sample.get('path'), tree.find('.//FollowPath').get('path'))
        self.assertEqual(float(sample.get('radius')), radius)
        for invalid in (0., -1., math.nan, math.inf):
            with self.assertRaises(ValueError):
                audit.graceful_tree_candidate(dict(xy_goal_tolerance=invalid))
        endpoint = pose(1.)
        path = [pose(0.), pose(1. - .2 * radius), endpoint]
        self.assertTrue(sample_final_segment(path, radius))
        self.assertIs(path[-1], endpoint)
        self.assertAlmostEqual(path[1].pose.position.x, 1. - 1.2 * radius)
        self.assertFalse(sample_final_segment(path, radius))
        self.assertIn('MrpResampleGoal', course.formal_tree(dict(navigation=dict(controller='graceful'), nav_tuning={'goal_xy_m': .001})))

    def test_nmpc_handoff_is_not_a_formal_direct_goal_tolerance(self):
        for planner in ('navfn', 'lattice', 'smac'):
            draft = self.draft(model='dual_steer', planner=planner, controller='nmpc',
                               single_goal=False, precision_stop=True, nav_tuning=dict(travel_mode=0.),
                               stops=[dict(id='A1', goal_center_map=[5., 6., 0.], gap_mm=150)])
            row = self.check(draft)
            self.assertFalse(row['execution_blockers'])
            params, = row['navigation']
            self.assertFalse(params['changes'])
            self.assertEqual(params['formal']['goal_checker']['xy_goal_tolerance'], nav.HANDOFF_XY_M)
            self.assertEqual(row['acceptance'], dict(formal_hold_s=.5, formal_mm_deg=[.01, .01],
                                                     planar_mm_deg=[.01, .01]))
            self.assertEqual(params['formal']['goal_checker']['yaw_goal_tolerance'], nav.HANDOFF_YAW_RAD)
            self.assertIn('nav2_mppi_controller', params['required_packages'])

    def test_fleet_scan_explanation_is_limited_to_the_actual_layer_values(self):
        draft = self.draft(mode='fleet', fleet_plan=site_fleet_plan(self.base))
        row = self.check(draft)
        self.assertFalse(row['execution_blockers'])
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
            self.assertIn('unexplained_' + p['robot'], changed['blockers'])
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
        self.assertNotIn('post_nav_motion', row['differences'])
        self.assertEqual([bool(v['gate']) for v in row['planar_legs']], [True, True, False]*2)
        self.assertEqual([bool(v['gate']) for v in row['formal_legs']], [True, True, False]*2)
        self.assertFalse(any(v['direct'] for v in row['formal_legs']))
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
        self.assertFalse(row['execution_blockers'])
        self.assertFalse(row['formal_run_blockers'])
        self.assertIn('auto_channel', row['differences'])
        self.assertEqual([len(p['changes']) for p in row['navigation']], [32, 32])
        draft.fleet_plan.precision_stop = True
        self.assertFalse(execution_blockers(draft))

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
        for name in ('parity.csv', 'targets.csv', 'nav2.csv', 'contracts.csv'):
            self.assertNotIn(b'\r', (folder / name).read_bytes())
        summary = course.read_json(folder / 'summary.json')
        self.assertNotIn('cases', summary)
        self.assertEqual(summary['counts']['target_rows'], 24)
        self.assertFalse(summary['acceptance']['formal_heartbeat_250ms_verified'])
        with (folder / 'contracts.csv').open() as f:
            contracts = list(csv.DictReader(f))
        self.assertEqual(len(contracts), 6)  # P04 lacks a swept return path.
        self.assertEqual([r['robot'] for r in contracts if r['case'] == 'fleet'], ['robot01', 'robot02'])
        self.assertTrue(all(r[side+'_'+scope+'_padding_m'] == '0.1' for r in contracts
                            for side in ('planar', 'formal') for scope in ('local', 'global')))
        with (folder / 'parity.csv').open() as f:
            cases = {row['case']: row for row in csv.DictReader(f)}
        self.assertEqual(cases['fleet']['fields'], '32|32')
        for label in ('fleet', 'site-point'):
            self.assertEqual(cases[label]['execution_blockers'], '')
            self.assertEqual(cases[label]['formal_run_blockers'], '')
            self.assertEqual(cases[label]['formal_acceptance'], 'False')
        self.assertIn('fleet_scans', summary['evidence_notes'])
        self.assertEqual(cases['site-point']['planar_key'],
                         self.check(self.base.model_copy(update={'platform_continuous': True}))['planar_key'])
        self.assertNotIn('route_entry', cases['tour-six']['execution_blockers'])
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
        self.draft = self.store.template(next(iter(self.store.sources)))['draft'].model_copy(update={'platform_continuous': False})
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

    def test_heartbeat_and_simulation_clock_are_distinct_contracts(self):
        from studio.planar_evidence import navigation_stop
        from vehicle_core.protocol import Ownership
        self.assertEqual(audit.planar_field.HEARTBEAT_S, .250)
        trace = dict(columns=['seconds', 'x', 'y', 'yaw', 'v', 'vy', 'w'], at_success=True,
                     samples=[[t, 0., 0., 0., 0., 0., 0.] for t in (0., .25, .5)], elapsed_s=0., settle_s=0.)
        navigation_stop(trace)
        trace['samples'][1][0] += .000001
        with self.assertRaisesRegex(ValueError, '心跳'):
            navigation_stop(trace)
        def clock(stamp_ns, elapsed):
            owner = Ownership('test', self.case.model, feedback_timeout=course.feedback_timeout(self.case))
            owner.connected = True
            owner.check_clock(0, 0.)
            owner.check_clock(stamp_ns, elapsed)
            return owner.fault
        self.assertIsNone(clock(50_000_000, .250))
        self.assertIn('stalled', clock(50_000_000, .250001))
        self.assertIn('stalled', clock(0, .250001))
        self.assertIn('skipped', clock(50_000_001, .1))
        self.assertIn('stalled', clock(50_000_000, course.FEEDBACK_TIMEOUT + .000001))
        self.assertIn('heartbeat', self.inspect(play=True)['evidence_notes'])

    def test_site_feedback_lease_expires_before_queued_renewal(self):
        from vehicle_core.protocol import Ownership
        timeout = course.feedback_timeout(self.case)
        self.assertEqual(timeout, .25)
        owner = Ownership('test', self.case.model, feedback_timeout=timeout, low_rtf=True)
        owner.connected, owner.phase, owner.stamp = True, 'ready', 250_000_000
        owner.target(.25)
        self.assertIsNone(owner.fault)
        self.assertFalse(owner.receive(dict(seq=1, kind='heartbeat', ack_ns=owner.stamp), .250001, None))
        self.assertIn('acknowledgement lost', owner.fault)
        self.assertEqual(owner.ack, 0)

    def test_site_raw_heartbeat_includes_transition_and_rejects_missing_evidence(self):
        from vehicle_core.telemetry import diagnostics
        settings = dict(self.case.settings, site_yaml=str(self.case.assets['map_yaml']))
        settings.pop('map_yaml', None)
        settings.pop('map_pgm', None)
        self.assertEqual(course.feedback_timeout(settings), .25)
        samples = [dict(phase=phase, stamp_ns=i*10_000_000, wall_ns=1+i*250_000_000,
                        sweep_log=dict(static=None), source_ns=None, wire_ms=[])
                   for i, phase in enumerate(('ready', 'nav', 'nav_stop', 'settle'))]
        self.assertEqual(diagnostics(samples, settings, None)['frame_max_ms'], 250.)
        self.assertEqual(diagnostics(samples, settings, None)['site_heartbeat_max_ns'], 250_000_000)
        with self.assertRaisesRegex(ValueError, 'sweep'):
            diagnostics([dict(phase=s['phase'], wall_ns=s['wall_ns']) for s in samples], settings, None)
        for wall in (None, True, 0, 1, 250_000_002):
            with self.subTest(wall=wall), self.assertRaisesRegex(ValueError, 'heartbeat'):
                diagnostics([samples[0], dict(samples[1], wall_ns=wall), *samples[2:]], settings, None)
        with self.assertRaisesRegex(ValueError, 'heartbeat'):
            diagnostics([], settings, None)

    def test_site_patrol_rejects_ordinary_point_before_advancing(self):
        from vehicle_core.patrol import check_arrival
        case = self.case
        with patch.dict(case.settings, comparison=dict(target={})):
            for mm, deg in ((.0099, .0099), (.0101, 0.), (0., .0101)):
                pose = Pose(case.goal.x + mm/1000, case.goal.y, case.goal.yaw + math.radians(deg))
                world = case.map_from_world.inverse().compose(case.model.base(pose))
                if mm < .01 and deg < .01:
                    check_arrival(case, world, {})
                else:
                    with self.assertRaisesRegex(ValueError, 'patrol stop'):
                        check_arrival(case, world, {})

    def test_versioned_point_limits_do_not_change_precision_or_handoff(self):
        for name in ('differential', 'mecanum', 'orthogonal_omni', 'dual_steer'):
            options = nav.graceful_profile(MODELS[name])['nav_tuning']
            self.assertFalse({'goal_xy_m', 'goal_yaw_rad'}.intersection(options))
        self.assertEqual(nav.POINT_ARRIVAL, 'point-1mm-v2')
        self.assertEqual(nav.arrival_limits('point-1mm-v2'), (.001, math.radians(1.)))
        self.assertEqual(nav.arrival_limits('point-3mm-v1'), (.003, math.radians(3.)))
        self.assertEqual(nav.arrival_limits(), (.00001, math.radians(.01)))

    def test_platform_verdict_cannot_promote_ordinary_point_to_formal_acceptance(self):
        """Exercise current Studio verdict with a synthetic SITE trace and generated readback."""
        from studio.planar_evidence import project_verdict
        from tools.planar_field import MOTION_FIELDS
        from dataclasses import replace
        draft = self.draft.model_copy(update=dict(precision_stop=False))
        view, data, model = audit.compile_project(self.store, draft)
        packet = audit.project_leg(data, view['key'], 0)
        settings = dict(packet['settings'], robot=self.case.robot)
        params = nav.nav_parameters(replace(self.case, settings=settings, model=model))
        observed = {node + '.' + k: v for node, fields in nav.parameter_groups(params).items()
                    if packet.get('navigation_tree') or node not in ('bt_navigator', 'smoother_server', 'behavior_server')
                    for k, v in fields.items()}
        readback = dict(status='matched', checked=len(observed), generated_keys=list(observed), observed=observed)
        start = model.base(Pose(*packet['start']))
        target = Pose(*packet['target'])

        def verdict(mm=.0099, deg=.0099, gap=250., **changes):
            angle = math.radians(deg)
            end = model.base(Pose(target.x + mm/1000, target.y, target.yaw + angle))
            trace = dict(project_key=view['key'], navigation_identity=packet['navigation_identity'],
                         navigation_readback=readback, tuning=settings['nav_tuning'],
                         execution='navigate_to_pose', tree_sha256=packet['navigation_tree'],
                         checker=params['controller_server']['ros__parameters']['goal_checker'],
                         arrival_profile=nav.POINT_ARRIVAL, arrival_contract='independent-v1',
                         station=False, destination=packet['target'], static_clearance_m=.1,
                         motion={k: getattr(model, k) for k in MOTION_FIELDS},
                         longest_step=dict(gap_ms=gap), start_base=[start.x, start.y, start.yaw],
                         columns=['seconds', 'x', 'y', 'yaw', 'v', 'vy', 'w'], at_success=True,
                         samples=[[t, end.x, end.y, end.yaw, 0., 0., 0.] for t in (0., .25, .5)],
                         navigation_outcome=dict(center_error_m=mm/1000, yaw_error_rad=angle),
                         elapsed_s=0., settle_s=0.)
            row = dict(passed=True, failures=[], exit_code=0, plugins_matched=True)
            project_verdict(row, trace | changes, packet)
            return row

        good = verdict()
        self.assertTrue(good['platform_passed'])
        self.assertEqual(good['acceptance']['static_m'], course.SITE_MIN_STATIC_M)
        self.assertEqual(good['acceptance']['hold_s'], course.SETTLED_SECONDS)
        self.assertEqual(good['acceptance']['heartbeat_s'], .250)
        self.assertEqual((good['acceptance']['xy_m'], good['acceptance']['yaw_rad']),
                         audit.formal_limits(self.case.settings))
        for mm in (.0101, .99):
            self.assertTrue(verdict(mm=mm, deg=mm)['platform_passed'])
        for change in (dict(gap=250.001), dict(arrival_contract=None), dict(clearance_failure=True)):
            row = verdict(**change)
            self.assertTrue(row['task_passed'] and row['point_comparison_passed'])
            self.assertFalse(row['platform_passed'])
        with self.assertRaisesRegex(ValueError, '净距'):
            verdict(static_clearance_m=.099999)
        with self.assertRaisesRegex(ValueError, '读回'):
            verdict(navigation_readback={})
        self.assertFalse(self.inspect(play=True)['formal_acceptance'])

    def test_final_center_yaw_and_hold_use_both_actual_verifiers(self):
        from evaluation.verify import verify_stop
        from studio.planar_evidence import verify_arrival_samples
        self.assertEqual((course.SETTLED_SECONDS, audit.planar_field.PROJECT_HOLD_S), (.5, .5))
        limits = (.00001, math.radians(.01))
        self.assertEqual(audit.formal_limits(self.case.settings), nav.arrival_limits(nav.POINT_ARRIVAL))
        self.assertEqual(nav.arrival_limits(), limits)
        model = self.case.model
        target = self.case.goal
        settings = dict(self.case.settings, vehicle_model=model.snapshot())
        settings.pop('arrival_profile')  # Exercise the original direct 10 µm contract.
        # The measurement file is an independent USD check. Only exercise the
        # pose and stationary-window verifier with synthetic map-frame samples.
        settings.pop('measurement_range_m')
        def evidence(mm, deg, duration=.5, *, correct_after_nav=False):
            xy, yaw = mm / 1000, math.radians(deg)
            center = Pose(target.x + xy, target.y, target.yaw + yaw)
            base = model.base(center)
            pose = [base.x, base.y, base.yaw]
            packet = dict(target=settings['goal_center_map'], precision_stop=True)
            trace = dict(columns=['seconds', 'x', 'y', 'yaw', 'v', 'vy', 'w'], at_success=True,
                         samples=[[i / 60, *pose, 0., 0., 0.] for i in range(31)], elapsed_s=0., settle_s=0.,
                         precision=dict(start_base=pose, final_base=pose, passed=True, samples=[pose],
                                        center_error_m=xy, yaw_error_rad=yaw, hold_s=duration, elapsed_s=duration,
                                        hold_samples=[[i, *pose, 0., 0., 0.] for i in range(31)]))
            zero = [0., 0., 0.]
            rows = []
            for i, phase in enumerate(['nav_stop', 'fine'] + ['settle'] * 31 + ['done']):
                world = self.case.map_from_world.inverse().compose(base)
                rows.append(dict(seq=i+1, phase=phase, stamp_ns=round((i-2)*duration*1e9/30)+10**9,
                                 phase_stamp_ns=10**9, xyz=[world.x, world.y, settings['floor_z_m']],
                                 xyzw=[0., 0., math.sin(world.yaw/2), math.cos(world.yaw/2)],
                                 steer_rad_s=zero, wheel_rad_s=zero, drive_vxyw=zero, demand_vxyw=zero))
            if correct_after_nav:
                rows[0]['xyz'][0] += .003
            trial = dict(settle_phase_ns=10**9, settled_seq=33, events=[dict(seq=3), dict(seq=34)])
            return (lambda: verify_arrival_samples(trace, packet, model),
                    lambda: verify_stop(self.root, rows, settings, trial, model, {}, 0., False, '')[0])

        planar, formal = evidence(.00999, .00999)
        planar()
        self.assertTrue(formal())
        for offset in ((.01001, 0.), (0., -.01001), (3., 3.)):
            planar, formal = evidence(*offset)
            with self.assertRaisesRegex(ValueError, '超差'):
                planar()
            self.assertFalse(formal())
        for check in evidence(0., 0., .49999):
            with self.assertRaises(ValueError):
                check()
        self.assertFalse(evidence(0., 0., correct_after_nav=True)[1]())

    def test_direct_allowed_but_recheck_intent_and_current_yaml_on_play(self):
        self.metadata(precision_stop=False)
        self.assertFalse(self.inspect()['acceptance_blockers'])
        self.assertEqual(self.inspect()['count'], 1)
        self.assertEqual(self.inspect(play=True)['count'], 1)
        (self.root / course.TREE_NAME).write_text('<root/>')
        with self.assertRaisesRegex(ValueError, '行为树'):
            self.inspect(play=True)
        self.write_inputs(self.root, self.case)
        self.metadata(precision_stop=True)
        for play in (False, True):
            with self.assertRaisesRegex(ValueError, '导航参数|精停或普通点'):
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
                (dict(drive_rise_ms=10), 'drive_rise_ms'), (dict(controller='graceful'), '规划器或控制器'),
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
                (dict(entry_mm=200), '退站'), (dict(arrival_profile=nav.LEGACY_POINT), '普通点')]:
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

    def test_preview_only_fields_cannot_survive_as_inert_formal_settings(self):
        for change in (dict(arrival_profile='point-3mm-v1'), dict(planar_profile='graceful-v1'), dict(strict_handoff=True),
                       dict(comparison=dict(arrival_profile=nav.POINT_ARRIVAL)),
                       dict(fleet=dict(reservations={'robot01': {'after': []}}))):
            with self.subTest(change=change), patch.dict(self.case.settings, change), self.assertRaises(ValueError):
                course.formal_parameters(self.case)

    def test_nmpc_generated_handoff_cannot_replace_a_strict_request(self):
        draft = self.draft.model_copy(update=dict(model='dual_steer', controller='nmpc'))
        _, case = next(audit._single(self.store, draft, self.parent))
        for xy, yaw in ((.0011, nav.POINT_YAW_RAD), (nav.HANDOFF_XY_M, nav.HANDOFF_YAW_RAD)):
            with patch.dict(case.settings, nav_tuning=dict(goal_xy_m=xy, goal_yaw_rad=yaw)), \
                    self.assertRaisesRegex(ValueError, 'NMPC 正式直达'):
                course.formal_parameters(case)
        for defect in ('terminal_band', 'xy', 'yaw', 'controller'):
            params = course.formal_parameters(case)
            server = params['controller_server']['ros__parameters']
            if defect in ('terminal_band', 'xy'):
                server['FollowPath']['terminal_band'] = .0011
            if defect == 'xy':
                server['goal_checker']['xy_goal_tolerance'] = .0011
            if defect == 'yaw':
                server['goal_checker']['yaw_goal_tolerance'] = .02
            if defect == 'controller':
                server['FollowPath']['plugin'] = 'nav2_mppi_controller::MPPIController'
            with self.subTest(defect=defect), patch.object(nav, 'nav_parameters', return_value=params), \
                    self.assertRaisesRegex(ValueError, 'NMPC'):
                course.formal_parameters(case)

    def test_frozen_layer_and_padding_guard_even_when_yaml_generator_drifts(self):
        with patch.dict(self.case.settings, fleet={}):
            for scope in ('global_costmap', 'local_costmap'):
                for defect in ('padding', 'merged', 'topic', 'disabled', 'marking'):
                    params = nav.nav_parameters(self.case)
                    layer = params[scope][scope]['ros__parameters']
                    if defect == 'padding':
                        layer['footprint_padding'] = .099
                    elif defect == 'merged':
                        layer['plugins'].remove('vehicle_layer')
                    elif defect == 'topic':
                        layer['vehicle_layer']['scan']['topic'] = '/robot02/planning_scan'
                    elif defect == 'disabled':
                        layer['vehicle_layer']['enabled'] = False
                    else:
                        layer['obstacle_layer']['scan']['marking'] = False
                    with self.subTest(scope=scope, defect=defect), patch.object(nav, 'nav_parameters', return_value=params), \
                            self.assertRaises(ValueError):
                        course.formal_parameters(self.case)

    def test_fixed_fleet_cannot_lose_scans_or_add_async_destinations(self):
        plan = site_fleet_plan(self.draft)
        draft = self.draft.model_copy(update=dict(mode='fleet', fleet_plan=plan))
        (self.root / 'manifest.json').unlink()
        course.write_json(self.root / 'fleet.json', {})
        self.enterContext(patch('studio.bridge.first_case', return_value=self.case))
        self.enterContext(patch('vehicle_core.fleet.members', return_value=['robot01', 'robot02']))
        self.metadata(mode='fleet', fleet_plan=plan.model_dump())
        for name, case in audit._fleet(self.store, draft, self.parent, {}):
            folder = self.root / name
            folder.mkdir()
            self.inputs[folder] = case
            self.write_inputs(folder, case)
        self.assertEqual(self.inspect()['count'], 2)
        folder = self.root / 'robot02'
        case = self.inputs[folder]
        group = case.settings['fleet']
        for defect in ('merged', 'rounds', 'extra', 'priority', 'roster'):
            with self.subTest(defect=defect), patch.dict(case.settings), patch.dict(group):
                if defect == 'merged':
                    del case.settings['fleet']
                elif defect == 'rounds':
                    del group['patrol']
                elif defect == 'extra':
                    group['patrol'] = group['patrol'] + self.inputs[self.root / 'robot01'].settings['fleet']['patrol']
                elif defect == 'priority':
                    group['task'] = dict(group.get('task', {}), priority=plan.jobs[1][6] + 1)
                else:
                    group['roster'] = ['robot02']
                self.write_inputs(folder, case)
                for play in (False, True):
                    with self.assertRaisesRegex(ValueError, '车队'):
                        self.inspect(play=play)

    def test_fixed_fleet_top_level_jobs_also_bind_each_member(self):
        plan = site_fleet_plan(self.draft)
        plan.dispatch, plan.profiles = 'rounds', None
        draft = self.draft.model_copy(update=dict(mode='fleet', fleet_plan=plan))
        (self.root / 'manifest.json').unlink()
        course.write_json(self.root / 'fleet.json', {})
        self.enterContext(patch('studio.bridge.first_case', return_value=self.case))
        self.enterContext(patch('vehicle_core.fleet.members', return_value=['robot01', 'robot02']))
        for name, case in audit._fleet(self.store, draft, self.parent, {}):
            folder = self.root / name
            folder.mkdir()
            self.inputs[folder] = case
            self.write_inputs(folder, case)
        self.metadata(mode='fleet', fleet_plan=None)
        with self.assertRaisesRegex(ValueError, '缺少任务清单'):
            self.inspect()
        meta = course.read_json(self.root / 'studio.json')
        meta['jobs'] = [dict(start=j[:3], goal=j[3:6], priority=j[6]) for j in plan.jobs]
        course.write_json(self.root / 'studio.json', meta)
        self.assertEqual(self.inspect()['count'], 2)
        meta['jobs'][1]['goal'] = meta['jobs'][0]['goal']
        course.write_json(self.root / 'studio.json', meta)
        with self.assertRaisesRegex(ValueError, '车队固定终点'):
            self.inspect(play=True)

    def test_mission_checks_outer_intent_and_later_goals(self):
        (self.root / 'manifest.json').unlink()
        self.enterContext(patch('studio.bridge.first_case', return_value=self.case))
        stops = [dict(id=k, goal_center_map=[x, 6., 0.], gap_mm=120) for k, x in [('A', 5.), ('B', 9.)]]
        draft = dict(single_goal=False, stops=stops, route=dict(ids=['A','B']))
        jobs = [dict(id=s['id'], eligible=['robot01'], after=[stops[i-1]['id']] if i else [],
                     goal_center_map=s['goal_center_map'], comparison=dict(target=s)) for i, s in enumerate(stops)]
        mission = dict(robots=dict(robot01=self.case.settings), tasks=jobs)
        course.write_json(self.root / 'mission.json', mission)
        leg = self.root / 'leg0001'
        leg.mkdir()
        self.inputs[leg] = self.case
        self.write_inputs(leg, self.case)
        self.metadata(**draft, precision_stop=True)
        for play in (False, True):
            with self.assertRaisesRegex(ValueError, '切入退站'):
                self.inspect(play=play)
        self.metadata(**draft)
        self.case.settings.pop('arrival_profile')
        self.case.settings['nav_tuning'] = self.draft.navigation_options(resolution=self.case.grid.resolution)
        self.write_inputs(leg, self.case)
        self.assertEqual(self.inspect()['count'], 1)
        for change in (dict(after=[]), dict(id='A'), dict(eligible=['robot02'])):
            with patch.dict(jobs[1], change):
                course.write_json(self.root / 'mission.json', mission)
                with self.subTest(change=change), self.assertRaisesRegex(ValueError, '站序依赖'):
                    self.inspect(play=True)
        with patch.dict(jobs[1]['comparison'], adaptive_entry=True, entry_distance_m=.2):
            course.write_json(self.root / 'mission.json', mission)
            with self.assertRaisesRegex(ValueError, '增加切入退站'):
                self.inspect(play=True)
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
        with self.assertRaisesRegex(ValueError, '切入退站'):
            self.inspect()
        course.write_json(self.root / 'studio.json',
                          dict(drafts=[self.draft.model_dump(), dict(self.draft.model_dump(), precision_stop=True)]))
        with self.assertRaisesRegex(ValueError, '选型变体'):
            self.inspect(play=True)
        # Standalone formal docking matrices explicitly request insertion AND exit.
        draft = self.draft.model_copy(update=dict(single_goal=False, entry_mm=200))
        draft = Draft.model_validate(dict(draft.model_dump(), stops=[stop]))
        course.write_json(self.root / 'studio.json', dict(drafts=[draft.model_dump()]))
        _, docking = next(audit._single(self.store, draft, self.parent))
        docking.settings['comparison']['variant'] = 'V001'
        docking.settings['nav_tuning'] = draft.nav_tuning
        docking.settings.pop('precision_stop')
        self.inputs[member] = docking
        self.write_inputs(member, docking)
        with self.assertRaisesRegex(ValueError, '进退方案'):
            self.inspect(play=True)
        docking.settings['comparison']['entry_options'] = audit.gate_options(docking)
        self.assertEqual(self.inspect()['profiles'][0]['requested_mm'], 200)
        docking.settings['comparison']['entry_distance_m'] = .1
        with self.assertRaisesRegex(ValueError, '切入退站'):
            self.inspect(play=True)

    def test_fleet_precision_is_per_plan_and_never_inherited_from_single(self):
        plan = site_fleet_plan(self.draft)
        draft = self.draft.model_copy(update=dict(mode='fleet', fleet_plan=plan, precision_stop=True))
        self.assertFalse(execution_blockers(draft))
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
                self.assertIn('fleet_scans', report['evidence_notes'])
                self.assertEqual('auto_channel' in report['evidence_notes'], automatic)
        course.write_json(self.root / 'traffic.json', dict(analysis, grid_sha256='wrong'))
        with self.assertRaisesRegex(ValueError, '规划地图'):
            self.inspect(play=True)
        self.metadata(mode='fleet', fleet_plan=dict(plan.model_dump(), precision_stop=True))
        with self.assertRaisesRegex(ValueError, '规划地图|精停或普通点|导航参数'):
            self.inspect(play=True)
