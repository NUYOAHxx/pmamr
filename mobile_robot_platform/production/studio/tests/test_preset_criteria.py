"""fab_map_true 预设审计。无需 ROS、项目库或原始 site29 目录。"""
import csv
import json
from collections import Counter
from math import radians
from unittest import TestCase

from ros2_ws.src.mrp_bringup.mrp_bringup.nav_audit import targets
from studio import preset_criteria as report
from tools import planar_handoff
from tools.planar_matrix import settled_failures
from vehicle_core import nav_config as nav
from vehicle_core.model import MODELS


class PresetCriteria(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.site, cls.grid = report.site_inputs()
        rows, cls.evidence = report.build()
        cls.rows = {(r['model'], r['planner'], r['controller']): r for r in rows}
        cls.diff = MODELS['differential']

    def test_catalogs_and_export_are_distinct(self):
        counts = self.evidence['counts']
        self.assertEqual(counts['studio'], dict(differential=16, mecanum=10, orthogonal_omni=10, dual_steer=13))
        self.assertEqual(counts['base'], dict(differential=10, mecanum=6, orthogonal_omni=6, dual_steer=2))
        self.assertEqual(counts['standalone_yaml'], dict(counts['studio'], differential=9, mecanum=6,
                                                       orthogonal_omni=6, dual_steer=9, carter=9))
        self.assertEqual(len(self.rows), 49)
        self.assertEqual(sum(bool(r['standalone_yaml']) for r in self.rows.values()), 30)
        for model in MODELS:
            rows = [r for r in self.rows.values() if r['model'] == model]
            for kind in ('base', 'station', 'point'):
                self.assertEqual(sum(r[kind+'_default'] for r in rows), 1)
        self.assertFalse(self.rows['dual_steer', 'navfn', 'nmpc']['base_present'])
        self.assertIsNone(self.rows['dual_steer', 'navfn', 'nmpc']['base_terminal'])
        self.assertEqual(self.rows['dual_steer', 'navfn', 'nmpc']['bare_terminal'], 'NMPC')
        with self.assertRaises(ValueError):
            report.presets([dict(planner='smac', controller='dwb')]*2)

    def test_yaml_grep_counts_and_owners(self):
        terms = self.evidence['yaml_tolerances']
        self.assertEqual(self.evidence['counts']['yaml_tolerances'], {
            'goal_checker.xy_goal_tolerance':39, 'goal_checker.yaw_goal_tolerance':39,
            'FollowPath.xy_goal_tolerance':15})
        self.assertEqual(Counter(t['parameter'] for t in terms),
                         {'xy_goal_tolerance':54, 'yaw_goal_tolerance':39})
        self.assertEqual(len({(t['file'],t['line']) for t in terms}), 93)
        self.assertEqual(Counter(t['model'] for t in terms if t['owner'] == 'FollowPath'),
                         dict.fromkeys([*MODELS, 'carter'], 3))
        for term in terms:
            key = term['parameter']
            path = report.ROOT/term['file']
            self.assertEqual(path.read_text().splitlines()[term['line']-1].strip(), key+': '+term['literal'])
            self.assertEqual(float(term['literal']), nav.GOAL_XY_M if key == 'xy_goal_tolerance' else nav.GOAL_YAW_RAD)
            if term['owner'] == 'FollowPath':
                self.assertTrue(path.name.endswith('_dwb.yaml'))
                self.assertEqual(term['plugin'], 'dwb_core::DWBLocalPlanner')
                self.assertEqual(key,'xy_goal_tolerance')
            else:
                self.assertEqual(term['plugin'], 'nav2_controller::StoppedGoalChecker')
        with (report.OUTPUT/'presets-yaml-tolerances.csv').open(encoding='utf-8', newline='') as stream:
            self.assertEqual(list(csv.DictReader(stream)), [dict(t, line=str(t['line'])) for t in terms])

    def test_plugins_and_axis_critic_are_separate(self):
        for mode in ('station', 'point'):
            self.assertEqual(Counter(r[mode+'_terminal'] for r in self.rows.values()), ({'NMPC':3, '关闭':46} if mode == 'station' else
                             {'NMPC':8, '关闭':24, '三轴P':10, '纵向非线性':7}))
            self.assertEqual(sum(bool(r[mode+'_axis_critic']) for r in self.rows.values()), 21)
        for (model, planner, controller), row in self.rows.items():
            self.assertEqual(row['station_checker_plugin'], 'nav2_controller::StoppedGoalChecker')
            self.assertFalse(row['station_stateful'])
            self.assertEqual(row['station_follow_owner'], 'MRP' if controller == 'nmpc' else 'Nav2')
            self.assertFalse(row['station_three_axis'])
            self.assertIsNone(row['station_follow_yaw_rad'])
            if controller == 'dwb':
                self.assertEqual(row['station_follow_xy_m'], row['station_checker_xy_m'])
            if controller == 'nmpc':
                self.assertEqual(row['station_follow_plugin'], report.NMPC)
                self.assertEqual(row['station_cruise_plugin'], 'nav2_mppi_controller::MPPIController')
                self.assertEqual((row['station_terminal_range_m'], row['station_terminal_fine_switch_m'],
                                  row['station_terminal_band_m']), (.2, .25, .003))
                self.assertFalse(row['reset_near_eligible'])
            else:
                self.assertIsNone(row['station_terminal_fine_switch_m'])
            if planner == 'smac':
                hybrid = model == 'differential' or controller == 'graceful'
                self.assertEqual(row['station_planner_plugin'],
                                 'nav2_smac_planner::SmacPlanner' + ('Hybrid' if hybrid else '2D'))
        for model in ('mecanum', 'orthogonal_omni'):
            row = self.rows[model, 'lattice', 'mppi']
            self.assertEqual((row['base_terminal'], row['base_damping'], row['base_follow_plugin']),
                             ('三轴P', 0., report.OMNI))
            self.assertEqual(row['point_follow_plugin'], report.OMNI)
            self.assertEqual(row['station_axis_critic'], 'MrpAxisCritic')

    def test_nav2_and_platform_main_columns_do_not_count_fallback(self):
        for mode, official, custom in [('station', 46, 3), ('point', 24, 25), ('base', 21, 3)]:
            main = mode+'_nav2_main_plugin'
            platform = mode+'_platform_main_plugin'
            self.assertEqual(sum(bool(r[main]) for r in self.rows.values()), official)
            self.assertEqual(sum(bool(r[platform]) for r in self.rows.values()), custom)
            for row in self.rows.values():
                self.assertFalse(row[main] and row[platform])
                self.assertEqual(row[main] or row[platform], row[mode+'_follow_plugin'])
                if row[platform]:
                    self.assertIn(row[platform], (report.NMPC, report.OMNI, report.DIFF))
                    self.assertTrue(nav.is_official_controller(row[mode+'_cruise_plugin']))
                elif row[main]:
                    self.assertTrue(nav.is_official_controller(row[main]))

    def test_opt_in_terminal_and_invalid_combinations(self):
        def generate(name, controller, **options):
            return report.describe(*report.snapshot(self.site, self.grid, MODELS[name],
                                   dict(planner='navfn', controller=controller), options))

        self.assertEqual(generate('mecanum', 'mppi', terminal_damping=.1)['terminal'], '关闭')
        self.assertEqual(generate('mecanum', 'mppi', terminal_range_m=.2, terminal_damping=.1)['terminal'], '三轴PD')
        self.assertEqual(generate('differential', 'dwb', terminal_range_m=.2)['follow_plugin'], report.DIFF)
        self.assertEqual(generate('dual_steer', 'mppi', terminal_range_m=.2)['follow_plugin'], report.NMPC)
        for model, ctrl, change in [('differential', 'graceful', {}), ('differential', 'rpp', {'goal_stopped':0}),
                                    ('mecanum', 'mppi', {'navfn_final_heading':1}),
                                    ('dual_steer', 'nmpc', {'travel_mode':2})]:
            with self.assertRaises(ValueError):
                generate(model, ctrl, terminal_range_m=.2, **change)

    def test_gated_reserves_do_not_relabel_reset_readbacks(self):
        pairs = Counter((r['station_checker_xy_m'], r['station_checker_yaw_rad']) for r in self.rows.values())
        self.assertEqual(pairs, {(.05,.08):31, (.014,.08):8, (.05,.009):4, (.03,.08):1, (.05,.05):2,
                                 (.003,radians(3)):3})
        self.assertEqual(sum((r['station_checker_xy_m'], r['station_checker_yaw_rad']) !=
                             (r['reset_checker_xy_m'], r['reset_checker_yaw_rad']) for r in self.rows.values()), 22)
        r = self.rows['differential', 'smac2d', 'rpp']
        self.assertEqual((r['station_requested_xy_m'], r['station_reserve_xy_m'], r['station_checker_xy_m']),
                         (.05, .02, .03))
        r = self.rows['mecanum', 'lattice', 'mppi']
        self.assertEqual((r['station_requested_yaw_rad'], r['station_reserve_yaw_rad'], r['station_checker_yaw_rad']),
                         (.08, .03, .05))
        r = self.rows['differential', 'lattice', 'graceful']
        self.assertEqual((r['reset_checker_xy_m'], r['reset_checker_yaw_rad']), nav.arrival_limits())
        self.assertEqual((r['station_checker_xy_m'], r['station_checker_yaw_rad']), (.05, .009))

    def test_rpp_center_budget_is_explicit_and_uses_axle_offset(self):
        for row in self.rows.values():
            if row['controller'] == 'rpp':
                self.assertFalse(row['station_rpp_center_budget'] or row['point_rpp_center_budget'])
                self.assertEqual((row['optional_rpp_turn_xy_m'], row['optional_rpp_turn_yaw_rad']), (5e-6, .000041))
        choice = dict(planner='navfn', controller='rpp')
        options = dict(goal_xy_m=.003, goal_yaw_rad=radians(3.), rpp_center_budget=1)
        desc = report.describe(*report.snapshot(self.site, self.grid, self.diff, choice, options))
        self.assertEqual((desc['checker_xy_m'], desc['checker_yaw_rad']), (.0015, .0125))
        for delta in (dict(path_xy_reserve_m=.001), dict(goal_stopped=0)):
            with self.assertRaises(ValueError):
                report.snapshot(self.site, self.grid, self.diff, choice, options | delta)

    def test_precision_and_point_are_different_contracts(self):
        self.assertEqual(sum(r['point_precision'] for r in self.rows.values()), 35)
        for row in self.rows.values():
            self.assertEqual((row['static_m'], row['hold_s'], row['heartbeat_s']), (.1, .5, .25))
            self.assertEqual((row['station_final_xy_m'], row['station_final_yaw_rad']), (1e-5, radians(.01)))
            limit = nav.arrival_limits(None if row['point_precision'] else nav.POINT_ARRIVAL)
            self.assertEqual((row['point_final_xy_m'], row['point_final_yaw_rad']), limit)
            self.assertFalse(row['station_near_eligible'] or row['point_off_near_eligible'])
        self.assertFalse(nav.within_target(.000010001, 0.))
        self.assertFalse(nav.within_target(0., radians(.01001)))
        self.assertTrue(nav.within_target(.003, radians(3), nav.LEGACY_POINT))
        self.assertFalse(nav.within_target(.001001, 0, nav.POINT_ARRIVAL))
        self.assertFalse(nav.within_target(0, radians(1.001), nav.POINT_ARRIVAL))
        for row in self.rows.values():
            self.assertEqual((row['point_off_final_xy_m'], row['point_off_final_yaw_rad']), (.001, radians(1)))
            expected = (.001, radians(1))
            if row['model'] == 'differential' and row['controller'] == 'graceful':
                expected = (.00075, .00025 / abs(self.diff.center_x))
            elif row['controller'] == 'rpp':
                expected = (.0005, .004166)
            self.assertEqual((row['point_off_checker_xy_m'], row['point_off_checker_yaw_rad']), expected)
            self.assertEqual((row['point_on_final_xy_m'], row['point_on_final_yaw_rad']), nav.arrival_limits())
        self.assertFalse(nav.within_target(.003, radians(3)))
        self.assertEqual(self.rows['mecanum','smac','dwb']['point_checker_xy_m'], .044)

    def test_hybrid_handoff_is_explicit_and_both_limits_apply(self):
        preset = report.presets(nav.point_strategies(self.diff))['smac', 'graceful']
        draft = report.draft_for(self.site, self.diff, preset, 'point_on')
        self.assertEqual(draft.planar_options(self.diff, resolution=.025)['goal_xy_m'], .003)
        for name in ('handoff', 'turn'):
            changed = draft.model_copy(update=dict(hybrid_approach=name))
            options = changed.planar_options(self.diff, resolution=.025)
            self.assertEqual((options['goal_xy_m'], options['goal_yaw_rad']), (.015,.025))
            goal = dict(xy_goal_tolerance=.015, yaw_goal_tolerance=.025)
            def failures(x, yaw):
                return settled_failures(x, yaw, dict(center_error_m=.018, yaw_error_rad=yaw),
                                        'graceful', goal, options, handoff=True)
            self.assertFalse(failures(.015,.025))
            self.assertTrue(failures(.015001,0.))
            self.assertTrue(failures(0.,-.025001))
        for update in (dict(precision_stop=False), dict(link_grid_goal=True), dict(align_before_goal=True),
                       dict(nav_tuning=dict(draft.nav_tuning, angle_quantization_bins=180))):
            with self.assertRaises(ValueError):
                draft.model_copy(update=dict(hybrid_approach='handoff', **update)).planar_options(self.diff)

    def test_capture_does_not_grant_arrival(self):
        self.assertEqual(planar_handoff.FINE_CAPTURE_M, .2)
        self.assertEqual(sum(r['reset_near_eligible'] for r in self.rows.values()), 46)
        self.assertFalse(planar_handoff.eligible(True, None, 'rpp', {}))
        self.assertFalse(planar_handoff.eligible(False, None, 'nmpc', {}))
        self.assertFalse(planar_handoff.eligible(False, None, 'rpp', {'rpp_center_budget':1}))
        self.assertFalse(planar_handoff.eligible(False, None, 'mppi', {'terminal_range_m':.2}))
        for strategy in ('normal', 'point_axis', 'turn-v1', 'corridor-v1'):
            self.assertEqual(planar_handoff.eligible(False, dict(strategy=strategy), 'graceful', {}),
                             strategy in ('normal', 'point_axis'))
        self.assertIsNone(planar_handoff.candidate(self.diff, [0,0,0], [], [[1., .1,0,0]], 0.))
        self.assertFalse(nav.within_target(.2, 0.))

    def test_matched_label_cannot_hide_tampered_parameters(self):
        settings, params = report.snapshot(self.site, self.grid, self.diff, dict(planner='navfn',controller='dwb'), {})
        observed = {node+'.'+k:v for node, group in targets(params).items() for k,v in group.items()}
        check = params['controller_server']['ros__parameters']['goal_checker']
        identity = nav.navigation_identity(self.diff, params, 'robot01')
        packet = dict(settings=settings, navigation_identity=identity, target=[5.,6.,0.], key='test',
                      terminal_parameters={})
        audit = dict(status='matched', checked=len(observed), generated_keys=list(observed), observed=observed)
        trace = dict(scene='project', model='differential', planner='navfn', controller='dwb', station=False,
                     static_clearance_m=.1, project_key='test', destination=packet['target'], checker=check,
                     tuning={}, arrival_contract='independent-v1', navigation_readback=audit, navigation_identity=identity)
        report.readback(trace, packet, self.diff)
        for key, value in [('controller_server.goal_checker.xy_goal_tolerance',.1),
                           (report.FOLLOW+'plugin',report.NMPC), (report.FOLLOW+'terminal_fine_switch', .25)]:
            corrupt = dict(audit, observed=observed | {key:value})
            with self.assertRaises(ValueError):
                report.readback(dict(trace, navigation_readback=corrupt), packet, self.diff)

    def test_published_rows_match_generated_values_and_evidence(self):
        self.assertEqual((report.OUTPUT/'presets.csv').read_text(), report.csv_text(list(self.rows.values())))
        self.assertEqual(json.loads((report.OUTPUT/'presets-evidence.json').read_text()), self.evidence)
        historical = report.OUTPUT.parent/'site31'
        with (historical/'presets.csv').open(encoding='utf-8', newline='') as stream:
            rows = list(csv.DictReader(stream))
        evidence = json.loads((historical/'presets-evidence.json').read_text(encoding='utf-8'))
        self.assertEqual((len(rows), sum(int(r['site29_matched']) for r in rows)), (49, 387))
        self.assertEqual(sum(int(r['site29_near_recorded']) for r in rows), 48)
        self.assertEqual(sum(int(r['site29_native_target_recorded']) for r in rows), 0)
        self.assertEqual(sum(int(r['site29_platform_precision_recorded']) for r in rows), 263)
        self.assertEqual(evidence['yaml_tolerances'], self.evidence['yaml_tolerances'])
        self.assertEqual(len(evidence['presets']), 49)
        for row in rows:
            key = row['model'],row['planner'],row['controller']
            self.assertIn(key, self.rows)
            for field in ('xy_m', 'yaw_rad'):
                self.assertEqual(row['observed_'+field], row['reset_checker_'+field])
            detail = evidence['presets']['-'.join(key)]
            self.assertEqual(detail['station']['goal_checker']['plugin'], row['station_checker_plugin'])
            sample = detail['site29']
            self.assertEqual(len(sample['trace_sha256']), int(row['site29_matched']))
            self.assertEqual(set(sample['trace_sha256']) | set(sample['missing']), set(report.STATIONS))
            self.assertEqual(row['site29_missing'], '|'.join(sample['missing']))
            self.assertEqual(sample['observed']['checker'], detail['reset']['goal_checker'])
            self.assertEqual(row['observed_follow_plugin'], row['station_follow_plugin'])
            if row['controller'] == 'nmpc':
                self.assertEqual((row['observed_damping'], row['observed_fine_switch_m']), ('0.0','0.25'))
                self.assertNotIn('terminal_damping', detail['reset']['terminal_parameters'])
