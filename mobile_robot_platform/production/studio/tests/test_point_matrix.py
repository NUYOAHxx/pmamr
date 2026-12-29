import base64
import io
import json
import math
import zlib
from contextlib import redirect_stdout
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from studio.point_matrix import GOALS, main, measurement, prepare, trial, vehicle_options
from studio.projects import Draft, Projects, FAB, SITE
from vehicle_core.model import MODELS
from vehicle_core.nav_config import point_strategies, strategy_catalog, tuning


class PointStrategies(unittest.TestCase):
    def test_default_uses_site_pixels_even_with_fab_first(self):
        from vehicle_core.course import load_grid
        maps = SITE.parents[1] / 'maps'
        grid = load_grid(maps/'fab_map_true.yaml', maps/'fab_map_true.pgm')
        with tempfile.TemporaryDirectory() as tmp:
            store = Projects(Path(tmp), Path(tmp)/'runs', [FAB, SITE])
            strategy = next(s for s in point_strategies(MODELS['mecanum']) if s['point_default'])
            with patch('studio.point_matrix.new_fab_layout', side_effect=AssertionError):
                packet, spec = prepare(store, 'mecanum', strategy, 'open', 'strategy')
            self.assertEqual(packet['start'], [1.5, 6., 0.])
            self.assertEqual(packet['target'], [5., 6., 0.])
            self.assertEqual(packet['origin'], grid.origin)
            self.assertEqual(packet['resolution'], .025)
            self.assertEqual(spec.overrides['local_resolution_m'], .025)
            self.assertEqual(zlib.decompress(base64.b64decode(packet['cells'])), grid.data)
            old, _ = prepare(store, 'mecanum', strategy, 'open', 'strategy', scene='fab')
            self.assertEqual(old['target'], [5., 2.5, math.radians(120)])
            self.assertNotEqual(old['key'], packet['key'])
            with self.assertRaises(ValueError):
                prepare(store, 'mecanum', strategy, 'site-open', 'strategy', scene='fab')

    def test_point_cli_records_distinct_sites_and_preserves_fab_keys(self):
        with tempfile.TemporaryDirectory() as tmp:
            for scene, flags, site in [('site', [], 'site-open'), ('fab', ['--scene', 'fab'], 'open')]:
                out = Path(tmp)/scene
                args = ['point_matrix', '--out', str(out), '--model', 'mecanum', '--planner', 'smac',
                        '--controller', 'mppi', '--check', *flags]
                with patch('sys.argv', args), redirect_stdout(io.StringIO()):
                    self.assertEqual(main(), 0)
                rows = list(map(json.loads, (out/'results.jsonl').read_text().splitlines()))
                self.assertEqual([r['site'] for r in rows], [site, site.replace('open', 'near')])
                for row in rows:
                    self.assertEqual(row['scene'], scene)
                    self.assertEqual(tuple(row['goal']), GOALS[row['site']])
                    self.assertTrue(row['preflight'])
            store = Projects(Path(tmp), Path(tmp)/'runs', [FAB])
            strategy = next(s for s in point_strategies(MODELS['mecanum'])
                            if s['planner'] == 'smac' and s['controller'] == 'mppi')
            key, row = trial(store, 'mecanum', strategy, 'near', 'strategy', {}, 1, Path(tmp), 85, check=True)
            self.assertEqual(key, 'mecanum-smac-mppi-strategy-near-1')
            self.assertEqual(row['key'], rows[1]['key'])
            self.assertEqual(row['goal'], (6.6, 3.6, 120.))
            with self.assertRaises(ValueError):
                prepare(store, 'mecanum', strategy, 'open', 'strategy', scene='site')

    def test_tuning_uses_only_effective_fields_on_all_point_strategies(self):
        from studio.navigation_tuning import candidates, fields_for
        from tools.check_studio_nav import generated
        from vehicle_core.nav_config import NAV_FIELDS, parameter_groups
        seen = set()
        for model in MODELS.values():
            for base in point_strategies(model):
                for key in fields_for(base, model):
                    seen.add(key)
                    lo, hi = NAV_FIELDS[key]['bounds']
                    value = round(.63*lo + .37*hi, 6)
                    with self.subTest(model=model.name, planner=base['planner'], controller=base['controller'], key=key):
                        options = list(candidates(base, model, key, lo, [lo, value, value]))
                        self.assertEqual(len(options), 1)
                        strategy = options[0][1]
                        self.assertEqual(strategy['nav_tuning'], dict(base['nav_tuning'], **{key:value}))
                        _, params, _ = generated(model, strategy, 'ns')
                        node, path = NAV_FIELDS[key]['binding'].split('.', 1)
                        self.assertEqual(parameter_groups(params)[node][path], value)
        self.assertIn('graceful_initial_yaw', seen)
        self.assertEqual(len(seen), 26)
        reverse_fields = {'mppi_path_angle_weight', 'mppi_prefer_forward_weight'}
        for model in MODELS.values():
            for strategy in point_strategies(model):
                available = reverse_fields.intersection(fields_for(strategy, model))
                intended = strategy['controller'] == 'mppi' and model.name == 'differential' and model.reverse > 0
                self.assertEqual(available, reverse_fields if intended else set())
        m = MODELS['mecanum']
        base = next(s for s in point_strategies(m) if s['planner']=='smac' and s['controller']=='mppi')
        self.assertIn('mppi_axis_weight', fields_for(base, m))
        for key in ('goal_xy_m', 'goal_stopped', 'progress_timeout_s', 'minimum_turning_radius',
                    'dwb_goal_dist_scale', 'mppi_cost_weight', 'travel_mode'):
            with self.assertRaises(ValueError):
                list(candidates(base, m, key, 1., [2.]))
        for bad in (-1., 301., math.nan):
            with self.assertRaises(ValueError):
                list(candidates(base, m, 'mppi_goal_weight', 35., [bad]))
        self.assertEqual([v for v, _ in candidates(base, m, 'mppi_goal_weight', 35.)], [28., 42.])

    def test_tuning_requires_safe_complete_runs_and_scores_before_precision(self):
        from studio.navigation_tuning import audit_trial, metrics, improvement, rank
        from vehicle_core.nav_config import NAV_FIELDS
        key = 'mppi_axis_weight'
        path = NAV_FIELDS[key]['binding']
        observed = {f'{name}_costmap/{name}_costmap.{k}':v for name in ('local', 'global')
                    for k,v in (('resolution', .025), ('footprint_padding', .1))}
        observed[path] = 8.
        observed.update({'collision_monitor.FootprintApproach.enabled': True,
                         'collision_monitor.scan.enabled': True,
                         'collision_monitor.polygons': ['FootprintApproach'],
                         'collision_monitor.observation_sources': ['scan'],
                         'collision_monitor.cmd_vel_in_topic': 'cmd_vel_smoothed',
                         'collision_monitor.cmd_vel_out_topic': 'cmd_vel'})
        trace = dict(static_clearance_m=.1, precision={'hold_s':.5}, elapsed_s=25.,
                     scan_stats={'published': 200}, commands=dict(cmd_vel_nav=100, cmd_vel_smoothed=150, cmd_vel=150),
                     monitor_events=[dict(seconds=2.,action=3), dict(seconds=2.5,action=0)],
                     navigation_readback=dict(status='matched', observed=observed, generated_keys=[path]))
        aisle = dict(heading_p95_deg=.07, course_p95_deg=.12, cross_track_p95_mm=8.,
                     forward_within_5deg=1., distance_m=5.4, traversed=True, against_path_m=0.)
        row = dict(site='aisle', passed=True, plugins_matched=True, nav2_action_succeeded=True,
                   readback_status='matched', axis_critic=True, aisle=aisle, elapsed_s=25.,
                   translation=dict(reverse_m=.25),
                   navigation=dict(center_mm=12.,yaw_deg=3.), final=dict(center_mm=.008,yaw_deg=.009),
                   max_sample_gap_ms=41., precision_s=5., precision_started=True, requested_precision=True)
        audit_trial(row, trace, [key], {key: 8.})
        before = metrics([row])
        from studio.navigation_tuning import site_metrics, site_regressions
        stressed = dict(row, stress=True)
        audit_trial(stressed, trace, [key], {key: 8.})
        self.assertFalse(stressed['verified'])
        disturbed = dict(trace, disturbance=dict(sigma_mm=10, delay_ms=100, loss_pct=5, seed=42),
                         drive_response=dict(model='projected_rise_v1', tau_ms=80, affected=2))
        audit_trial(stressed, disturbed, [key], {key: 8.})
        self.assertTrue(stressed['verified'])
        reference = site_metrics([row, stressed])
        self.assertEqual(set(reference), {'aisle', 'aisle@stress'})
        current = site_metrics([dict(row, elapsed_s=20.), dict(stressed, elapsed_s=26.)])
        self.assertEqual(site_regressions(reference, current), {'aisle@stress':['total_s']})
        self.assertEqual(before['intervention_s'], .5)
        self.assertEqual(before['reverse_m'], .25)
        for invalid in (None, {}, {'reverse_m': math.nan}, {'reverse_m': -.1}):
            self.assertIsNone(metrics([dict(row, translation=invalid)]))
        long_reverse = metrics([dict(row, elapsed_s=18., translation=dict(reverse_m=10.7))])
        self.assertFalse(improvement(before, long_reverse))
        self.assertEqual(site_regressions({'turn': before}, {'turn': long_reverse}), {'turn': ['reverse_m']})
        self.assertEqual(before['center_mm'], 12.)
        self.assertEqual(before['total_s'], 30.)
        for site in ('site-aisle', 'site-return'):
            self.assertEqual(metrics([dict(row, site=site)]), before)
            self.assertIsNone(metrics([dict(row, site=site, aisle=None)]))
        improved = dict(before, center_mm=6.)
        self.assertTrue(improvement(before, improved))
        self.assertFalse(improvement(before, dict(improved, yaw_deg=4.)))
        self.assertLess(rank(before, True), rank(dict(before, cross_track_p95_mm=20.), True))
        for change in (dict(passed=False), dict(plugins_matched=False), dict(verified=False),
                       dict(aisle=dict(aisle, distance_m=1.)), dict(axis_critic=False),
                       dict(aisle=dict(aisle, traversed=False)),
                       dict(max_sample_gap_ms=251.), dict(final=dict(center_mm=.011,yaw_deg=.009))):
            self.assertIsNone(metrics([row, dict(row, **change)]))
        silent = dict(row)
        audit_trial(silent, dict(trace, monitor_events=[]), [key], {key:8.})
        self.assertTrue(silent['verified'])
        disabled = dict(observed, **{'collision_monitor.scan.enabled': False})
        for change in (dict(static_clearance_m=.01), dict(precision={'hold_s':.49}),
                       dict(commands=dict(trace['commands'], cmd_vel=0)), dict(monitor_events=None),
                       dict(scan_stats={'published': 0}),
                       dict(navigation_readback=dict(trace['navigation_readback'], observed=disabled)),
                       dict(navigation_readback=dict(status='matched', observed=observed, generated_keys=[])),
                       dict(navigation_readback=dict(status='partial', observed=observed, generated_keys=[path]))):
            audit_trial(row, dict(trace, **change), [key], {key:8.})
            self.assertFalse(row['verified'])
        audit_trial(row, trace, [key], {key:4.})
        self.assertFalse(row['verified'])

    def test_load_probes_cannot_override_the_course_or_stop_criteria(self):
        self.assertEqual(vehicle_options({'speed': .9})['size'], [840.,510.,612.])
        for options in (None, [], {'static_clearance_m': .01}, {'goal': [0.,0.,0.]},
                        {'precision_stop': False}, {'nav_tuning': {'goal_xy_m': .1}}):
            with self.assertRaises(ValueError):
                vehicle_options(options)

    def test_catalog_covers_distinct_plugins_and_respects_drive_constraints(self):
        for name, count in [('differential', 16), ('mecanum', 10), ('orthogonal_omni', 10), ('dual_steer', 13)]:
            model = MODELS[name]
            before = strategy_catalog(model)
            options = point_strategies(model)
            self.assertEqual(len(options), count)
            self.assertEqual(len({(s['planner'], s['controller']) for s in options}), count)
            self.assertEqual(sum(s['point_default'] for s in options), 1)
            for option in options:
                with self.subTest(model=name, preset=option['name']):
                    values = tuning(option)
                    self.assertNotIn('local_resolution_m', values)
                    if model.holonomic:
                        self.assertNotEqual(option['controller'], 'rpp')
                        expected = 2 if option['controller'] == 'graceful' else 0
                        self.assertEqual(values['travel_mode'], expected)
                        if option['controller'] == 'mppi' and option['planner'] == 'navfn':
                            self.assertEqual(values['mppi_goal_angle_distance'], 1.)
                    if option['controller'] == 'nmpc':
                        self.assertEqual(name, 'dual_steer')
                        self.assertFalse(option['precision_stop'])
                    if option['precision_stop']:
                        self.assertFalse(values.get('terminal_range_m'))
                        self.assertNotIn('goal_xy_m', values)
                        self.assertNotIn('goal_yaw_rad', values)
            self.assertEqual(before, strategy_catalog(model))

    def test_studio_compares_only_the_matching_task_and_precision_mode(self):
        from studio.strategy_evidence import with_samples
        from vehicle_core.nav_config import graceful_profile, station_strategies

        live_scores = []
        # A matching preset alone cannot migrate v1 results to v2.
        for name, model in MODELS.items():
            for item in with_samples(name, point_strategies(model)):
                self.assertNotIn('off', item['evidence'])
                if 'on' in item['evidence']:
                    live_scores.append(item['evidence']['on']['passed'])
                if item['controller'] in ('graceful', 'nmpc'):
                    self.assertNotIn('on', item['evidence'])

                # Site33 reserves a cell diagonal before differential handoff.
                if name == 'differential' and item['planner'] == 'smac2d' and item['controller'] in ('rpp', 'dwb'):
                    self.assertNotIn('on', item['evidence'])

        self.assertEqual((len(live_scores), sum(live_scores)), (16, 51))

        def recorded_graceful(model):
            preset = graceful_profile(model)
            preset['nav_tuning'].update(progress_radius_m=.01, progress_timeout_s=15.,
                                        max_planning_time=12., graceful_final_rotation=0)
            return preset

        points = []
        tours = []
        live = station_strategies(MODELS['differential'])
        rpp = next(s for s in live if s['default'])
        self.assertNotIn('evidence', with_samples('differential', [rpp], station=True)[0])
        with patch('vehicle_core.nav_config.graceful_profile', recorded_graceful):
            for name, model in MODELS.items():
                points.extend(with_samples(name, point_strategies(model)))
                recorded = station_strategies(model)
                # The six-station recordings predate speed-scaled lookahead.
                for item in recorded:
                    if (name == 'differential' and item['controller'] == 'graceful'
                            and item['planner'] in ('navfn', 'smac')):
                        item['nav_tuning'].update(goal_xy_m=.000005,
                                                  goal_yaw_rad=.00001 if item['planner'] == 'navfn' else .00004)
                    if name == 'differential' and item['default']:
                        for key in ('rpp_min_m', 'rpp_time_s', 'rpp_max_m'):
                            item['nav_tuning'].pop(key)
                tours.extend(with_samples(name, recorded, station=True))
        self.assertEqual(len(points), 49)
        self.assertFalse(any('off' in item['evidence'] for item in points))
        matched = [item['evidence']['on'] for item in points if 'on' in item['evidence']]
        self.assertTrue(matched)
        self.assertTrue(all(sample['total'] == 4 for sample in matched))
        self.assertEqual(sum('evidence' in item for item in tours), 19)
        self.assertEqual(sum('退站前规划' in item.get('evidence', {}).get('detail','') for item in tours), 5)
        for item in tours:
            if 'evidence' in item:
                self.assertEqual(item['evidence']['total'], 6)
                self.assertNotIn('on', item['evidence'])
        self.assertEqual([item['evidence']['passed'] for item in tours if item['planner'] == 'navfn'
                          and item['controller'] == 'mppi'], [6] * 4)
        changed = dict(points[0], nav_tuning={'goal_xy_m': .076})
        self.assertNotIn('on', with_samples('differential', [changed])[0]['evidence'])

    def test_graceful_direct_and_two_stage_profiles_are_distinct(self):
        for model in ('differential', 'mecanum', 'orthogonal_omni', 'dual_steer'):
            for s in point_strategies(MODELS[model]):
                if s['controller'] != 'graceful':
                    continue
                staged = s['planner'] == 'lattice' or (model == 'differential' and s['planner'] == 'smac2d')
                self.assertEqual(s['precision_stop'], staged)
                self.assertNotIn('goal_xy_m', s['nav_tuning'])
                self.assertNotIn('goal_yaw_rad', s['nav_tuning'])

    def test_manual_checker_does_not_change_final_profile(self):
        from vehicle_core.nav_config import arrival_limits, within_target
        draft = Draft.model_construct(model='differential', planner='navfn', controller='graceful',
                                      single_goal=True, precision_stop=False,
                                      nav_tuning=dict(goal_xy_m=.012, goal_yaw_rad=.06))
        self.assertEqual(draft.planar_options(MODELS[draft.model]), draft.nav_tuning)
        self.assertEqual(draft.arrival_profile(), 'point-1mm-v2')
        self.assertEqual(arrival_limits(draft.arrival_profile()), (.001, math.radians(1)))
        self.assertTrue(within_target(.001, math.radians(1), draft.arrival_profile()))
        self.assertFalse(within_target(.00101, 0., draft.arrival_profile()))
        self.assertFalse(within_target(0., math.radians(1.01), draft.arrival_profile()))
        self.assertTrue(within_target(.003, math.radians(3), 'point-3mm-v1'))
        self.assertEqual(arrival_limits(), (.00001, math.radians(.01)))

    def test_staging_only_changes_the_point_handoff(self):
        with tempfile.TemporaryDirectory() as tmp:
            store = Projects(Path(tmp), Path(tmp)/'runs', [FAB])
            strategy = next(s for s in point_strategies(MODELS['mecanum'])
                            if s['planner'] == 'smac' and s['controller'] == 'mppi')
            for mode in ('direct', 'strategy'):
                packet, spec = prepare(store, 'mecanum', strategy, 'near', mode)
                self.assertEqual(spec.precision, mode == 'strategy')
                self.assertEqual(packet['resolution'], .025)
                self.assertEqual(packet['settings']['clearance_m']['static'], .1)
                self.assertEqual(spec.overrides['local_resolution_m'], .025)
                self.assertEqual(spec.overrides.get('goal_xy_m'), .08 if spec.precision else .001)
                self.assertEqual(spec.overrides.get('goal_yaw_rad'), .12 if spec.precision else math.radians(1))
                self.assertEqual(packet['target'][:2], [6.6, 3.6])
            lattice = next(s for s in point_strategies(MODELS['mecanum']) if s['point_default'])
            _, spec = prepare(store, 'mecanum', lattice, 'near', 'direct')
            self.assertNotIn('terminal_range_m', spec.overrides)
            self.assertFalse(spec.precision)

    def test_separate_navigation_handoff_from_final_precision(self):
        from studio.scenes import Stop
        draft = Draft.model_construct(model='dual_steer', planner='lattice', controller='nmpc',
                                      precision_stop=True, single_goal=True)
        custom = Stop(id='manual', gap_mm=100, goal_center_map=(5., 2.5, 2.09439510239))
        self.assertEqual(draft.arrival_defaults(MODELS['dual_steer']),
                         dict(goal_xy_m=.003, goal_yaw_rad=math.radians(3)))
        for change in ({'controller':'dwb', 'mode':'fleet'}, {'controller':'mppi', 'nav_tuning':{'terminal_range_m':.85}},
                       {'controller':'dwb', 'single_goal':False, 'stops':[custom]}):
            self.assertEqual(draft.model_copy(update=change).arrival_defaults(MODELS['dual_steer']), {})
        # A single point without stations keeps the point handoff defaults.
        point = draft.model_copy(update={'controller':'dwb', 'single_goal':True, 'stops':[]})
        self.assertEqual(point.arrival_defaults(MODELS['dual_steer']),
                         dict(goal_xy_m=.08, goal_yaw_rad=.12))
        # The degenerate empty-stop draft is still treated as a point goal.
        empty = draft.model_copy(update={'controller':'dwb', 'single_goal':False, 'stops':[]})
        self.assertEqual(empty.arrival_defaults(MODELS['dual_steer']),
                         dict(goal_xy_m=.08, goal_yaw_rad=.12))

    def test_planning_abort_has_no_parking_measurement(self):
        raw = dict(path_points=0, passed=False, navigation_passed=False, precision={},
                   failures=['compute_path_to_pose: 207 status=6'],
                   navigation_outcome=dict(center_error_m=8.2, yaw_error_rad=1.5))
        result = measurement(raw)
        self.assertEqual(result['path_points'], 0)
        self.assertFalse(result['precision_started'])
        for key in ('navigation', 'final'):
            self.assertEqual(result[key], dict(center_mm=None, yaw_deg=None))
        self.assertEqual(measurement(dict(raw, path_points=10))['navigation']['center_mm'], 8200.)

    def test_measurement_preserves_failure_and_both_poses(self):
        row = measurement(dict(passed=False, failures=['precision static clearance'], navigation_outcome=dict(
            center_error_m=.03, yaw_error_rad=math.radians(-2)), precision=dict(center_error_m=.05)))
        self.assertFalse(row['passed'])
        self.assertEqual(row['navigation'], dict(center_mm=30., yaw_deg=2.))
        self.assertEqual(row['final'], dict(center_mm=50., yaw_deg=None))
        self.assertEqual(row['failures'], ['precision static clearance'])
