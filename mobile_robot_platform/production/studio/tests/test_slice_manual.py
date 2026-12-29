"""A real OpenUSD cut, then the same Studio APIs used by the viewport."""
from asyncio import to_thread
import io
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from zipfile import ZipFile

import httpx
from pydantic import ValidationError
from studio.manual import Keys, Probe
from studio.projects import FAB, Projects
from studio.rehearsal import compile_project
from studio.server import create_app
from studio.station_matrix import station_draft, station_names
from studio.usd_slice import Slice
from studio.usd_slice_worker import project
from vehicle_core.course import load_grid
from vehicle_core.model import MODELS, Pose
from vehicle_core.nav_config import station_strategies


class SceneTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.home = Path(tmp.name).resolve()
        self.store = Projects(self.home, self.home/'runs', [FAB])
        self.template = self.store.template(next(iter(self.store.sources)))

    def test_check_matches_the_active_controller_in_all_point_presets(self):
        from vehicle_core.nav_config import point_strategies
        draft = self.template['new_project']
        draft.goal, draft.single_goal, draft.precision_stop = [5., 2.5, math.radians(120)], True, False
        fields = dict(dwb='max_vel_x', graceful='v_linear_max', mppi='vx_max',
                      nmpc='terminal_speed', rpp='desired_linear_vel')
        count = 0
        for name, model in MODELS.items():
            for preset in point_strategies(model):
                with self.subTest(model=name, preset=preset['name']):
                    draft.model, draft.planner, draft.controller = name, preset['planner'], preset['controller']
                    draft.nav_tuning = dict(preset['nav_tuning'], local_resolution_m=.025)
                    preview = self.store.navigation_preview(draft)['controllers']['FollowPath']
                    check = self.store.check(draft)
                    self.assertEqual(check['controller_speed'], preview[fields[draft.controller]])
                    count += 1
        self.assertEqual(count, 49)

    def test_turn_warning_needs_conflicts_on_both_arcs_at_the_measured_base(self):
        from studio.planar_evidence import blocked_final_turn
        from vehicle_core.model import wrap
        model = MODELS['differential']
        yaw = math.radians(170)
        goal = model.center(Pose(2., 1., math.radians(-170)))
        packet = dict(vehicle={'model': 'differential'}, target=[goal.x, goal.y, goal.yaw])
        trace = dict(columns=['seconds', 'x', 'y', 'yaw'], samples=[[0., 2., 1., yaw]], plan=[[2., 1.]])
        with patch('tools.planar_project.ProjectField') as factory:
            field = factory.return_value
            field.margin = .1
            field.pose_free.side_effect = lambda p: abs(wrap(p.yaw-yaw)) < math.radians(6)
            result = blocked_final_turn(trace, packet)
            for key in ('clockwise_deg', 'counterclockwise_deg'):
                self.assertTrue(5.99 <= result[key] <= 7.01)
            field.pose_free.side_effect = lambda p: wrap(p.yaw-yaw) >= -.1
            self.assertIsNone(blocked_final_turn(trace, packet))
            self.assertIsNone(blocked_final_turn(trace | {'precision': {'passed': False}}, packet))
            self.assertIsNone(blocked_final_turn(trace | {'samples': [[0., 2.01, 1., yaw]]}, packet))
            self.assertIsNone(blocked_final_turn(trace, packet | {'station': True}))

    def test_raster_cache_tracks_solid_geometry_and_grid_size(self):
        from vehicle_core.fab import Solid, _raster_png
        box = Solid('Walls', 'wall', 100, 120, 75, 50)
        def raster(solid, mm=25):
            return _raster_png(400, 300, mm, (solid,))
        original = raster(box)
        self.assertIs(raster(box), original)
        self.assertNotEqual(raster(box, 10), original)
        self.assertNotEqual(raster(Solid('Walls', 'wall', 100, 120, 75, 50, 45)), original)
        self.assertNotEqual(raster(Solid('Walls', 'wall', 150, 120, 75, 50)), original)

    def test_new_demo_keeps_old_fixture_and_clearance(self):
        d = self.template['new_project']
        self.assertIsNone(self.template['draft'].layout)
        self.assertEqual((d.layout.grid_mm, d.layout.opening_deg, d.layout.front_gap_mm), (25,65,150))
        summary, packet, _ = compile_project(self.store, d)
        self.assertTrue(all(x['status']=='ok' for x in summary['preflight']))
        self.assertEqual(packet['resolution'], .025)
        self.assertEqual(packet['settings']['clearance_m']['static'], .1)
        for model, v in MODELS.items():
            if model == 'carter':
                continue
            strategy = next(s for s in station_strategies(v) if s['default'])
            draft = station_draft(self.store,model,strategy,route=True,opening=65,gap=150,options={},names=station_names('fab'))
            draft.layout = d.layout
            draft.start = d.start
            summary, packet, _ = compile_project(self.store,draft)
            self.assertEqual(len(packet['entries']),6)
            self.assertTrue(all(x['status']=='ok' for x in summary['preflight']), model)

    def test_tight_point_precision_preserves_original_target_for_all_chassis(self):
        from studio.planar import project_leg
        from studio.planar_evidence import verify_point_alignment
        from vehicle_core.nav_config import point_strategies
        for name, vehicle in MODELS.items():
            if name == 'carter':
                continue
            strategy = next(item for item in point_strategies(vehicle)
                            if item['planner'] == 'navfn' and item['controller'] == 'mppi')
            draft = self.template['new_project'].model_copy(update=dict(
                model=name, planner='navfn', controller='mppi', nav_tuning=strategy['nav_tuning'],
                goal=(1.8532664137215358, 3.871220368717032, math.radians(115)),
                single_goal=True, precision_stop=True, static_clearance_m=.1))
            view, raw, model = compile_project(self.store, draft)
            packet = project_leg(raw, view['key'], 0)
            self.assertEqual(view['point_alignment'], 'auto-axis-v2')
            self.assertEqual(tuple(packet['target']), draft.goal)
            self.assertFalse(packet['station'] or packet['depart'])
            self.assertTrue(0 < packet['entry']['back_m'] < .25)
            if name == 'differential':
                from tools.planar_field import precision_trial
                from tools.planar_project import ProjectField
                field = ProjectField(packet, model)
                start = Pose(*field.goal).compose(Pose(-.06855, .0194, -.05973))
                fine = precision_trial(field, model, start)
                self.assertTrue(fine['passed'] and fine['smooth_approach'])
                trace = dict(entry=packet['entry'], goal=list(field.goal), precision=fine)
                verify_point_alignment(trace, packet, model, True)
                with self.assertRaises(ValueError):
                    verify_point_alignment(trace, dict(packet, point_alignment='auto-axis-v1'), model, True)
                # A tight map point has no machine face to reserve a long
                # straight stroke for. Keep the measured braking space instead.
                wider = draft.model_copy(update=dict(nav_tuning=dict(draft.nav_tuning, goal_xy_m=.1)))
                point_view, point_payload, _ = compile_project(self.store, wider)
                point = project_leg(point_payload, point_view['key'], 0)
                aisle = ProjectField(point, model)
                pose = Pose(*aisle.goal).compose(Pose(.000118, .030436, .005036))
                dock = precision_trial(aisle, model, pose)
                self.assertTrue(dock['passed'] and dock['smooth_approach'])
                self.assertEqual(dock['reverse_m'], 0.)
                self.assertLessEqual(dock['peak_distance_m'], dock['start_distance_m'] + 1e-5)
                verify_point_alignment(dict(precision=dock, entry=point['entry'], goal=list(aisle.goal)),
                                       point, model, True)
                deeper = Pose(*aisle.goal).compose(Pose(.00148, .031836, .00084))
                adjusted = precision_trial(aisle, model, deeper)
                self.assertTrue(adjusted['passed'] and adjusted['smooth_approach'])
                self.assertGreater(adjusted['approach_from'], 0)
                self.assertTrue(0. < adjusted['reverse_m'] <= aisle.map.resolution)
                self.assertLessEqual(adjusted['peak_distance_m']-adjusted['start_distance_m'],
                                     adjusted['reverse_m']+1e-5)
                report = dict(precision=adjusted, entry=point['entry'], goal=list(aisle.goal))
                verify_point_alignment(report, point, model, True)
                with self.assertRaises(ValueError):
                    verify_point_alignment(dict(report, precision=dict(adjusted, approach_from=0)), point, model, True)
            _, old, _ = compile_project(self.store, draft, _axis_v1_replay=True)
            self.assertLess(packet['entry']['back_m'], old['entries'][0]['back_m'])
            accurate = draft.model_copy(update=dict(nav_tuning=dict(draft.nav_tuning, goal_xy_m=.003)))
            self.assertFalse(compile_project(self.store, accurate)[1]['entries'])
            verify_point_alignment(dict(entry=packet['entry']), packet, model, False)
            with self.assertRaisesRegex(ValueError, '接管点'):
                verify_point_alignment(dict(entry=None), packet, model, False)
            for change in [dict(precision_stop=False), dict(goal=(5., 1.6, 0.)),
                           dict(start=(1.9547, 3.6537, draft.goal[2]))]:
                _, direct, _ = compile_project(self.store, draft.model_copy(update=change))
                self.assertFalse(direct['entries'])

    def test_hybrid_handoff_only_for_unchanged_point_preset(self):
        from vehicle_core.nav_config import point_strategies
        for name, vehicle in MODELS.items():
            if name == 'carter':
                continue
            strategy = next(item for item in point_strategies(vehicle)
                            if item['planner'] == 'smac' and item['controller'] == 'graceful')
            original = strategy['nav_tuning']
            draft = self.template['new_project'].model_copy(update=dict(
                model=name, planner='smac', controller='graceful', nav_tuning=original,
                goal=(5.5625,.7875,math.radians(16.934)), single_goal=True, precision_stop=True))
            view, raw, _ = compile_project(self.store, draft)
            preview = self.store.navigation_preview(draft, explain=True)
            self.assertEqual(view['goal_yaw_rad'], math.radians(3))
            self.assertEqual(preview['goal']['yaw_goal_tolerance'], math.radians(3))
            self.assertEqual(raw['settings']['nav_tuning']['goal_xy_m'], .003)
            self.assertFalse(raw['entries'])
            self.assertEqual(compile_project(self.store, draft, _axis_v1_replay=True)[0]['goal_mm'], .005)
            self.assertNotIn('goal_yaw_rad', original)
            self.assertEqual(tuple(raw['stops'][0][1]), draft.goal)
            implicit = draft.model_copy(update=dict(single_goal=False, stops=[],
                nav_tuning=dict(original, local_resolution_m=.025, local_decay=4., collision_horizon_s=1.5)))
            self.assertEqual(implicit.precision_handoff(vehicle)['goal_xy_m'], .003)
            self.assertEqual(compile_project(self.store, implicit)[0]['goal_mm'], 3.)
            for change in (dict(precision_stop=False), dict(single_goal=False, stops=[object()]),
                           dict(nav_tuning=dict(original, goal_yaw_rad=.01)),
                           dict(nav_tuning=dict(original, path_yaw_reserve_rad=0))):
                self.assertFalse(draft.model_copy(update=change).precision_handoff(vehicle))

    def test_hybrid_approach_is_preview_only_and_pins_original_goal(self):
        from studio.planar import project_leg
        from studio.planar_evidence import verify_point_alignment
        from vehicle_core.nav_config import point_strategies
        from tools.planar_field import precision_trial
        from tools.planar_project import ProjectField
        d = self.template['new_project']
        d.single_goal = d.precision_stop = True
        d.model, d.planner, d.controller = 'differential', 'smac', 'graceful'
        d.goal = [5., 1.6, math.radians(120)]
        strategy = next(s for s in point_strategies(MODELS['differential']) if s.get('point_default'))
        d.nav_tuning = dict(strategy['nav_tuning'], local_resolution_m=.025)
        original = d.navigation_options()
        default, _, _ = compile_project(self.store, d)
        for approach, mm, yaw in [('handoff', 15., .025), ('corridor', 100., .15)]:
            d.hybrid_approach = approach
            preview = self.store.navigation_preview(d, explain=True)
            view, raw, model = compile_project(self.store, d)
            self.assertNotEqual(view['key'], default['key'])
            self.assertEqual(view['goal_mm'], mm)
            self.assertAlmostEqual(preview['goal']['xy_goal_tolerance']*1000, mm)
            self.assertAlmostEqual(view['goal_yaw_rad'], yaw)
            self.assertEqual(view['stops'], default['stops'])
            self.assertEqual(d.navigation_options(), original)
            self.assertNotIn('arrival_profile', raw)
            self.assertEqual(preview['inventory']['fields']['goal_xy_m']['source'], '进场实验 · 仅预演')
            if approach == 'handoff':
                self.assertFalse(raw['entries'])
        packet = json.loads(json.dumps(project_leg(raw, view['key'], 0)))
        field = ProjectField(packet, model)
        base = model.base(Pose(*d.goal))
        self.assertAlmostEqual(field.goal[0], base.x)
        self.assertAlmostEqual(field.goal[1], base.y)
        self.assertNotAlmostEqual(field.goal[2], base.yaw)
        dock = precision_trial(field, model, Pose(*field.goal))
        self.assertTrue(dock['passed'], dock)
        self.assertFalse(dock['smooth_approach'])
        end = model.center(Pose(*dock['final_base']))
        self.assertLessEqual(math.hypot(end.x-d.goal[0], end.y-d.goal[1]), .00001)
        self.assertAlmostEqual(end.yaw, d.goal[2], delta=math.radians(.01))
        trace = dict(goal=list(field.goal), entry=packet['entry'], precision=dock)
        verify_point_alignment(trace, packet, model, True)
        with self.assertRaisesRegex(ValueError, '接管误差'):
            verify_point_alignment(dict(trace, precision=dict(dock, gate_error_m=.4)), packet, model, True)
        packet['entry']['gate'][2] += .1
        with self.assertRaisesRegex(ValueError, '原目标'):
            verify_point_alignment(trace, packet, model, True)
        for change in (dict(precision_stop=False, hybrid_approach='handoff'), dict(controller='rpp'), dict(planner='navfn'),
                       dict(nav_tuning=dict(original, goal_xy_m=.003))):
            with self.assertRaisesRegex(ValueError, '进场实验'):
                compile_project(self.store, d.model_copy(update=change))
        d.hybrid_approach = None
        self.assertEqual(compile_project(self.store, d)[0]['key'], default['key'])

    def test_start_radius_advice_is_a_draft_choice_not_an_implicit_override(self):
        from studio.slice_matrix import configure_trial
        draft = self.template['new_project']
        draft.model, draft.single_goal = 'differential', True
        configure_trial(draft, 'smac', 'graceful', False, False, False)
        draft.start = [7.672957427844219, 1.2137935099765584, -1.4547930910854248]
        draft.goal = [10.852642646297687, .8194913595811353, 2.3214181365866065]
        initial, raw, _ = compile_project(self.store, draft)
        advice = initial['departure_radius_advice']
        self.assertEqual(advice['current_m'], initial['planner']['minimum_turning_radius'])
        self.assertEqual(advice['direction'], 'left')
        self.assertLess(advice['proposed_m'], advice['current_m'])
        self.assertNotIn('minimum_turning_radius', raw['settings']['nav_tuning'])
        draft.nav_tuning['minimum_turning_radius'] = advice['proposed_m']
        changed, updated, _ = compile_project(self.store, draft)
        self.assertNotIn('departure_radius_advice', changed)
        self.assertEqual(changed['planner']['minimum_turning_radius'], advice['proposed_m'])
        self.assertNotEqual(initial['key'], changed['key'])
        for field in ('start', 'stops', 'vehicle'):
            self.assertEqual(updated[field], raw[field])
        self.assertEqual(changed['static_clearance_m'], .1)
        draft.nav_tuning['minimum_turning_radius'] = advice['current_m']
        self.assertNotIn('departure_radius_advice', compile_project(self.store, draft)[0])
        del draft.nav_tuning['minimum_turning_radius']
        draft.start = [7.7, 1.6, 0.]
        self.assertNotIn('departure_radius_advice', compile_project(self.store, draft)[0])

    def test_controller_turn_preserves_original_goal_without_docking(self):
        from studio.planar import project_leg
        from studio.planar_evidence import verify_controller_turn
        from tools.planar_project import ProjectField
        from vehicle_core.nav_config import point_strategies
        draft = self.template['new_project']
        model = MODELS['differential']
        draft.single_goal, draft.precision_stop = True, False
        draft.model, draft.planner, draft.controller = model.name, 'smac', 'graceful'
        preset = next(s for s in point_strategies(model) if s['point_default'])
        draft.nav_tuning = dict(preset['nav_tuning'], local_resolution_m=.025)
        draft.goal = [5., 1.6, math.radians(-30)]
        initial, base, _ = compile_project(self.store, draft)
        self.assertEqual(initial['approach_advice']['mode'], 'corridor')
        for mode in ('corridor', 'turn'):
            draft.hybrid_approach = mode
            view, raw, robot = compile_project(self.store, draft)
            packet = json.loads(json.dumps(project_leg(raw, view['key'], 0)))
            turn = packet['controller_turn']
            self.assertFalse(packet['precision_stop'])
            self.assertFalse(raw['entries'])
            self.assertEqual(raw['stops'], base['stops'])
            self.assertNotEqual(initial['key'], view['key'])
            self.assertEqual(view['goal_mm'], 1)
            self.assertEqual(view['goal_yaw_rad'], .001)
            self.assertEqual(raw['settings']['nav_tuning']['graceful_slowdown_m'], .5)
            self.assertEqual(draft.navigation_options()['graceful_slowdown_m'], .32)
            preview = self.store.navigation_preview(draft, explain=True)
            self.assertEqual(preview['planar_overrides']['graceful_slowdown_m'], .5)
            target = list(ProjectField(packet, robot).goal)
            endpoint = [*target[:2], turn['gate'][2]]
            note = dict(requested_yaw_rad=turn['gate'][2], endpoint=endpoint, control_yaw_rad=target[2])
            trace = dict(goal=target, controller_turn=note, plan=[target[:2]], planner_endpoint_m=target[:2],
                         planner_endpoint_yaw_rad=endpoint[2])
            verify_controller_turn(trace, packet, robot, True)
            for invalid in (dict(trace, precision={}), dict(trace, native_target_passed=True),
                            dict(trace, plan=[[5., 1.6]]), dict(trace, controller_turn=None),
                            dict(trace, controller_turn=dict(note, control_yaw_rad=target[2]+.1))):
                with self.assertRaises(ValueError):
                    verify_controller_turn(invalid, packet, robot, True)
            for delta, yaw in ((.00051, 0), (0., .01)):
                changed = [target[0]+delta, target[1], endpoint[2]+yaw]
                bad = dict(trace, plan=[changed[:2]], planner_endpoint_m=changed[:2],
                           planner_endpoint_yaw_rad=changed[2], controller_turn=dict(note, endpoint=changed))
                with self.assertRaises(ValueError):
                    verify_controller_turn(bad, packet, robot, True)
        from dataclasses import replace
        self.assertEqual(draft.planar_options(replace(model, linear_accel=.25))['graceful_slowdown_m'], 1.)
        with self.assertRaisesRegex(ValueError, '减速半径超过'):
            draft.planar_options(replace(model, linear_accel=.05))
        draft.nav_tuning['graceful_slowdown_m'] = .75
        self.assertEqual(draft.planar_options(model)['graceful_slowdown_m'], .75)
        draft.nav_tuning['graceful_slowdown_m'] = preset['nav_tuning']['graceful_slowdown_m']
        draft.hybrid_approach = 'reserve'
        reserved = compile_project(self.store, draft)[0]
        self.assertNotIn('controller_turn', reserved)
        self.assertEqual(reserved['arrival_mm'], initial['arrival_mm'])
        self.assertEqual(reserved['goal_mm'], .005)
        draft.hybrid_approach = None
        self.assertEqual(compile_project(self.store, draft)[0]['key'], initial['key'])

    def test_local_grid_warning_uses_actual_margin_and_resolution(self):
        draft = self.template['draft']
        draft.single_goal, draft.precision_stop = True, True
        draft.goal = [1.886212727039963, 3.816820693123827, math.radians(120)]
        draft.nav_tuning = dict(local_resolution_m=.05)
        summary = compile_project(self.store, draft)[0]
        risk = summary['local_grid_risk']
        self.assertTrue(risk['can_match'])
        self.assertLess(risk['spare_m'], .01)
        self.assertGreaterEqual(risk['spare_m'], 0.)
        draft.nav_tuning['local_resolution_m'] = summary['resolution']
        self.assertNotIn('local_grid_risk', compile_project(self.store, draft)[0])

    def test_random_heading_option_preserves_path_checker_and_strict_floor(self):
        from studio.slice_matrix import hybrid_handoff
        from vehicle_core.nav_config import point_strategies
        d = self.template['new_project']
        d.planner, d.controller = 'smac', 'graceful'
        d.precision_stop = d.single_goal = True
        strategy = next(s for s in point_strategies(MODELS['differential'])
                        if s['planner'] == 'smac' and s['controller'] == 'graceful')
        d.nav_tuning = dict(strategy['nav_tuning'], local_resolution_m=.025)
        self.assertEqual(compile_project(self.store, d)[0]['goal_mm'], 3.)
        old = compile_project(self.store, d, _axis_v1_replay=True)[0]
        self.assertEqual(old['goal_mm'], .005)
        d.nav_tuning.update(hybrid_handoff(strategy))
        new = compile_project(self.store, d)[0]
        self.assertEqual(old['goal_mm'], new['goal_mm'])
        self.assertAlmostEqual(old['goal_yaw_rad'], new['goal_yaw_rad'])
        d.nav_tuning['path_xy_reserve_m'] += 1.e-8
        with self.assertRaisesRegex(ValueError, '最小收敛阈值'):
            compile_project(self.store, d)

    def test_pair_replay_and_continuous_positions(self):
        from studio.point_goals import sample_pair
        probe = Probe(self.store, self.template['new_project'], sampling_start=True)
        for kind in ('any', 'open', 'near', 'turn', 'behind'):
            pair = sample_pair(probe, 134, None, kind, continuous=True)
            self.assertEqual(pair, sample_pair(probe, 134, None, kind, continuous=True))
            start, goal = (Pose(*pair[k]) for k in ('start', 'goal'))
            for pose in (start, goal):
                self.assertTrue(probe.grid.footprint_free(pose, probe.model, probe.margin))
                cell_x = (pose.x - probe.grid.origin[0])/probe.grid.resolution
                self.assertGreater(abs(cell_x % 1 - .5), 1e-9)
            relative = start.inverse().compose(goal)
            if kind == 'turn':
                self.assertGreaterEqual(abs(relative.yaw), math.pi/2)
            if kind == 'behind':
                self.assertLess(relative.x, 0)
        legacy = sample_pair(probe, 134, None)
        self.assertAlmostEqual(((legacy['goal'][0]-probe.grid.origin[0])/probe.grid.resolution) % 1, .5)

    def test_quantisation_budget_uses_global_grid_and_keeps_path_checker(self):
        from studio.point_goals import point_candidate
        from vehicle_core.nav_config import GOAL_XY_M, GOAL_YAW_RAD
        m = MODELS['dual_steer']
        for grid, xy, yaw in ((.01, .015, .232), (.025, .036, .071), (.05, .071, .232)):
            for planner, key, allowance, original in (
                    ('smac', 'xy', xy, GOAL_XY_M), ('lattice', 'yaw', yaw, GOAL_YAW_RAD)):
                unit = 'm' if key == 'xy' else 'rad'
                field = f'goal_{key}_{unit}'
                delta = point_candidate(m, planner, 'nmpc', True, {}, resolution=grid)['changes']
                self.assertEqual(delta[f'path_{key}_reserve_{unit}'], allowance)
                self.assertAlmostEqual(delta[field]-allowance, original)
                self.assertIsNone(point_candidate(m, planner, 'nmpc', False, {}, resolution=grid))
                self.assertIsNone(point_candidate(m, planner, 'nmpc', True, {field: .002}, resolution=grid))

    def test_constrained_start_trial_preserves_ordinary_starts_and_manual_overrides(self):
        from studio.point_goals import point_candidate
        from studio.slice_matrix import configure_trial, apply_trial_options
        d = self.template['new_project']
        configure_trial(d, 'navfn', 'graceful', True, False, False)
        d.align_before_goal = True
        original = dict(d.nav_tuning)
        world = Probe(self.store, d)
        with patch('studio.slice_matrix.initial_turn_conflicts', return_value={}):
            self.assertIn('沿用', apply_trial_options(d, world, True, {}))
            self.assertEqual(d.nav_tuning, original)
        with patch('studio.slice_matrix.initial_turn_conflicts', return_value={'clockwise': 2}):
            self.assertIn('起点转向受限', apply_trial_options(d, world, True, {}))
            self.assertEqual(d.nav_tuning, original | dict(graceful_initial_yaw=3.14, graceful_max_m=.75))
        for override in ({'graceful_initial_yaw': .8}, {'graceful_max_m': .8}):
            self.assertIsNone(point_candidate(world.model, 'navfn', 'graceful', True, original | override,
                                              align_before_goal=True, start_conflicts={'clockwise': 2}))

    def test_point_alignment_contract_and_fallback(self):
        from studio.slice_matrix import configure_trial
        d = self.template['new_project']
        d.goal, d.single_goal = [7., 1.6, 0.], True
        configure_trial(d, 'navfn', 'graceful', True, False, False)
        old, plain, _ = compile_project(self.store, d)
        d.align_before_goal = True
        aligned, packet, _ = compile_project(self.store, d)
        self.assertEqual(aligned['point_alignment'], 'clear')
        self.assertEqual(packet['entries'], [])
        self.assertNotEqual(old['key'], aligned['key'])
        self.assertEqual(plain['stops'], packet['stops'])
        self.assertEqual(plain['settings'], packet['settings'])
        d.straighten_pivot = True
        self.assertNotIn('straighten_pivot', compile_project(self.store, d)[1])
        with self.assertRaisesRegex(ValueError, '提前对正'):
            compile_project(self.store, d.model_copy(update=dict(align_before_goal=False)))
        for changes in [dict(precision_stop=False), dict(controller='dwb'), dict(planner='smac')]:
            with self.assertRaisesRegex(ValueError, '提前对正'):
                compile_project(self.store, d.model_copy(update=changes))
        with self.assertRaisesRegex(ValueError, '提前对正'):
            compile_project(self.store, d, fleet_member=True)

    def test_reverse_access_and_off_axis_handoff_at_wall(self):
        from studio.planar import project_leg
        from studio.planar_evidence import verify_point_alignment
        from studio.point_goals import forward_access, sample_pair
        from studio.slice_matrix import configure_trial
        from tools.planar_field import precision_trial
        from tools.planar_project import ProjectField
        from vehicle_core.drive import PrecisionApproach
        draft = self.template['new_project']
        draft.model, draft.single_goal = 'differential', True
        configure_trial(draft, 'smac', 'graceful', False, False, False)
        world = Probe(self.store, draft, sampling_start=True)
        pair = sample_pair(world, 14, None, 'near', continuous=True)
        draft.start, draft.goal = pair['start'], pair['goal']
        before, original, _ = compile_project(self.store, draft)
        self.assertEqual(before['forward_access'], dict(start_short=False, goal_short=True,
                                                       reverse_m=.125, can_try_reverse=True))
        self.assertNotIn('approach_advice', before)
        self.assertFalse(original['precision_stop'])
        model = world.model
        start = Pose(.53, 2., math.pi)
        from vehicle_core.course import Grid
        flat = Grid(160, 160, .025, [0., 0., 0.], bytes([1])*160**2)
        access = forward_access(flat, model, start, Pose(2., 2., 0.), .1)
        self.assertTrue(access['start_short'] and access['can_try_reverse'])
        self.assertFalse(access['goal_short'])
        self.assertIsNone(forward_access(flat, model, Pose(.1, 2., 0.), start, .1))
        for controller in ('mppi', 'dwb'):
            configure_trial(draft, 'navfn', controller, True, False, False)
            draft.align_before_goal = True
            view, payload, _ = compile_project(self.store, draft)
            self.assertEqual(payload['stops'], original['stops'])
            self.assertEqual(payload['start'], original['start'])
            self.assertEqual(view['static_clearance_m'], .1)
            self.assertEqual(view['point_alignment'], 'reverse')
            self.assertEqual(payload['pivot_handoff_m'], payload['settings']['nav_tuning']['goal_xy_m'])
            self.assertEqual(-payload['entries'][0]['back_m'], before['forward_access']['reverse_m'])
            packet = project_leg(payload, view['key'], 0)
            from vehicle_core.course import turn_space
            radius = max(math.hypot(abs(x)+.1, abs(y)+.1) for x, y in model.footprint)
            pivot = model.base(Pose(*packet['entry']['gate']))
            self.assertTrue(turn_space(world.grid, pivot, radius + .1))
            field = ProjectField(packet, model)
            pose = Pose(*field.goal).compose(Pose(.004, -.005, -.145))
            fine = precision_trial(field, model, pose)
            self.assertTrue(fine['passed'], fine['failure'])
            self.assertEqual(fine['samples'][-1][3], 'reverse_insert')
            self.assertTrue(all(field.pose_free(Pose(*s[:3])) for s in fine['samples']))
            self.assertLessEqual(fine['center_error_m'], .00001)
            self.assertLessEqual(abs(fine['yaw_error_rad']), math.radians(.01))
            self.assertGreaterEqual(fine['hold_s'], .5)
            trace = dict(precision=fine, goal=list(field.goal), entry=packet['entry'])
            verify_point_alignment(trace, packet, model, True)
            with self.assertRaisesRegex(ValueError, '转身预留'):
                verify_point_alignment(trace, dict(packet, pivot_handoff_m=.025), model, True)
            with self.assertRaises(ValueError):
                verify_point_alignment(trace, dict(packet, straighten_pivot='sharp-v1'), model, True)
            with self.assertRaisesRegex(ValueError, '提前对正'):
                compile_project(self.store, draft.model_copy(update=dict(straighten_pivot=True)))
        with self.assertRaises(ValueError):
            PrecisionApproach(model, pose, station=True, gate=True, free_pivot=True, pose_free=field.pose_free)

    def test_point_axis_sweep_and_measured_stroke_in_both_directions(self):
        import base64
        import zlib
        from copy import deepcopy
        from studio.point_goals import point_entry, turn_space
        from studio.planar_evidence import verify_point_alignment
        from tools.planar_field import precision_trial
        from tools.planar_project import ProjectField
        from vehicle_core.course import Grid
        model = MODELS['mecanum']
        start = Pose(2., 2., 0.)
        grid = Grid(160, 160, .025, [0., 0., 0.], bytes([1])*160**2)
        self.assertFalse(turn_space(grid, start, 2.))
        cells = bytearray(grid.data)
        cells[80*160+90] = 0
        unknown = Grid(160, 160, .025, grid.origin, bytes(cells))
        self.assertFalse(turn_space(unknown, start, .25))
        self.assertTrue(turn_space(unknown, start, .249))
        self.assertEqual(point_entry(grid, model, Pose(.55, 2., math.pi/2), .1, start),
                         ('unavailable', None))
        for x, status, phase in [(.55, 'reverse', 'reverse_insert'), (3.45, 'forward', 'insert')]:
            goal = Pose(x, 2., 0.)
            actual, gate = point_entry(grid, model, goal, .1, start)
            self.assertEqual(actual, status)
            packet = dict(target=[x, 2., 0.], start=[2., 2., 0.], entry=gate, point_alignment=status,
                          settings=dict(clearance_m=dict(static=.1), navigation=dict(planner='navfn', controller='graceful')),
                          precision_stop=True, station=False, width=grid.width, height=grid.height, origin=grid.origin,
                          resolution=grid.resolution, cells=base64.b64encode(zlib.compress(grid.data)).decode())
            field = ProjectField(packet, model)
            fine = precision_trial(field, model, Pose(*field.goal), allow_side=False, tolerance=(5e-6, 4e-5))
            self.assertTrue(fine['passed'], fine['failure'])
            self.assertEqual(fine['samples'][-1][3], phase)
            self.assertLessEqual(fine['center_error_m'], 5e-6)
            trace = dict(precision=fine, goal=list(field.goal), entry=gate)
            verify_point_alignment(trace, packet, model, True)
            for key, value in [('gate_error_m', .001), ('corrected', False), ('samples', [])]:
                with self.assertRaises(ValueError):
                    verify_point_alignment(dict(trace, precision=dict(fine, **{key:value})), packet, model, True)
            wrong = deepcopy(trace)
            wrong['precision']['samples'][-2][1] += .01
            with self.assertRaisesRegex(ValueError, '入位'):
                verify_point_alignment(wrong, packet, model, True)
            with self.assertRaises(ValueError):
                verify_point_alignment(trace, dict(packet, point_alignment='clear'), model, False)

    def test_failed_alignment_reports_original_target_separately(self):
        from studio.planar_evidence import gate_destination_error
        model = MODELS['differential']
        pose = Pose(4., 2., math.pi)
        base = model.base(pose)
        packet = dict(entry=dict(gate=[pose.x, pose.y, pose.yaw]), target=[4.45,2.,-math.pi])
        trace = dict(plan=[[3.,2.],[4.,2.]], samples=[[1.,base.x,base.y,base.yaw]])
        error = gate_destination_error(trace, packet, model)
        self.assertAlmostEqual(error['center_error_m'], .45)
        self.assertAlmostEqual(error['yaw_error_rad'], 0.)
        self.assertIsNone(gate_destination_error(dict(trace, plan=[]), packet, model))
        self.assertIsNone(gate_destination_error(dict(trace, direction_audit=dict(
            violation=dict(stage='plan'))), packet, model))

    def test_pivot_chord_requires_entire_swept_disk_and_keeps_navfn_endpoint(self):
        from studio.planar import project_leg
        from studio.planar_evidence import verify_grid_link
        from studio.slice_matrix import configure_trial
        from tools.planar_project import ProjectField, pivot_chord
        d = self.template['new_project']
        d.goal, d.single_goal = [7., 1.6, 0.], True
        configure_trial(d, 'navfn', 'graceful', True, False, False)
        summary, payload, _ = compile_project(self.store, d)
        packet = project_leg(payload, summary['key'], 0)
        packet.update(straighten_pivot='sharp-v1', entry=dict(gate=d.goal, strategy='point_axis'))
        model = MODELS['differential']
        field = ProjectField(packet, model)
        x,y,yaw = field.goal
        end = list(field.goal)
        tail = [[x-.08,y],[x-.005,y+.01],[x,y]]
        # A mild turn or a final leg longer than a cell must not be replaced.
        self.assertIsNone(pivot_chord(field, end, [tail[0],[x-.015,y+.005],[x,y]]))
        self.assertIsNone(pivot_chord(field, end, [[x-.04,y],[x-.005,y+.027],[x,y]]))
        self.assertAlmostEqual(pivot_chord(field, end, tail), .08)
        for invalid in ([x-.01,y,yaw], [x,y,yaw+.2], [x,y,math.nan]):
            self.assertIsNone(pivot_chord(field, invalid, tail))
        self.assertIsNone(pivot_chord(field, end, [[x-.08,y],[x+.02,y+.01],[x,y]]))
        self.assertIsNone(pivot_chord(field, end, [tail[0],tail[-1]]))
        link = dict(index=1, original_tail=tail, endpoint=end, length_m=.08)
        plan = [[x-.14,y],tail[0],[x-.000005,y],tail[-1]]
        trace = dict(plan=plan, pivot_chord=link, planner_endpoint_m=end[:2], planner_endpoint_yaw_rad=yaw)
        verify_grid_link(trace, packet, model, True)
        with self.assertRaises(ValueError):
            verify_grid_link(trace, dict(packet, straighten_pivot=False), model, True)
        with self.assertRaises(ValueError):
            verify_grid_link(dict(trace, plan=[*plan[:-1],[x+.001,y]]), packet, model, True)
        with patch('vehicle_core.course.turn_space', side_effect=[True]*20+[False]) as probe:
            self.assertIsNone(pivot_chord(field, end, tail))
            self.assertEqual(probe.call_count, 21)
        with patch('vehicle_core.course.turn_space', return_value=False):
            with self.assertRaises(ValueError):
                verify_grid_link(trace, packet, model, True)
            del link['length_m']
            with self.assertRaises(ValueError):
                verify_grid_link(trace, packet, model, True)
            verify_grid_link(dict(trace, plan=[plan[0],*tail]), packet, model, True)

    def test_initial_turn_detects_conflict_about_axle_without_moving_start(self):
        from studio.point_goals import initial_turn_conflicts
        model = MODELS['differential']
        start = Pose(2., 3., math.pi)
        pivot = model.base(start)
        field = unittest.mock.Mock()

        def check(center, chassis, margin):
            self.assertIs(chassis, model)
            self.assertEqual(margin, .1)
            base = model.base(center)
            self.assertAlmostEqual(base.x, pivot.x, places=12)
            self.assertAlmostEqual(base.y, pivot.y, places=12)
            turn = math.degrees(math.remainder(center.yaw-start.yaw, math.tau))
            return -2.5 < turn < 8.5

        field.footprint_free.side_effect = check
        self.assertEqual(initial_turn_conflicts(field, model, start, .1),
                         dict(clockwise=3, counterclockwise=9))
        field.footprint_free.side_effect = None
        for free in (True, False):
            field.footprint_free.return_value = free
            self.assertEqual(initial_turn_conflicts(field, model, start, .1), {})

    def test_link_grid_goal_is_bounded_and_independently_rechecked(self):
        from studio.planar import project_leg
        from studio.planar_evidence import verify_grid_link
        from tools.planar_project import ProjectField, grid_link
        d = self.template['new_project']
        d.planner, d.controller = 'smac2d', 'dwb'
        d.precision_stop, d.single_goal = False, True
        d.goal = [7., 1.6, 0.]
        old = compile_project(self.store, d)[0]
        d.link_grid_goal = True
        summary, payload, _ = compile_project(self.store, d)
        self.assertNotEqual(summary['key'], old['key'])
        packet = project_leg(payload, summary['key'], 0)
        model = MODELS['differential']
        field = ProjectField(packet, model)
        x, y, yaw = field.goal
        end = [x-.02, y, yaw]
        anchor = [x-.09, y]
        length = grid_link(field, end, anchor)
        self.assertAlmostEqual(length, .09)
        for bad in ([x-.026, y, yaw], [x, y, yaw+.1], [math.inf,y,yaw]):
            with self.assertRaises(ValueError):
                grid_link(field, bad, anchor)
        with patch.object(type(field.map), 'footprint_free', side_effect=[True, True, False]):
            with self.assertRaisesRegex(ValueError, '净距'):
                grid_link(field, end, anchor)
        link = dict(index=1, original_tail=[anchor, end[:2]], length_m=length, endpoint=end)
        trace = dict(grid_link=link, planner_endpoint_m=end[:2], planner_endpoint_yaw_rad=yaw,
                     plan=[[x-.12,y], anchor, [x-.001,y], [x,y]])
        verify_grid_link(trace, packet, model, True)
        for wrong in (dict(trace, plan=trace['plan'][:-1]), dict(trace, grid_link={}),
                      dict(trace, grid_link=dict(link, length_m=length+.001)),
                      dict(trace, grid_link=dict(link, original_tail=[anchor, [x-.2,y], end[:2]])),
                      dict(trace, planner_endpoint_m=[x,y])):
            with self.assertRaises(ValueError):
                verify_grid_link(wrong, packet, model, True)
        with self.assertRaises(ValueError):
            verify_grid_link(trace, dict(packet, link_grid_goal=False), model, True)
        for planner, precision in [('smac2d',True), ('navfn',False)]:
            d.planner, d.precision_stop = planner, precision
            with self.assertRaisesRegex(ValueError, '补齐栅格末段'):
                compile_project(self.store, d)

    def test_failure_stage_keeps_heartbeat_and_grid_rejection_separate(self):
        from studio.slice_matrix import failure_stage
        row = dict(passed=False, failures=['Simulator missed heartbeat: 270 ms'], precision_started=False,
                   nav2_action_succeeded=False)
        trace = dict(plan=[[1.,1.],[2.,2.]])
        self.assertEqual(failure_stage(row, trace), 'heartbeat')
        row['failures'] = ['no safe segment']
        self.assertEqual(failure_stage(row, dict(trace, grid_link={})), 'grid_link')
        self.assertEqual(failure_stage(row, trace), 'tracking')
        self.assertEqual(failure_stage(row, {}), 'planning')

    def test_manual_motion_all_designs_and_sequence(self):
        for name in ('differential','mecanum','orthogonal_omni','dual_steer'):
            draft = self.template['new_project'].model_copy(update=dict(model=name,missing_goal=True))
            probe = Probe(self.store,draft)
            with self.assertRaises(ValueError):
                probe.step(Keys(sequence=2))
            if not probe.model.holonomic:
                with self.assertRaises(ValueError):
                    probe.step(Keys(sequence=1,side=1))
            for i in range(1,15):
                frame = probe.step(Keys(sequence=i,ticks=6,forward=1))
            self.assertGreater(frame['distance'],.05)
            self.assertEqual(probe.step(Keys(sequence=15,stop=True))['twist'],(0.,0.,0.))
            zero = probe.step(Keys(sequence=16,reset=True))
            self.assertEqual(zero['distance'],0.)
            self.assertAlmostEqual(zero['center'][0],draft.start[0])
            if name in ('mecanum','orthogonal_omni'):
                self.assertGreater(probe.step(Keys(sequence=17,side=1,ticks=6))['twist'][1],0.)

    def test_block_and_reverse_without_penetrating_keepout(self):
        d = self.template['new_project']
        d.keepouts = [(6.,2.6,9.,2.7)]
        p = Probe(self.store,d)
        for i in range(1,60):
            r = p.step(Keys(sequence=i,ticks=6,forward=1,speed=1.))
            self.assertTrue(p.grid.footprint_free(Pose(*r['center']),p.model,.1))
            if r['blocked']:
                break
        self.assertEqual(r['blocked'],'外扩净距不足')
        self.assertEqual(r['twist'], (0.,0.,0.))
        back = p.step(Keys(sequence=i+1,forward=-1,ticks=6))
        self.assertLess(back['center'][1],r['center'][1])

    def test_metric_y_up_floor_void_thin_wall_solid_and_overhang(self):
        from pxr import Usd, UsdGeom, Gf
        path = self.home/'fixture.usda'
        stage = Usd.Stage.CreateNew(str(path))
        UsdGeom.SetStageMetersPerUnit(stage, .01)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
        def box(name,position,size):
            cube=UsdGeom.Cube.Define(stage,'/'+name)
            cube.CreateSizeAttr(1.)
            cube.AddTranslateOp().Set(Gf.Vec3d(*position))
            cube.AddScaleOp().Set(Gf.Vec3f(*size))
        box('floor',(0,-5,0),(400,10,300))
        box('wall',(-60,90,50),(.1,180,24))
        box('cabinet',(65,100,0),(32,200,40))
        box('overhead',(0,180,0),(40,10,40))
        stage.GetRootLayer().Save()
        def cut(top):
            cfg = Slice(top_m=top, bounds=(-2,-2,2,2)).model_dump(mode='json')
            result=project(path,self.home,cfg)
            self.assertEqual(result['up'],'Y')
            grid=load_grid(self.home/'map.yaml',self.home/'map.png')
            return lambda x,y: grid.at(math.floor((x+2)/.025),math.floor((y+2)/.025))
        cell=cut(1.)
        self.assertEqual(cell(0.,0.),0)
        self.assertEqual(cell(-.6,-.5),100)
        self.assertEqual(cell(-.6,.5),0)
        self.assertEqual(cell(.65,0.),100)
        self.assertEqual(cell(0.,1.8),-1)
        self.assertEqual(cut(2.)(0.,0.),100)
        UsdGeom.PointInstancer.Define(stage,'/instances')
        stage.GetRootLayer().Save()
        with self.assertRaisesRegex(ValueError,'PointInstancer'):
            cut(1.)

    def test_invalid_bounds_and_unsafe_inputs(self):
        for cfg in (dict(bottom_m=.1,top_m=.05),dict(grid_mm=0),dict(floor_m=float('nan')),
                    dict(bounds=(0.,0.,-1.,1.)),dict(path='unapproved')):
            with self.assertRaises(ValidationError):
                Slice(**cfg)
        for keys in (dict(ticks=7),dict(side=2),dict(speed=1.01),dict(forward=True)):
            with self.assertRaises(ValidationError):
                Keys(sequence=1,**keys)


class SliceApiTests(unittest.IsolatedAsyncioTestCase):
    async def test_disconnected_conversion_releases_worker(self):
        import asyncio
        import sys
        from unittest.mock import AsyncMock
        from fastapi import HTTPException
        from studio.usd_library import communicate_usd

        request = AsyncMock()
        request.is_disconnected.return_value = True
        proc = await asyncio.create_subprocess_exec(
            sys.executable, '-c', 'import time; time.sleep(30)', stdin=asyncio.subprocess.PIPE)
        try:
            with self.assertRaises(HTTPException) as error:
                await asyncio.wait_for(communicate_usd(proc, b'{}', request), timeout=4)
            self.assertEqual(error.exception.status_code, 499)
            self.assertIsNotNone(proc.returncode)
        finally:
            if proc.returncode is None:
                proc.kill()
                await proc.wait()

    async def test_explicit_cancel_during_map_preparation_prevents_publication(self):
        import asyncio
        from threading import Event
        from uuid import uuid4
        from studio.usd_slice import prepare_map

        with tempfile.TemporaryDirectory() as tmp:
            home = await to_thread(Path(tmp).resolve)
            transport = httpx.ASGITransport(app=create_app(home, home/'runs', [FAB]))
            async with httpx.AsyncClient(transport=transport, base_url='http://127.0.0.1',
                                        headers={'X-MRP-Studio': '1'}) as client:
                before = (await client.get('/api/start')).json()['templates']
                src = next(t['draft']['source'] for t in before if t['synthetic'])
                ready, release = Event(), Event()
                def pause(*args):
                    prepare_map(*args)
                    ready.set()
                    release.wait(10)

                token = str(uuid4())
                url = f'/api/slices/{token}/cancel'
                with patch('studio.usd_slice.prepare_map', side_effect=pause):
                    task = asyncio.create_task(client.post(f'/api/usd/{src}/slice?job={token}', json={}))
                    try:
                        self.assertTrue(await asyncio.to_thread(ready.wait, 10))
                        self.assertTrue((await client.post(url, json={})).json()['pending'])
                    finally:
                        release.set()
                    self.assertEqual((await task).status_code, 499)
                self.assertFalse((await client.post(url, json={})).json()['pending'])
                self.assertEqual(list((home/'slices').iterdir()), [])
                self.assertEqual((await client.get('/api/start')).json()['templates'], before)

    async def test_cut_archive_reload_sample_and_drive(self):
        with tempfile.TemporaryDirectory() as tmp:
            home = await to_thread(Path(tmp).resolve)
            client=httpx.AsyncClient(transport=httpx.ASGITransport(app=create_app(home,home/'runs', [FAB])),
                base_url='http://127.0.0.1',headers={'X-MRP-Studio':'1'})
            async with client:
                async def post(endpoint,data):
                    res=await client.post('/api/'+endpoint,json=data)
                    self.assertEqual(res.status_code,200,res.text[:300])
                    return res.json()
                template=(await client.get('/api/start')).json()['templates'][0]
                result=await post('usd/'+template['draft']['source']+'/slice',{'geometry':'collision'})
                d=result['draft']
                key=d['source']
                self.assertEqual((result['slice']['width'],result['slice']['height']),(599,280))
                self.assertTrue(key.startswith('slice-'))
                # The continuous FAB floor must have no diagonal seams after
                # union with the coplanar undersides of walls and equipment.
                self.assertEqual(result['slice']['unknown'],0)
                # The export must agree with the draft even if stale files
                # from a prior Studio version are still in this directory.
                folder = home/'slices'/key.removeprefix('slice-')
                (folder/'map.zip').write_bytes(b'stale archive')
                (folder/'slice.json').write_text('{}')
                raw=(await client.get('/api/slices/'+key+'/map.zip')).raise_for_status().content
                with ZipFile(io.BytesIO(raw)) as z:
                    self.assertIsNone(z.testzip())
                    self.assertEqual(set(z.namelist()),{'slice.json','map.yaml','map.png'})
                    self.assertEqual(json.loads(z.read('slice.json')),result['slice'])
                    for file in ('map.yaml', 'map.png'):
                        self.assertEqual(z.read(file), (folder/file).read_bytes())
                d['start']=[7.485,1.6,math.pi/2]
                a=await post('planar/random-goal?seed=81',d)
                self.assertEqual(a,await post('planar/random-goal?seed=81',d))
                d['goal']=a['goal']
                self.assertTrue((await post('planar/preview',d))['key'])
                session=await post('manual',dict(d,missing_goal=True))
                route='manual/'+session['key']
                self.assertGreater((await post(route,{'sequence':1,'forward':1}))['distance'],0.)
                with patch('studio.manual.monotonic',return_value=1e15):
                    self.assertGreaterEqual((await client.post('/api/'+route,json={'sequence':2})).status_code,400)
                await post(route+'/close',{})
                self.assertEqual((await client.get('/api/start')).json()['projects'],[])
                store=Projects(home,home/'runs',[FAB])
                self.assertEqual(store.template(key)['slice'],result['slice'])
                small=await post('usd/'+template['draft']['source']+'/slice',{'bottom_m':.325,'top_m':.375})
                reloaded=Projects(home,home/'runs',[FAB])
                with self.assertRaisesRegex(ValueError,'未覆盖车辆高度'):
                    Probe(reloaded,reloaded.template(small['draft']['source'])['draft'])
                (store.sources[key][0].parent/'map.png').write_bytes(b'changed')
                with self.assertRaisesRegex(ValueError,'切片已变更'):
                    store.source(key)
                self.assertGreaterEqual((await client.get('/api/slices/'+key+'/map.zip')).status_code,400)
