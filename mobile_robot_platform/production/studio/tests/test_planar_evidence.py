"""Offline trace acceptance and CLI selection. No ROS nodes are started."""
import json
from pathlib import Path
import sys
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import httpx

from studio.server import create_app
from studio.projects import FAB
from studio.planar_evidence import verify_graceful
from tools.nav2_planar import configure_travel
from tools import planar_matrix as matrix
from vehicle_core.model import MODELS
from vehicle_core.nav_config import graceful_profile, planner_parameters


class PlanarEvidence(unittest.TestCase):
    def setUp(self):
        home = tempfile.TemporaryDirectory()
        self.addCleanup(home.cleanup)
        self.root = Path(home.name)

    def trace(self, controller='nmpc', planner='lattice'):
        model = 'dual_steer'
        observed = {'planner_server.GridBased.plugin': planner_parameters(MODELS[model], {'planner': planner})['plugin'],
                    'controller_server.FollowPath.plugin': matrix.CONTROLLERS[controller]}
        if controller == 'nmpc':
            observed['controller_server.FollowPath.cruise_plugin'] = matrix.CONTROLLERS['mppi']
        return dict(model=model, planner=planner, controller=controller, tuning={}, scene='straight',
                    navigation_readback=dict(status='matched', observed=observed), navigation_passed=True,
                    navigation_outcome=dict(center_error_m=0., yaw_error_rad=0., terminal_active=False),
                    native_target_passed=True, failures=[], hold_s=.5, samples=[[1.]], final_error_m=0., yaw_error_rad=0.,
                    steering=[[0.] * 8] if controller == 'nmpc' else [])

    def row(self, trace):
        path = self.root/'trace.json'
        path.write_text(json.dumps(trace))
        return matrix.result(path, 0, trace['scene'], trace['planner'], trace['controller'], trace['tuning'], model=trace['model'])

    def test_fleet_and_single_accept_the_same_pose_roundoff(self):
        from math import nextafter
        from studio.planar import MOTION_FIELDS, fleet_rows
        from vehicle_core.model import Pose
        model = MODELS['differential']
        start = [6.4625, 3.6125, .8783521867400398]
        base = model.base(Pose(*start))
        settings = dict(navigation=dict(planner='navfn', controller='dwb'), nav_tuning={}, low_rtf=False,
                        clearance_m=dict(vehicle=.05, static=.1))
        member = dict(start=start, target=start, vehicle={}, settings=settings, navigation_identity='settings')
        project = dict(members=[member], disturbance={}, settings=settings)
        trace = dict(robot='robot01', namespace='r1', start_base=[base.x, base.y, nextafter(base.yaw, 0.)],
                     navigation_identity='settings', navigation_readback=dict(status='matched'), peer_beams=0,
                     station=False, project_key='key', destination=start, disturbance={}, static_clearance_m=.1,
                     motion={k:getattr(model,k) for k in MOTION_FIELDS}, low_rtf=False)
        packet = dict(project_key='key', clock_topic='clock', vehicle_margin_m=.05,
                      members=[trace], failures=['tracking'])
        path = self.root/'fleet.json'
        with (patch('studio.planar.verify_fleet_ticks'), patch('vehicle_core.model.load_model', return_value=model),
              patch('studio.planar.result', return_value={'passed':False})):
            path.write_text(json.dumps(packet))
            self.assertEqual(len(fleet_rows(path, 0, project, 'key')), 1)
            trace['start_base'][0] += 1e-8
            path.write_text(json.dumps(packet))
            with self.assertRaisesRegex(ValueError, '预演起点不符'):
                fleet_rows(path, 0, project, 'key')

    def test_fleet_precision_uses_joint_clock_and_real_stopped_samples(self):
        from studio.planar_evidence import verify_fleet_precision, verify_fleet_ticks
        from vehicle_core.course import DT
        frames = [[i*DT, 1., 2., 0., 0., 0., *([0.]*8)] for i in range(1, 32)]
        fine = dict(passed=True, corrected=False, elapsed_s=.5, final_base=[1.,2.,0.],
                    samples=[[1.,2.,0.,'hold'] for _ in range(6)],
                    hold_samples=[[i,1.,2.,0.,0.,0.,0.] for i in range(31)])
        first = dict(samples=frames[:1], fleet_precision_samples=frames[1:], precision=fine)
        second = dict(samples=[s.copy() for s in frames])
        verify_fleet_ticks([first, second])
        verify_fleet_precision(first, True)
        short = [r.copy() for r in frames[1:]]
        short[-1][0] -= .00004
        test = dict(first, channel_hold_ticks=0, fleet_precision_samples=short)
        with self.assertRaisesRegex(ValueError, '共同时间'):
            verify_fleet_precision(test, True)
        test['channel_hold_ticks'] = 2
        short.extend([[i*DT, *frames[-1][1:]] for i in (32,33)])
        verify_fleet_precision(test, True)
        short[-1][4] = .00001
        with self.assertRaisesRegex(ValueError, '共同时间'):
            verify_fleet_precision(test, True)
        with self.assertRaises(ValueError):
            verify_fleet_precision(first, False)
        frames[-2][1] += .001
        with self.assertRaisesRegex(ValueError, '停稳证据'):
            verify_fleet_precision(first, True)
        frames[-1][0] += .001
        with self.assertRaisesRegex(ValueError, '时钟'):
            verify_fleet_ticks([first, second])

    def test_fleet_rechecks_bay_release_and_relative_sweeps_after_early_arrival(self):
        from studio.planar_evidence import verify_fleet_motion
        from vehicle_core.model import Pose
        model = MODELS['differential']
        def parked(name, x):
            return dict(robot=name, start_base=[x,0.,0.], traffic=[], reservation=dict(bay=None),
                        columns=['seconds','x','y','yaw','v','w']+['']*7+['vy'],
                        samples=[[.01,x,0.,0.,0.,0.]+[0.]*8])
        a, b = parked('first', 0.), parked('second', 2.)
        bay = model.center(Pose(2., 0., 0.))
        b.update(reservation=dict(bay=[bay.x,bay.y,0.]), traffic=[dict(event='clear', seconds=.512)],
                 checker=dict(xy_goal_tolerance=.05, yaw_goal_tolerance=.08))
        def verify():
            verify_fleet_motion([a,b], [model,model], .05)
        b['samples'] += [[.01 + .1*i, 2., 0., 0., 0., 0.]+[0.]*8 for i in range(1, 6)]
        verify()
        b['traffic'][0]['seconds'] = .312
        with self.assertRaisesRegex(ValueError, '退让位停稳时间不足'):
            verify()
        b['traffic'][0]['seconds'] = .512
        b['reservation']['bay'][0] += .2
        with self.assertRaisesRegex(ValueError, '退让位放行位置'):
            verify()
        b['reservation']['bay'][0] -= .2
        b['samples'].append([.61, 2., .05, 0., -1., 0.]+[0.]*8)
        with self.assertRaisesRegex(ValueError, '未获放行'):
            verify()
        b['traffic'].append(dict(event='start', seconds=.6))
        with self.assertRaisesRegex(ValueError, '位姿与运动'):
            verify()
        b['samples'][6:] = [[.51 + i*.1, 2.05 - .1*i, 0., 0., -1., 0.]+[0.]*8 for i in range(1, 16)]
        with self.assertRaisesRegex(ValueError, 'blocked relative sweep'):
            verify()

    def test_start_pose_roundoff_is_not_a_different_random_start(self):
        import math
        from studio.planar_evidence import verify_start_pose
        expected = [6.4625, 3.6125000000000003, .8783521867400398]
        verify_start_pose([*expected[:2], .8783521867400399], expected)
        verify_start_pose([0., 0., -math.pi], [0., 0., math.pi])
        for actual in (None, [], expected[:2], [*expected[:2], float('nan')],
                       [*expected[:2], expected[2]+1e-8], [expected[0]+1e-8, *expected[1:]]):
            with self.assertRaisesRegex(ValueError, '预演起点不符'):
                verify_start_pose(actual, expected)

    def test_common_verdict_requires_strict_pose_even_for_task_success(self):
        from studio.planar_evidence import project_verdict
        from vehicle_core.nav_config import POINT_ARRIVAL
        packet = dict(vehicle=dict(model='differential'), arrival_profile=POINT_ARRIVAL,
                      settings=dict(clearance_m=dict(static=.1)))
        trace = dict(static_clearance_m=.1, longest_step=dict(gap_ms=250.),
                     arrival_contract='independent-v1', failures=[],
                     navigation_readback=dict(observed={'local.robot_base_frame':'r1/base'}))
        def score(measured=(.000009, .0001), update=None):
            row = dict(passed=True, failures=[], exit_code=0, plugins_matched=True)
            with (patch('studio.planar_evidence.verify_project_trace', return_value=measured),
                  patch('studio.planar_evidence.verify_fleet_readback')):
                project_verdict(row, dict(trace, **(update or {})), packet)
            self.assertTrue(row['task_passed'] and row['point_comparison_passed'])
            if not update:
                self.assertEqual(row['acceptance']['point_passed'], row['platform_passed'])
            return row['platform_passed']
        self.assertTrue(score())
        self.assertTrue(score((.001, .0001)))
        self.assertTrue(score((0., .001)))
        self.assertFalse(score((.001001, 0.)))
        self.assertFalse(score((0., .01746)))
        for change in (dict(static_clearance_m=.09), dict(longest_step={}),
                       dict(longest_step=dict(gap_ms=250.001)), dict(clearance_failure=True),
                       dict(arrival_contract=None)):
            self.assertFalse(score(update=change))
        with self.assertRaises(ValueError):
            score(update=dict(navigation_readback={}))

    def test_single_point_profile_is_bound_to_original_goal_and_raw_hold(self):
        from math import radians
        from studio.planar_evidence import verify_arrival_samples
        from vehicle_core.model import Pose
        from vehicle_core.nav_config import POINT_ARRIVAL
        model = MODELS['differential']
        packet = dict(target=[0., 0., 0.], precision_stop=False, arrival_profile=POINT_ARRIVAL)

        def trace(distance, angle):
            base = model.base(Pose(distance, 0., radians(angle)))
            return dict(columns=['seconds', 'x', 'y', 'yaw', 'v', 'vy', 'w'], at_success=True,
                        samples=[[i/60, base.x, base.y, base.yaw, 0., 0., 0.] for i in range(31)],
                        elapsed_s=0., settle_s=0., arrival_profile=POINT_ARRIVAL,
                        navigation_outcome=dict(center_error_m=distance, yaw_error_rad=radians(angle)))

        legacy = 'point-3mm-v1'
        verify_arrival_samples(dict(trace(.00299, 2.99), arrival_profile=legacy),
                               dict(packet, arrival_profile=legacy), model)
        good = trace(.00099, .99)
        verify_arrival_samples(good, packet, model)
        for invalid in (trace(.00101, 0), trace(.0, -1.01), dict(good, samples=good['samples'][:-1]),
                        dict(good, arrival_profile=None), dict(good, precision={'passed': True})):
            with self.assertRaises(ValueError):
                verify_arrival_samples(invalid, packet, model)
        for key in ('station', 'entry', 'precision_stop', 'members'):
            with self.assertRaises(ValueError):
                verify_arrival_samples(good, dict(packet, **{key: True}), model)
        # Historical, unversioned runs retain the original strict target.
        with self.assertRaises(ValueError):
            verify_arrival_samples(dict(good, arrival_profile=None), dict(packet, arrival_profile=None), model)

    def test_measured_stop_does_not_regrade_stricter_failure(self):
        from studio.planar_evidence import point_stop_comparison
        from vehicle_core.model import Pose
        model = MODELS['differential']
        pose = model.base(Pose(.002, 0., .04))
        packet = dict(target=[0., 0., 0.], settings=dict(nav_tuning={'goal_xy_m': .000005, 'goal_yaw_rad': .00004}))
        tr = dict(columns=['seconds', 'x', 'y', 'yaw', 'v', 'vy', 'w'], plan=[[0, 0]], at_success=True,
                  samples=[[i/60, pose.x, pose.y, pose.yaw, 0., 0., 0.] for i in range(31)],
                  elapsed_s=0., settle_s=0., navigation_passed=False, failures=['settled pose outside tolerance'])
        self.assertIsNone(point_stop_comparison(tr, packet, model))
        self.assertIsNone(point_stop_comparison(tr, dict(packet, arrival_profile='point-1mm-v2'), model))
        packet['arrival_profile'] = 'point-3mm-v1'
        measured = point_stop_comparison(tr, packet, model)
        self.assertAlmostEqual(measured['center_error_m'], .002)
        self.assertAlmostEqual(measured['yaw_error_rad'], .04)
        self.assertFalse(tr['navigation_passed'])
        for invalid in (dict(tr, samples=tr['samples'][:-1]), dict(tr, plan=[]), dict(tr, at_success=None),
                        dict(tr, failures=['follow_path: 105 status=6'])):
            self.assertIsNone(point_stop_comparison(invalid, packet, model))
        self.assertIsNone(point_stop_comparison(tr, dict(packet, entry={'gate': [0,0,0]}), model))
        self.assertIsNone(point_stop_comparison(tr, dict(packet, target=[0., .01, 0.]), model))

    def test_live_plan_is_sent_once_and_reconstructed_for_fresh_clients(self):
        from tools.planar_worker import live_update
        from studio.planar import live_snapshot
        path = self.root / 'sample.plan.json'
        first, revision = live_update('{"plan_revision":0}', path, None)
        state = live_snapshot({}, json.loads(first))
        self.assertEqual(state['plan'], [])
        path.write_text('{"revision":2, "plan":[[1,2],[3,4]]}')
        self.assertEqual(live_update('{"plan_revision":1}', path, revision), (None, 0))
        new, revision = live_update('{"plan_revision":2}', path, revision)
        state = live_snapshot(state, json.loads(new))
        updated, revision = live_update('{"plan_revision":2,"x":0.1}', path, revision)
        self.assertNotIn('plan', json.loads(updated))
        latest = live_snapshot(state, json.loads(updated))
        self.assertEqual(latest['plan_version'], state['plan_version'])
        self.assertEqual(latest['plan'], [[1,2],[3,4]])
        self.assertEqual(latest['x'], .1)
        # Older workers and fleet snapshots send their entire payload.
        self.assertEqual(live_update('{"members":[]}', path, revision), ('{"members":[]}', 2))
        self.assertNotIn('plan', live_snapshot({}, json.loads(updated)))

    def test_straight_diagnostics_distinguish_heading_from_course(self):
        import math
        model = MODELS['mecanum']
        for yaw, v, vy, heading in [(0., .5, 0., 0.), (math.pi, -.5, 0., 180.),
                                   (math.pi/2, 0., -.5, 90.)]:
            trace = dict(plan=[[0., 0.], [8., 0.]], columns=['seconds','x','y','yaw','v','vy'],
                         samples=[[i*.1, i*.05, .02, yaw, v, vy] for i in range(161)])
            evidence = matrix.straight_plan_metrics(trace, model)
            self.assertAlmostEqual(evidence['heading_p95_deg'], heading)
            self.assertAlmostEqual(evidence['course_p95_deg'], 0.)
            self.assertAlmostEqual(evidence['cross_track_p95_mm'], 20.)
            self.assertEqual(evidence['forward_within_5deg'], int(heading == 0))
            self.assertTrue(evidence['traversed'])
            self.assertEqual(evidence['against_path_m'], 0.)
            if v < 0:
                self.assertGreater(evidence['reverse_m'], 3.9)
        # Plenty of motion inside the middle half, without reaching the far gate.
        shuttle = dict(trace, samples=[[i*.1, 3.+(i%2)*.05, 0., 0., .5 if i%2 else -.5, 0.]
                                       for i in range(201)])
        section = matrix.line_metrics(shuttle, model, (0., 0.), (8., 0.))
        self.assertGreater(section['distance_m'], 9.)
        self.assertFalse(section['traversed'])
        self.assertAlmostEqual(section['against_path_m'], 5.)
        self.assertIsNone(matrix.straight_plan_metrics(shuttle, model))
        self.assertIsNone(matrix.straight_plan_metrics(dict(trace, samples=trace['samples'][:70]), model))
        for plan in ([], [[0.,0.],[1.,0.]], [[0.,0.],[4.,.2],[8.,0.]], [[0.,0.],[5.,0.],[3.,0.],[8.,0.]]):
            self.assertIsNone(matrix.straight_plan_metrics(dict(trace, plan=plan), model))

    def test_endpoint_heading_wrap_and_action_result(self):
        trace = self.trace()
        trace.update(plan=[[1., 2.]], goal=[1., 2., 3.14], planner_endpoint_yaw_rad=-3.14,
                     at_success={'x': 1.}, failures=['settled pose outside tolerance'])
        row = self.row(trace)
        self.assertAlmostEqual(row['planner_endpoint_yaw_error_rad'], .00318530718)
        self.assertTrue(row['nav2_action_succeeded'])
        self.assertFalse(row['passed'])

    def test_nmpc_never_native_and_cannot_hide_centre_miss(self):
        trace = self.trace()
        trace['steering'] = [[i*.05, 0, 0, 0, 0, 0, 0, mode] for i, mode in enumerate([0, 2, 2, 0, 2, 1])]
        row = self.row(trace)
        self.assertTrue(row['passed'], row)
        self.assertFalse(row['native_target_passed'])
        self.assertEqual(row['steering_modes'], dict(nmpc=2, fine=1, fallback=3, takeovers=2))
        trace['navigation_outcome']['center_error_m'] = .000011
        self.assertFalse(self.row(trace)['passed'])

    def test_project_cannot_relax_final_limits_or_omit_nmpc_mode_evidence(self):
        for controller in ('nmpc', 'mppi'):
            trace = dict(self.trace(controller), scene='project', tuning={'goal_xy_m': .05, 'goal_yaw_rad': .12})
            self.assertTrue(self.row(trace)['passed'])
            for field, value in [('center_error_m', .000011), ('yaw_error_rad', .00018)]:
                trace['navigation_outcome'][field] = value
                self.assertFalse(self.row(trace)['passed'])
                trace['navigation_outcome'][field] = 0.
        for steering in ([], [[0.] * 7], [[0.] * 7 + [2]], [[2.] + [0.] * 7]):
            self.assertFalse(self.row(dict(self.trace(), steering=steering))['passed'])

    def test_handoff_uses_base_but_final_acceptance_requires_centre(self):
        trace = dict(self.trace('mppi', 'navfn'), model='differential', scene='project',
                     tuning={'goal_xy_m': .08, 'goal_yaw_rad': .12},
                     precision=dict(passed=True, hold_s=.5, center_error_m=.000006, yaw_error_rad=0.),
                     samples=[[1., 0., -.078, .03, 0., 0.]], goal=[0., 0., 0.],
                     final_error_m=.0816, yaw_error_rad=.03)
        trace['navigation_outcome'].update(center_error_m=.0816, yaw_error_rad=.03)
        path = self.root/'handoff.json'

        def evaluate():
            path.write_text(json.dumps(trace))
            return matrix.result(path, 0, 'project', 'navfn', 'mppi', trace['tuning'],
                                 model='differential', precision=True)

        self.assertTrue(evaluate()['passed'])
        trace['entry'] = dict(strategy='point_axis')
        self.assertTrue(evaluate()['passed'])
        self.assertFalse(matrix.point_handoff(dict(trace, station=True)))
        self.assertFalse(matrix.point_handoff(dict(trace, entry=dict(strategy='normal'))))
        trace['samples'][0][2] = -.081
        self.assertFalse(evaluate()['passed'])
        trace['samples'][0][2] = -.078
        trace['precision']['center_error_m'] = .000011
        self.assertFalse(evaluate()['passed'])

    def test_precision_stage_cannot_use_relaxed_project_tolerance(self):
        trace = dict(self.trace(), scene='project', tuning={'goal_xy_m': .05, 'goal_yaw_rad': .12},
                     goal=[0., 0., 0.], samples=[[i/60, 0., 0., 0., 0., 0.] for i in range(31)],
                     precision=dict(passed=True, hold_s=.5, center_error_m=.000011, yaw_error_rad=0.))
        path = self.root/'precision.json'
        path.write_text(json.dumps(trace))
        row = matrix.result(path, 0, 'project', 'lattice', 'nmpc', trace['tuning'], model='dual_steer', precision=True)
        self.assertFalse(row['passed'])
        self.assertIn('Project final centre', row['failures'][0])
        trace['precision']['center_error_m'] = .000009
        path.write_text(json.dumps(trace))
        self.assertTrue(matrix.result(path, 0, 'project', 'lattice', 'nmpc', trace['tuning'],
                                      model='dual_steer', precision=True)['passed'])
        del trace['goal']
        path.write_text(json.dumps(trace))
        missing = matrix.result(path, 0, 'project', 'lattice', 'nmpc', trace['tuning'],
                                model='dual_steer', precision=True)
        self.assertFalse(missing['passed'])
        self.assertIn('Missing base pose', missing['failures'][0])

    def test_missing_and_mismatched_plugins_fail_closed(self):
        for key in ('planner_server.GridBased.plugin', 'controller_server.FollowPath.plugin',
                    'controller_server.FollowPath.cruise_plugin'):
            trace = self.trace()
            trace['navigation_readback']['observed'].pop(key)
            self.assertFalse(self.row(trace)['passed'], key)
        trace = self.trace('mppi', 'navfn')
        self.assertTrue(self.row(trace)['native_target_passed'])
        trace['navigation_readback']['observed']['controller_server.FollowPath.plugin'] = matrix.CONTROLLERS['nmpc']
        self.assertFalse(self.row(trace)['native_target_passed'])

    def test_selection_history_is_independent_of_fallback(self):
        trace = self.trace()
        trace.update(travel_changes=[dict(seconds=0., controller='FollowPath', reason='start'),
                                     dict(seconds=1., controller='Maneuver', reason='bend')], peak_lateral_mps=.12)
        self.assertFalse(self.row(trace)['passed'])
        trace['navigation_readback']['observed']['controller_server.Maneuver.plugin'] = matrix.CONTROLLERS['nmpc']
        trace['navigation_readback']['observed']['controller_server.Maneuver.cruise_plugin'] = matrix.CONTROLLERS['mppi']
        row = self.row(trace)
        self.assertTrue(row['passed'])
        self.assertEqual(row['travel_changes'], trace['travel_changes'])
        self.assertEqual(row['peak_lateral_mps'], .12)
        self.assertEqual(row['steering_modes']['takeovers'], 0)

    def test_sampling_is_distinct_from_unmodified_native_arrival(self):
        trace = dict(self.trace('graceful', 'navfn'), scene='project', final_segment_sampled=True)
        row = self.row(trace)
        self.assertTrue(row['strict_target_passed'])
        self.assertFalse(row['native_target_passed'])
        self.assertFalse(self.row(dict(trace, entry={'gate': [0, 0, 0]}))['passed'])
        self.assertFalse(self.row(dict(trace, precision={'passed': True}))['passed'])

    def test_platform_speed_limit_and_axis_critic_are_not_native_navigation(self):
        trace = self.trace('mppi', 'navfn')
        self.assertTrue(matrix.runtime_evidence(trace, True)['native_target_passed'])
        limited = matrix.runtime_evidence(dict(trace, speed_limited_steps=5, peak_lateral_mps=.32), True)
        self.assertEqual(limited['peak_lateral_mps'], .32)
        self.assertNotIn('maneuver_plugin', limited)
        self.assertFalse(limited['native_target_passed'])
        trace['navigation_readback']['observed']['controller_server.FollowPath.critics'] = ['MrpAxisCritic']
        self.assertFalse(matrix.runtime_evidence(trace, True)['native_target_passed'])

    def test_guard_and_approach_are_auditable_separately_from_navigation(self):
        import base64
        import zlib
        from studio.planar_evidence import verify_guard
        from tools.planar_guard import approach_path, NavigationGuard
        from tools.planar_project import ProjectField
        model = MODELS['differential']
        cells = bytearray([1]) * 40000
        cells[104*200+117] = 101
        packet = dict(width=200, height=200, origin=[-2.5,-2.5,0.], resolution=.025,
                      cells=base64.b64encode(zlib.compress(cells)).decode(),
                      start=[-1.,0.,0.], target=[-.12,0.,0.],
                      settings=dict(navigation=dict(planner='navfn',controller='graceful'),
                                    nav_tuning=dict(graceful_max_m=.4), clearance_m=dict(static=.1)))
        field = ProjectField(packet, model)
        points = [[-i*.02, i*.01] for i in range(60, -1, -1)]
        tail, info = approach_path(field, points, .4)
        stats = dict(NavigationGuard(field).stats, checks=100)
        trace = dict(self.trace('graceful','navfn'), approach_path=info, navigation_guard=stats,
                     planner_endpoint_yaw_rad=0., plan=points[:info['index']+1]+tail,
                     native_target_passed=False)
        verify_guard(trace, packet, model, True)
        row = self.row(trace)
        self.assertEqual(row['approach_run_in_m'], info['run_in_m'])
        self.assertNotIn('original_tail', row)
        self.assertFalse(row['native_target_passed'])
        for changed in (dict(native_target_passed=True), dict(navigation_guard=dict(stats, limited=1)),
                        dict(navigation_guard=dict(stats, pivot_steps=1)),
                        dict(navigation_guard=dict(stats, pivot_steps=-1)),
                        dict(approach_path=dict(info, original_tail=[])),
                        dict(plan=trace['plan'][:-2]+[[.1,.1],trace['plan'][-1]])):
            with self.assertRaises(ValueError):
                verify_guard(dict(trace, **changed), packet, model, True)
        mppi = self.trace('mppi','navfn')
        self.assertTrue(self.row(dict(mppi, navigation_guard=stats))['native_target_passed'])
        self.assertFalse(self.row(dict(mppi, navigation_guard=dict(stats, limited=1)))['native_target_passed'])

    def test_single_omni_controller_requires_no_selector_tree(self):
        for mode in (0, 1, 2):
            case = SimpleNamespace(model=MODELS['dual_steer'], project=None, behavior_tree=False,
                                   settings=dict(navigation={'controller': 'nmpc'}, nav_tuning={'travel_mode': mode}))
            configure_travel(case)
            self.assertFalse(case.behavior_tree)
            self.assertNotEqual(case.settings.get('travel_policy'), 'adaptive')

    def test_controller_turn_needs_real_braking_and_rotation_readback(self):
        options = dict(goal_xy_m=.001, goal_yaw_rad=.001, graceful_slowdown_m=.5)
        packet = dict(vehicle={'model':'differential'}, controller_turn={'strategy':'turn-v1'},
                      settings=dict(planar_profile='graceful-v1', nav_tuning=options,
                                    navigation=dict(planner='smac', controller='graceful')))
        observed = {'planner_server.GridBased.plugin': 'nav2_smac_planner::SmacPlannerHybrid',
                    'planner_server.GridBased.minimum_turning_radius': .65,
                    'controller_server.FollowPath.plugin': 'nav2_graceful_controller::GracefulController',
                    'controller_server.FollowPath.slowdown_radius': .5,
                    'controller_server.FollowPath.prefer_final_rotation': True,
                    'controller_server.goal_checker.xy_goal_tolerance': .001,
                    'controller_server.goal_checker.yaw_goal_tolerance': .001}
        trace = dict(planar_profile='graceful-v1', navigation_readback=dict(status='matched', observed=observed))
        verify_graceful(trace, packet, False)
        for suffix, value in [('FollowPath.slowdown_radius', .18), ('FollowPath.prefer_final_rotation', False),
                              ('goal_checker.xy_goal_tolerance', .1), ('goal_checker.yaw_goal_tolerance', .15)]:
            with patch.dict(observed, {'controller_server.'+suffix: value}):
                with self.assertRaisesRegex(ValueError, '进场方案'):
                    verify_graceful(trace, packet, False)

    def test_graceful_insertion_requires_both_gate_and_final_pose(self):
        packet = dict(vehicle={'model': 'differential'}, target=[2., 2., 0.], entry={'gate': [1., 2., 0.]},
                      settings=dict(planar_profile='graceful-v1', nav_tuning={},
                                    navigation=dict(planner='navfn', controller='graceful')), precision_stop=True)
        trace = dict(self.trace('graceful', 'navfn'), scene='project', model='differential',
                     strict_navigation_passed=True, native_target_passed=False, entry=packet['entry'],
                     planar_profile='graceful-v1', execution='planner_controller', elapsed_s=0.,
                     at_success=dict(x=1.12, y=2., yaw=0.),
                     samples=[[i/10, 1.12, 2., 0., 0., 0., 0.] for i in range(6)],
                     precision=dict(passed=True, hold_s=.5, gate_error_m=0., center_error_m=0.,
                                    yaw_error_rad=0., final_base=[2.12, 2., 0.]))
        verify_graceful(trace, packet, True)
        path = self.root/'gate.json'
        path.write_text(json.dumps(trace))
        row = matrix.result(path, 0, 'project', 'navfn', 'graceful', {}, model='differential', precision=True)
        self.assertTrue(row['passed'], row)
        self.assertFalse(row['native_target_passed'])
        trace['precision']['final_base'][0] += .00002
        with self.assertRaises(ValueError):
            verify_graceful(trace, packet, True)
        trace['precision']['final_base'][0] = 2.12
        trace['samples'][0][1] += .00002
        with self.assertRaises(ValueError):
            verify_graceful(trace, packet, True)

    def test_matrix_explicit_planners_and_unfiltered_probe(self):
        from contextlib import redirect_stdout
        from io import StringIO
        for name, args, expected in [('lattice', ['--planner', 'lattice', '--model', 'dual_steer', '--controller', 'nmpc'], {'nmpc'}),
                                     ('smac2d', ['--planner', 'smac2d', '--controller', 'dwb'], {'dwb'}),
                                     ('probe', ['--native', 'probe'], set(matrix.NATIVE_PROBES))]:
            argv = ['planar_matrix', str(self.root/name), '--scene', 'straight', *args]
            # A failed mock worker emits no trace. Confirm every missing result
            # stays visible to the CLI without printing mock errors in the test log.
            with (patch.object(sys, 'argv', argv), patch.object(matrix, 'execute', return_value=1) as execute,
                  redirect_stdout(StringIO()) as output):
                self.assertEqual(matrix.main(), 1)
            self.assertEqual(len(output.getvalue().splitlines()), execute.call_count)
            for call in execute.call_args_list:
                self.assertIn(str(call.args[0]), output.getvalue())
            self.assertEqual({c.args[3] for c in execute.call_args_list}, expected)
            if name != 'probe':
                self.assertEqual(execute.call_args.args[2], name)


class GracefulProject(unittest.IsolatedAsyncioTestCase):
    async def test_station_and_continuous_route_use_direct_goals(self):
        with tempfile.TemporaryDirectory() as directory:
            home = Path(directory)
            app = create_app(home, home/'runs', [FAB])
            async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url='http://127.0.0.1',
                                         headers={'X-MRP-Studio': '1'}) as client:
                draft = (await client.get('/api/start')).raise_for_status().json()['templates'][0]['draft']
                draft.update(graceful_profile(MODELS['differential']))
                draft.update(model='differential', single_goal=False, stops=[dict(id='A', face='P01A', gap_mm=120)],
                             entry_mm=None, precision_stop=None, station_repeats=2)
                for route in (None, dict(ids=['A'], cycles=2, return_home=True)):
                    response = await client.post('/api/planar/preview', json=dict(draft, route=route))
                    self.assertEqual(response.status_code, 200, response.text[:240])
                    preview = response.json()
                    self.assertFalse(preview['precision_stop'])
                    self.assertTrue(preview['station_flags'][0])
                    self.assertEqual(len(preview['stops']), 4 if route else 2)
                    self.assertEqual(preview['continuous'], bool(route))
                    self.assertLessEqual(preview['goal_mm'], .01)
                    self.assertAlmostEqual(preview['goal_mm'], 0.01)
                gate = await client.post('/api/planar/preview', json=dict(draft, entry_mm=400))
                self.assertEqual(gate.status_code, 200, gate.text[:240])
                self.assertTrue(gate.json()['precision_stop'])
                self.assertEqual(len(gate.json()['entries']), 2)
                disabled = dict(draft, entry_mm=400, precision_stop=False)
                preview = (await client.post('/api/planar/preview', json=disabled)).raise_for_status().json()
                self.assertTrue(any(check['status'] == 'error' and check['label'] == '切入接管点'
                                    for check in preview['preflight']))
                response = await client.post('/api/planar/project', json=dict(key=preview['key'], draft=disabled))
                self.assertEqual(response.status_code, 422)
