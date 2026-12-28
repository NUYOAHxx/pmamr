"""Offline regressions for the planar worker and its independent trace reader."""
import json
import math
from types import SimpleNamespace
import unittest

from ros2_ws.src.mrp_bringup.mrp_bringup.nav_audit import compare, targets
from tools.nav2_planar import action_timeout, incoming_points, planner_points, sample_final_segment
from tools.planar_matrix import (acceptance_failure, hybrid_heading, result, runtime_evidence,
                                 verify_graceful_arrival)
from vehicle_core.model import MODELS, Pose
from vehicle_core.nav_config import graceful_profile, nav_parameters


def stamped(x, y, angle):
    position = SimpleNamespace(x=x, y=y)
    orientation = SimpleNamespace(x=0., y=0., z=math.sin(angle/2), w=math.cos(angle/2))
    return SimpleNamespace(pose=SimpleNamespace(position=position, orientation=orientation))


class NavigationPatch(unittest.TestCase):
    def setUp(self):
        self.model = MODELS['differential']
        self.options = graceful_profile(self.model)['nav_tuning']
        self.settings = dict(navigation=dict(planner='smac', controller='graceful'),
                             nav_tuning=self.options, planar_profile='graceful-v1')
        self.packet = dict(vehicle={'model': self.model.name}, settings=self.settings,
                           target=[1., 0., math.radians(.41)], precision_stop=True)
        self.case = SimpleNamespace(project=self.packet, settings=self.settings, model=self.model,
                                    frame=lambda name: 'robot01/'+name)
        self.base = self.model.base(Pose(*self.packet['target']))
        self.goal = [self.base.x, self.base.y, self.base.yaw]
        self.path = SimpleNamespace(poses=[stamped(0., 0., 0.), stamped(*self.goal[:2], 0.)])

    def test_preset_generated_and_audited_with_manual_overrides(self):
        for rotation, progress, radius, planning in [(1, 90., .001, 30.), (0, 15., .01, 12.)]:
            if not rotation:
                self.options.update(graceful_final_rotation=0, progress_timeout_s=progress,
                                    progress_radius_m=radius, max_planning_time=planning)
            groups = targets(nav_parameters(self.case))
            controller = groups['controller_server']
            self.assertEqual(controller['failure_tolerance'], 4.)
            self.assertEqual(controller['costmap_update_timeout'], .3)
            self.assertEqual(controller['progress_checker.movement_time_allowance'], progress)
            self.assertEqual(controller['progress_checker.required_movement_radius'], radius)
            self.assertIs(controller['FollowPath.prefer_final_rotation'], bool(rotation))
            self.assertEqual(groups['planner_server']['GridBased.max_planning_time'], planning)
            mismatch = compare(controller, dict(controller, failure_tolerance=.3))
            self.assertIn('failure_tolerance', mismatch['differences'])

    def test_tracking_budget_leaves_time_for_late_progress_reset(self):
        self.assertEqual(action_timeout(self.case, 'follow_path', 30.), 200.)
        self.assertEqual(action_timeout(self.case, 'compute_path_to_pose', 30.), 110.)
        self.assertEqual(action_timeout(self.case, 'follow_path', 170.), 60.)
        with self.assertRaises(TimeoutError):
            action_timeout(self.case, 'follow_path', 231.)
        self.case.project = None
        self.assertEqual(action_timeout(self.case, 'follow_path', 1.), 110.)
        self.settings['navigation']['controller'] = 'dwb'
        self.assertEqual(action_timeout(self.case, 'follow_path', 1.), 45.)

    def test_only_quantized_single_hybrid_goal_can_change_heading(self):
        end = planner_points(self.path)[-1]
        note = hybrid_heading(self.packet, end, self.goal)
        self.assertEqual(note, dict(planner_yaw_rad=0., control_yaw_rad=self.goal[2]))
        for changes in (dict(members=[{}]), dict(controller_turn={'strategy': 'turn-v1'}),
                        dict(link_grid_goal=True), dict(straighten_pivot='sharp-v1')):
            self.assertIsNone(hybrid_heading(self.packet | changes, end, self.goal))
        for nav in (dict(planner='navfn'), dict(planner='smac2d'), dict(planner='lattice'),
                    dict(controller='mppi'), dict(controller='dwb'), dict(controller='rpp'),
                    dict(controller='nmpc')):
            settings = dict(self.settings, navigation=self.settings['navigation'] | nav)
            self.assertIsNone(hybrid_heading(dict(self.packet, settings=settings), end, self.goal))
        for changes in (dict(graceful_final_rotation=0), dict(hybrid_forward=0), dict(angle_quantization_bins=72),
                        dict(path_yaw_reserve_rad=.009), dict(path_xy_reserve_m=.002)):
            settings = dict(self.settings, nav_tuning=self.options | changes)
            self.assertIsNone(hybrid_heading(dict(self.packet, settings=settings), end, self.goal))
        for angle in (0., .51, 15.):
            self.assertIsNone(hybrid_heading(self.packet, end, [*end[:2], math.radians(angle)]))
        self.assertIsNone(hybrid_heading(self.packet, end, [end[0]+.001, end[1], self.goal[2]]))
        self.assertIsNone(hybrid_heading(self.packet, [*end[:2], .001, math.sqrt(1-.001**2)], self.goal))
        self.assertIsNotNone(hybrid_heading(self.packet, [*end[:2], 1., 0.], [*end[:2], math.radians(-179.6)]))

    def test_preplan_keeps_original_orientation_and_binds_visit(self):
        start = Pose(0., 0., 0.)
        raw = planner_points(self.path)
        visit = dict(index=1, label='B', center=self.packet['target'])
        plan = dict(key='job', planner='smac', next=visit, start=[0., 0., 0.], steers=[], goal=self.goal, path=raw)
        entry = dict(gate=visit['center'])
        packet = dict(self.packet, key='job', resolution=.025, continuous=True, entry=entry,
                      stops=[['A', [0., 0., 0.]], ['B', [2., 0., 0.]]], target=[2., 0., 0.],
                      entries=[None, entry], incoming_plan=plan)
        self.assertEqual(incoming_points(packet, self.model, start, []), raw)
        self.assertTrue(sample_final_segment(self.path.poses, .000005))
        self.path.poses[-1].pose.orientation = stamped(*self.goal).pose.orientation
        self.assertEqual(len(raw), 2)
        self.assertEqual(plan['path'][-1][2:], [0., 1.])
        self.assertEqual(hybrid_heading(packet, raw[-1], self.goal)['control_yaw_rad'], self.goal[2])
        for change in (dict(next=dict(visit, label='C')), dict(next=dict(visit, index=2)),
                       dict(next=dict(visit, center=packet['target'])), dict(steers=[1.]),
                       dict(start=[0., .001, 0.]), dict(key='other'), dict(planner='navfn')):
            with self.assertRaises(ValueError):
                incoming_points(dict(packet, incoming_plan=plan | change), self.model, start, [])

    def trace(self):
        groups = targets(nav_parameters(self.case))
        observed = {node+'.'+k: v for node, params in groups.items() for k, v in params.items()}
        raw = planner_points(self.path)
        x, y, yaw = self.goal
        return dict(scene='project', model=self.model.name, planner='smac', controller='graceful',
                    arrival_contract='independent-v1', execution='planner_controller', tuning=self.options,
                    planar_profile='graceful-v1', control_endpoint=self.goal,
                    goal=self.goal, checker=dict(xy_goal_tolerance=.000005, yaw_goal_tolerance=.00004),
                    navigation_readback=dict(status='matched', observed=observed), navigation_passed=True,
                    navigation_outcome=dict(center_error_m=0., yaw_error_rad=0.), failures=[],
                    commands=dict(cmd_vel_nav=1, cmd_vel_smoothed=1, cmd_vel=1),
                    hold_s=.5, elapsed_s=0., settle_s=0., at_success=dict(x=x, y=y, yaw=yaw),
                    final_error_m=0., yaw_error_rad=0., planner_path=raw, plan=[p[:2] for p in raw],
                    planner_endpoint_m=raw[-1][:2], planner_endpoint_yaw_rad=0.,
                    heading_correction=hybrid_heading(self.packet, raw[-1], self.goal),
                    columns=['seconds','x','y','yaw','v','w','vy','output_v','output_w'],
                    samples=[[i/60, x, y, yaw, 0., 0., 0., 0., 0.] for i in range(31)])

    def check_handoff(self, trace, passed):
        reason = acceptance_failure(trace, runtime_evidence(trace, True), before_precision=True)
        self.assertEqual(reason is None, passed, reason)
        dock = dict(passed=True, hold_s=.5, start_base=trace['samples'][-1][1:4], final_base=self.goal,
                    center_error_m=0., yaw_error_rad=0.)
        path = SimpleNamespace(name='trace.json', read_text=lambda: json.dumps(dict(trace, precision=dock)))
        row = result(path, 0, 'project', 'smac', 'graceful', self.options, model=self.model.name, precision=True)
        self.assertEqual(row['passed'], passed, row['failures'])

    def test_capture_never_overrides_errors_or_failed_action(self):
        self.check_handoff(self.trace(), True)
        for changes in (dict(failures=['velocity chain']), dict(failures=['Missing terminal tracking evidence']),
                        dict(navigation_passed=False), dict(takeover_m=.199), dict(navigation_readback={}),
                        dict(at_success={}), dict(hold_s=.49), dict(clearance_failure=True), dict(commands={})):
            with self.subTest(changes=changes):
                self.check_handoff(self.trace() | changes, False)
        for column, delta in [(1, .199), (1, .000006), (3, .000041)]:
            trace = self.trace()
            for sample in trace['samples']:
                sample[column] += delta
            trace['at_success'].update(zip(('x','y','yaw'), trace['samples'][0][1:4]))
            trace['navigation_outcome']['center_error_m'] = delta
            self.check_handoff(trace, False)

    def test_coasting_drift_gaps_and_nonzero_twists_block_handoff(self):
        for column in (0, 1, 3, 4, 5, 6, 7, 8):
            trace = self.trace()
            trace['samples'][15][column] += .3 if not column else 1e-7
            self.check_handoff(trace, False)
        trace = self.trace()
        trace['elapsed_s'] = .1
        trace['samples'].insert(0, [0., self.base.x-.01, *self.goal[1:], 0., 0., 0., 0., 0.])
        for sample in trace['samples'][1:]:
            sample[0] += .2
        trace['at_success']['x'] -= .01
        trace['settle_s'] = .1
        self.check_handoff(trace, False)

    def test_corrected_heading_is_audited_and_never_native(self):
        trace = self.trace()
        evidence = runtime_evidence(trace, True)
        self.assertTrue(evidence['strict_target_passed'])
        self.assertFalse(evidence['native_target_passed'])
        self.assertAlmostEqual(evidence['planner_endpoint_yaw_error_rad'], -self.goal[2])
        trace.update(evidence)
        packet = dict(self.packet, precision_stop=False, incoming_plan={'path': trace['planner_path']})
        verify_graceful_arrival(trace, packet)
        for changes in (dict(planner_endpoint_yaw_rad=self.goal[2]), dict(reservation={}),
                        dict(heading_correction=None), dict(native_target_passed=True)):
            with self.assertRaises(ValueError):
                verify_graceful_arrival(trace | changes, packet)
        with self.assertRaises(ValueError):
            verify_graceful_arrival(trace, dict(packet, incoming_plan={'path': []}))
        # Studio's fleet replay supplies one member without the parent array.
        member = dict(trace, reservation={}, heading_correction=None, control_endpoint=[*self.goal[:2], 0.])
        verify_graceful_arrival(member, self.packet | dict(precision_stop=False))

    def test_inconsistent_planner_or_controller_evidence_blocks_precision(self):
        for changes in (dict(planner_endpoint_yaw_rad=self.goal[2]), dict(reservation={}),
                        dict(heading_correction=None), dict(control_endpoint=[*self.goal[:2], 0.]),
                        dict(planner_path=[]), dict(plan=[[1., 0.]])):
            self.check_handoff(self.trace() | changes, False)
        trace = self.trace()
        trace['navigation_readback']['observed']['controller_server.FollowPath.prefer_final_rotation'] = False
        self.check_handoff(trace, False)
