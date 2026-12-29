"""Offline regressions for the planar worker and its independent trace reader."""
import base64
from copy import deepcopy
import json
import math
import zlib
from concurrent.futures import Future
from types import SimpleNamespace
import unittest

from ros2_ws.src.mrp_bringup.mrp_bringup.nav_audit import compare, targets
from studio.planar_evidence import verify_arrival_samples
from tools import planar_handoff as handoff
from tools.planar_project import ProjectField
from tools.nav2_planar import action_timeout, incoming_points, planner_points, sample_final_segment, wait_for_follow
from tools.planar_matrix import (acceptance_failure, hybrid_heading, result, runtime_evidence,
                                 verify_graceful_arrival)
from vehicle_core.drive import Actuation
from vehicle_core.model import MODELS, Pose, STOP
from vehicle_core.nav_config import graceful_profile, nav_parameters


def stamped(x, y, angle):
    position = SimpleNamespace(x=x, y=y)
    orientation = SimpleNamespace(x=0., y=0., z=math.sin(angle/2), w=math.cos(angle/2))
    return SimpleNamespace(pose=SimpleNamespace(position=position, orientation=orientation))


class FollowCancellation(unittest.TestCase):
    def setUp(self):
        self.now = 100.
        self.note = {}
        self.sent = 0
        self.race = {}
        self.action, self.ack = Future(), Future()
        self.id = SimpleNamespace(uuid=bytes(range(16)))
        self.handle = SimpleNamespace(status=2, goal_id=self.id, cancel_goal_async=self.request)
        self.wait = wait_for_follow(self.handle, self.action, 10., self.now,
                                    lambda start: dict(sample_s=self.now-start), self.note, clock=lambda: self.now, race=self.race)

    def request(self):
        self.sent += 1
        return self.ack

    def finish(self, status, error=0, ack=0, goal=None):
        self.action.set_result(SimpleNamespace(status=status, result=SimpleNamespace(error_code=error)))
        self.ack.set_result(SimpleNamespace(return_code=ack, goals_canceling=[SimpleNamespace(goal_id=goal or self.id)]))
        with self.assertRaises(StopIteration) as done:
            next(self.wait)
        self.assertEqual(done.exception.value.status, status)

    def test_cancel_requires_matching_ack_and_clean_result(self):
        next(self.wait)
        next(self.wait)
        self.assertEqual(self.sent, 1)
        self.assertFalse(self.note['cancel_confirmed'])
        self.finish(5)
        self.assertTrue(self.note['cancel_confirmed'])
        self.assertFalse(self.note['passed'])
        self.assertEqual(self.note['canceled_goal_id'], self.note['goal_id'])

    def test_no_takeover_after_action_end_or_external_cancel(self):
        for status in (4, 5, 6):
            self.setUp()
            self.finish(status)
            self.assertFalse(self.note)
            self.assertEqual(self.sent, 0)

    def test_abort_error_and_success_races_do_not_authorize_handoff(self):
        for status, code in ((6, 105), (5, 105), (4, 0)):
            self.setUp()
            next(self.wait)
            self.finish(status, code)
            self.assertFalse(self.note.get('cancel_confirmed'))
            if status == 4:
                self.assertFalse(self.note)
                self.assertEqual(self.race, dict(request_s=0., result_s=0., goal_id=self.id.uuid.hex(),
                                                 status=4, error_code=0))
            else:
                self.assertEqual(self.note['error_code'], code)

    def test_wrong_goal_rejection_and_timeouts(self):
        for ack, goal in ((1, None), (0, object())):
            self.setUp()
            next(self.wait)
            with self.assertRaises(RuntimeError):
                self.finish(5, ack=ack, goal=goal)
        for elapsed in (2.1, 10.):
            self.setUp()
            if elapsed == 10.:
                self.handle.status = 1
            next(self.wait)
            self.now += elapsed
            with self.assertRaises(TimeoutError):
                next(self.wait)
            self.assertFalse(self.note.get('cancel_confirmed'))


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
        for rotation, progress, radius, planning in [(1, 20., .005, 8.), (0, 90., .001, 30.)]:
            if not rotation:
                self.options.update(graceful_final_rotation=0, progress_timeout_s=progress,
                                    progress_radius_m=radius, max_planning_time=planning)
            groups = targets(nav_parameters(self.case))
            controller = groups['controller_server']
            self.assertEqual(controller['failure_tolerance'], 1.)
            self.assertEqual(controller['costmap_update_timeout'], .3)
            self.assertEqual(controller['progress_checker.movement_time_allowance'], progress)
            self.assertEqual(controller['progress_checker.required_movement_radius'], radius)
            self.assertIs(controller['FollowPath.prefer_final_rotation'], bool(rotation))
            self.assertEqual(groups['planner_server']['GridBased.max_planning_time'], planning)
            mismatch = compare(controller, dict(controller, failure_tolerance=.3))
            self.assertIn('failure_tolerance', mismatch['differences'])

    def test_tracking_budget_leaves_time_for_late_progress_reset(self):
        self.assertEqual(action_timeout(self.case, 'follow_path', 30.), 130.)
        self.options['progress_timeout_s'] = 90.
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
        # A continuous pair of ordinary gates must carry a sweep certificate.
        # A route produced before this check cannot be resumed as a new run.
        normal = dict(entry, strategy='normal')
        guarded = dict(packet, settings=dict(self.settings, clearance_m=dict(static=.1)),
                       station_flags=[False, False], entries=[normal, normal], entry=normal)
        with self.assertRaisesRegex(ValueError, '缺少车身扫掠检查'):
            incoming_points(guarded, self.model, start, [])
        for flags in ([True, False], [False, True]):
            self.assertEqual(incoming_points(dict(guarded, station_flags=flags), self.model, start, []), raw)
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

    def stopped_leg(self, gap=.1):
        self.packet.update(target=[1., 0., 0.], station=False, start=[-.12, 0., 0.],
                           width=160, height=160, origin=[-2., -2., 0.], resolution=.025,
                           cells=base64.b64encode(zlib.compress(bytes([1])*160**2)).decode())
        self.settings['clearance_m'] = dict(static=.1)
        self.field = ProjectField(self.packet, self.model)
        self.goal = list(self.field.goal)
        self.path.poses[-1] = stamped(*self.goal)
        x = self.goal[0]-gap
        return [[i/60, x*min(i/180, 1.), 0., 0., x/3 if i < 180 else 0., 0.,
                 0., 0., 0., 0., .01, .01, .01, 0., 0., 0., self.goal[0]-x*min(i/180,1.), 0.]
                for i in range(301)]

    def test_progress_protects_translation_and_in_place_convergence(self):
        samples = self.stopped_leg()
        plan = [[0.,0.], self.goal[:2]]
        def candidate(rows, route=plan):
            return handoff.candidate(self.model, self.goal, route, rows, 0.)
        self.assertEqual(candidate(samples)['reason'], 'stalled')
        self.assertIsNone(handoff.candidate(self.model, self.goal, plan, samples, 0.,
                                           dict(xy_goal_tolerance=.11, yaw_goal_tolerance=.1)))
        for axis, rate in ((1, .02), (3, -.05)):
            improving = deepcopy(samples)
            for s in improving[180:]:
                s[axis] += rate*(s[0]-5.)
                s[axis+3 if axis == 1 else 5] = rate
            self.assertIsNone(candidate(improving))
        oscillation = deepcopy(samples)
        for s in oscillation[180:]:
            s[3] = .1+.01*math.sin(4*math.pi*s[0])
            s[5] = .04*math.pi*math.cos(4*math.pi*s[0])
        self.assertEqual(candidate(oscillation)['reason'], 'slow')
        self.assertIsNone(candidate(samples[180:]))
        self.assertIsNone(candidate(samples, [plan[0], samples[-1][1:3], [1., 1.], plan[-1]]))
        self.assertIsNone(candidate(self.stopped_leg(.201)))
        for column, value in ((4,.13), (5,.31), (13,.13), (11,.21), (10,None)):
            bad = deepcopy(samples)
            bad[-5][column] = value
            self.assertIsNone(candidate(bad))

    def test_end_projection_with_growing_axle_and_center_errors(self):
        samples = self.stopped_leg(-.18)
        plan = [[0., 0.], self.goal[:2]]
        for s in samples[180:]:
            s[1] += .03*(s[0]-5.)
            s[3] = .05*(5.-s[0])
            s[4:6] = [.03, -.05]
        self.assertEqual(handoff.candidate(self.model, self.goal, plan, samples, 0.)['reason'], 'overshoot')
        turning = deepcopy(samples)
        for row in turning[180:]:
            row[3] += .15
        self.assertIsNone(handoff.candidate(self.model, self.goal, plan, turning, 0.,
                                             dict(xy_goal_tolerance=.19, yaw_goal_tolerance=.08)))
        self.assertEqual(handoff.candidate(self.model, self.goal, plan, turning, 0.,
                                            dict(xy_goal_tolerance=.05, yaw_goal_tolerance=.08))['reason'],
                         'overshoot')
        # The same history with a recent return towards the endpoint should
        # leave the controller active while yaw is still improving.
        for s in samples[-16:]:
            s[1] -= .06*(s[0]-samples[-16][0])
            s[4] = -.03
        self.assertIsNone(handoff.candidate(self.model, self.goal, plan, samples, 0.))

    def test_only_stalled_or_diverging_endpoint_can_exceed_lateral_band(self):
        rows = self.stopped_leg(-.188)
        plan = [[0.,0.], self.goal[:2]]
        def check(samples, goal=None):
            return handoff.candidate(self.model, goal or self.goal, plan, samples, 0.)
        note = check(rows)
        self.assertEqual(note['reason'], 'stalled')
        self.assertEqual(note['remaining_m'], 0.)
        self.assertAlmostEqual(note['offset_m'], .188)
        self.assertIsNone(check(self.stopped_leg(-.201)))
        for axis, value in ((4,.003), (5,.021), (13,.003)):
            moving = deepcopy(rows)
            moving[-4][axis] = value
            self.assertIsNone(check(moving))
        # Sitting beside a segment, even just before its end, is not overshoot.
        beside = deepcopy(rows)
        for s in beside[180:]:
            s[1:3] = [self.goal[0]-.001, .188]
        self.assertIsNone(check(beside))
        # Axle in, centre out after a turn around the offset reference.
        turning = deepcopy(rows)
        for s in turning[180:]:
            s[3] = .6
        self.assertIsNone(check(turning))
        # Centre in, axle out when the planner stops short of the goal.
        goal = [self.goal[0]-.02, 0., math.pi]
        last = Pose(*rows[-1][1:4])
        self.assertLess(handoff.distance(self.model, last, goal), .2)
        self.assertGreater(math.dist(rows[-1][1:3], goal[:2]), .2)
        self.assertIsNone(check(rows, goal))

    def preview(self, pose):
        steps = handoff.preview(self.field, pose, Actuation.stopped(self.model), True)
        with self.assertRaises(StopIteration) as complete:
            while True:
                next(steps)
        return complete.exception.value

    def test_near_only_for_free_targets_and_no_large_setup_for_small_residual(self):
        for controller in ('graceful', 'mppi', 'dwb', 'rpp'):
            for entry in (None, {'strategy':'normal'}, {'strategy':'point_axis'}):
                self.assertTrue(handoff.eligible(False, entry, controller, {}))
                self.assertFalse(handoff.eligible(True, entry, controller, {}))
        self.assertFalse(handoff.eligible(False, None, 'rpp', dict(rpp_center_budget=1)))
        self.assertFalse(handoff.eligible(False, None, 'mppi', dict(terminal_range_m=.4)))
        self.stopped_leg()
        goal = Pose(*self.goal)
        fine = self.preview(self.model.base(self.field.destination.compose(Pose(0., 0., .00015))))
        self.assertFalse(fine['corrected'])
        self.assertEqual(fine['start_base'], fine['final_base'])
        with self.assertRaisesRegex(ValueError, '收敛'):
            self.preview(goal.compose(Pose(0., .0002, 0.)))
        self.packet['entry'] = dict(gate=[.9,0.,0.], strategy='normal', back_m=.1, lateral_m=0.)
        self.field = ProjectField(self.packet, self.model)
        start = Pose(*self.field.goal).compose(Pose(-.08,0.,0.))
        self.assertAlmostEqual(handoff.distance(self.model, start, self.field.goal), .08)
        self.assertTrue(handoff.reachable(self.field, start, STOP))
        gate = self.preview(start)
        self.assertAlmostEqual(gate['start_distance_m'], .18)
        self.assertLessEqual(gate['center_error_m'], 1e-5)
        self.assertIsNotNone(gate['gate_error_m'])

    def test_near_sweep_respects_lateral_motion_policy(self):
        self.stopped_leg()
        # Wall 400 mm above the start. There is room to move away from it
        # sideways, but no room to turn towards the goal at the starting pose.
        cells = bytearray([1])*160**2
        cells[102*160:103*160] = bytes([101])*160
        for name in ('mecanum', 'orthogonal_omni', 'dual_steer'):
            with self.subTest(model=name):
                packet = dict(self.packet, vehicle={'model':name}, target=[1., 0., .2],
                              cells=base64.b64encode(zlib.compress(cells)).decode())
                field = ProjectField(packet, MODELS[name])
                start = Pose(1., .15, 0.)
                self.assertTrue(handoff.reachable(field, start, STOP, allow_side=True))
                self.assertFalse(handoff.reachable(field, start, STOP, allow_side=False))
                self.assertFalse(handoff.reachable(field, Pose(1., .20, 0.), STOP))

    def near_trace(self):
        samples = self.stopped_leg()
        trace = self.trace()
        trace.pop('heading_correction')
        stop = samples[-1]
        fine = self.preview(Pose(*stop[1:4]))
        note = handoff.candidate(self.model, self.goal, trace['plan'], samples, 0.)
        note.update(version=1, passed=True, request_s=5.001, sample_s=5., tracking_s=0., deadline_s=110.,
                    goal_id='ca'*16, canceled_goal_id='ca'*16, cancel_confirmed=True, status=5, error_code=0,
                    center_offset=[self.model.center_x, self.model.center_y], stopped_m=.1,
                    settled_steers=[0.,0.], preview_peak_m=fine['peak_distance_m'])
        samples.extend([[5.+i/60,*stop[1:]] for i in range(1,35)])
        trace.pop('at_success')
        trace.update(near_handoff=note, navigation_passed=False, nav2_action_succeeded=False, station=False,
                     elapsed_s=5.021, settle_s=2/60-.021, destination=self.packet['target'],
                     navigation_guard=dict(version=2,checks=len(samples)), samples=samples,
                     at_cancel=dict(x=stop[1],y=0.,yaw=0.), final_error_m=.1, precision=fine,
                     columns='seconds x y yaw v w nav_v nav_w smooth_v smooth_w nav_age_s smooth_age_s output_age_s vy output_v output_w center_error_m output_vy'.split())
        trace['navigation_outcome']['center_error_m'] = .1
        trace.update(runtime_evidence(trace,True))
        return trace

    def test_axle_turn_cannot_inflate_free_stop_error(self):
        self.stopped_leg()
        for y, angle in ((.12, .075), (-.12, -.075)):
            start = Pose(*self.goal).compose(Pose(.026, y, angle))
            fine = self.preview(start)
            self.assertLessEqual(fine['peak_distance_m'], fine['start_distance_m'] + 1.e-5)
            self.assertLessEqual(fine['center_error_m'], 1.e-5)

    def test_fleet_handoff_requires_active_goal_grant_and_frozen_map(self):
        trace = self.near_trace()
        route = dict(kind='goal', path=trace['plan'], granted_s=0., released_s=10.)
        rule = dict(bay=None, after=[])
        trace.update(reservation=rule, routes=[route], robot='robot01')
        packet = self.packet | dict(members=[self.packet], fleet_protocol=2, reservations={'robot01':rule})
        verify_arrival_samples(trace, packet, self.model)
        with self.assertRaisesRegex(ValueError, '预约'):
            verify_arrival_samples(dict(trace, fleet_precision_samples=[[10.01]]), packet, self.model)
        for change in (dict(kind='bay'), dict(granted_s=1.), dict(released_s=4.), dict(path=[])):
            with self.assertRaises(ValueError):
                verify_arrival_samples(trace | dict(routes=[route | change]), packet, self.model)
        for change in (dict(fleet_protocol=1), dict(reservations={}), dict(strict_handoff=True)):
            with self.assertRaises(ValueError):
                verify_arrival_samples(trace, packet | change, self.model)

    def test_near_verdict_is_independent_and_reproducible(self):
        trace = self.near_trace()
        def read(t, precision=True):
            path = SimpleNamespace(name='trace.json', read_text=lambda: json.dumps(t))
            return result(path, 0, 'project', 'smac', 'graceful', self.options, model=self.model.name,
                          precision=precision)
        row = read(trace)
        self.assertTrue(row['passed'], row['failures'])
        self.assertEqual(row['near_handoff'], trace['near_handoff'])
        for key in ('nav2_action_succeeded','navigation_passed','strict_navigation_passed',
                    'strict_target_passed','native_target_passed'):
            self.assertIs(row[key], False)
        verify_graceful_arrival(trace, self.packet)
        verify_arrival_samples(trace, self.packet, self.model)
        self.assertFalse(read(trace, False)['passed'])
        for change in (dict(near_handoff=None), dict(failures=['follow_path: 105']), dict(navigation_passed=True),
                       dict(hold_s=.49), dict(station=True), dict(nav2_action_succeeded=True), dict(at_success={}),
                       dict(takeover_m=.1), dict(monitor_events=[dict(seconds=5.,action=1)])):
            self.assertFalse(read(trace | change)['passed'], change)
        for key,value in [('status',6),('error_code',105),('canceled_goal_id','00'*16),('cancel_confirmed',False),
                          ('deadline_s',5.01),('stopped_m',.04),('remaining_m',0.),('distance_gain_m',.01)]:
            bad = dict(trace, near_handoff={**trace['near_handoff'],key:value})
            self.assertFalse(read(bad)['passed'], key)
        blocked = dict(self.packet,cells=base64.b64encode(zlib.compress(bytes(160**2))).decode())
        with self.assertRaises(ValueError):
            verify_arrival_samples(trace, blocked, self.model)
        for stage, frame, column in [('navigation',-5,17), ('navigation',-33,12), ('precision',0,1)]:
            bad = deepcopy(trace)
            target = bad if stage == 'navigation' else bad['precision']
            target['samples'][frame][column] += .2
            with self.assertRaises(ValueError):
                verify_arrival_samples(bad, self.packet, self.model)
