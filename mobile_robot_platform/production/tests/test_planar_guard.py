"""Map-backed predictive braking, including the offset rear overhang."""
import math
from types import SimpleNamespace
import unittest

from tools.planar_guard import NavigationGuard, approach_path, braking_arc, corner_radius, swept_free
from vehicle_core.course import Grid, DT
from vehicle_core.drive import Actuation, increment, motion_step
from vehicle_core.model import MODELS, Pose, STOP, Twist


ORIGIN = Pose(0., 0., 0.)


def scene(model='differential', obstacles=(), *, unknown=False):
    m = MODELS[model]
    cells = bytearray([1]) * (200*200)
    grid = Grid(200, 200, .025, [-2.5, -2.5, 0.], cells)
    for xy in obstacles:
        x, y = grid.coordinates(*xy)
        cells[y*grid.width+x] = 0 if unknown else 101
    return SimpleNamespace(model=m, map=grid, margin=.1, goal=(0., 0., 0.),
                           direction=None, entry=None, station=False,
                           pose_free=lambda p: grid.footprint_free(m.center(p), m, .1))


class GuardTests(unittest.TestCase):
    def test_open_map_preserves_actual_motion_and_steering(self):
        for name, model in MODELS.items():
            guard = NavigationGuard(scene(name))
            state, pose = Actuation.stopped(model), ORIGIN
            demand = Twist(.2, .15, -.1 if model.holonomic else 0.)
            for cmd in [demand]*90 + [STOP]*45:
                expected = motion_step(model, pose, state, cmd, DT)
                step = guard.step(pose, state, cmd, DT)
                self.assertEqual(step, expected, name)
                pose, state, _ = step
            self.assertEqual(guard.stats['limited'], 0)
            self.assertEqual(state.twist, STOP)

    def test_stop_arc_bounds_actual_mixed_velocity_with_irregular_ticks(self):
        for name, model in MODELS.items():
            state = Actuation.stopped(model)
            cmd = Twist(.32, -.47, .08 if model.holonomic else 0.)
            pose = ORIGIN
            for _ in range(150):
                pose, state, _ = motion_step(model, pose, state, cmd, DT)
            self.assertGreater(state.twist.speed, 0.)
            twist = state.twist
            limit = braking_arc(model, twist)
            elapsed = 0.
            for dt in [.011, .061, .017, .245]*10:
                before = state.twist
                pose, state, _ = motion_step(model, pose, state, STOP, dt)
                v = state.twist.speed if model.steering else (before.speed + state.twist.speed)/2
                elapsed += dt*v/twist.speed
                self.assertLessEqual(elapsed, limit + 1e-12)
                self.assertAlmostEqual(state.twist.w*twist.speed, twist.w*state.twist.speed)
                if state.twist == STOP:
                    break
            self.assertEqual(state.twist, STOP)

    def test_pivot_endpoints_clear_but_rear_corner_hits_mid_turn(self):
        for unknown in (True, False):
            field = scene(obstacles=[(-.67, -.1)], unknown=unknown)
            pivot = Twist(w=math.pi/2)
            self.assertTrue(field.pose_free(ORIGIN))
            self.assertTrue(field.pose_free(increment(ORIGIN, pivot, 1.)))
            self.assertFalse(swept_free(field, ORIGIN, pivot, 1., corner_radius(field)))
            self.assertTrue(swept_free(field, increment(ORIGIN, pivot, 1.), pivot, 1., corner_radius(field)))

    def test_forward_reverse_and_strafe_brake_without_crossing_margin(self):
        for name, cmd, wall in [('differential', Twist(.5), (.83, .01)),
                                ('differential', Twist(-.35), (-.94, .01)),
                                ('mecanum', Twist(vy=.3), (.01, .63)),
                                ('orthogonal_omni', Twist(vy=-.35), (.01, -.63)),
                                ('dual_steer', Twist(.4), (.94, .01))]:
            field = scene(name, [wall])
            guard = NavigationGuard(field)
            state, pose = Actuation.stopped(field.model), ORIGIN
            for _ in range(230):
                pose, state, _ = guard.step(pose, state, cmd, DT)
                self.assertTrue(field.pose_free(pose))
            self.assertGreater(guard.stats['limited'], 0, name)
            self.assertGreater(guard.stats['brakes'], 0, name)
            self.assertEqual(state.twist, STOP)
            self.assertNotEqual(pose, ORIGIN)

    def test_pure_rotation_reacts_before_contact_and_allows_safe_retreat(self):
        field = scene(obstacles=[(-.67, -.1)])
        guard = NavigationGuard(field)
        state, pose = Actuation.stopped(field.model), ORIGIN
        for _ in range(100):
            pose, state, _ = guard.step(pose, state, Twist(w=1.), DT)
            self.assertTrue(field.pose_free(pose))
        self.assertGreater(pose.yaw, 0.)
        self.assertGreater(guard.stats['limited'], 0)
        prev = pose.yaw
        for _ in range(15):
            pose, state, _ = guard.step(pose, state, Twist(w=-.25), DT)
        self.assertLess(pose.yaw, prev)

    def test_unstoppable_tick_aborts_without_a_synthetic_zero_velocity(self):
        field = scene(obstacles=[(.46, 0.)])
        guard = NavigationGuard(field)
        _, state, _ = motion_step(field.model, ORIGIN, Actuation.stopped(field.model), Twist(.5), 1.)
        self.assertTrue(field.pose_free(ORIGIN))
        with self.assertRaisesRegex(RuntimeError, '预测制动'):
            guard.step(ORIGIN, state, STOP, DT)
        self.assertEqual(guard.stats['blocked'], [0., 0., 0.])
        self.assertGreater(state.twist.speed, 0.)

    def test_accelerating_hold_can_be_unsafe_even_from_rest(self):
        field = scene(obstacles=[(.435, .01)])
        guard = NavigationGuard(field)
        start = Pose(.022, 0., 0.)
        state = Actuation.stopped(field.model)
        direct = motion_step(field.model, start, state, Twist(.5), DT)
        self.assertTrue(guard.safe(start, state, DT, direct))
        self.assertEqual(guard.step(start, state, Twist(.5), DT)[0], start)
        self.assertEqual(guard.stats['held'], 1)
        self.assertEqual(guard.stats['brakes'], 0)

    def test_keep_only_requested_yaw_if_turn_and_brake_fit_at_rest(self):
        field = scene(obstacles=[(.435, .3)])
        start = Pose(.022, 0., 0.)
        state = Actuation.stopped(field.model)
        for yaw in (.25, -.25):
            guard = NavigationGuard(field)
            step = guard.step(start, state, Twist(.5, yaw), DT)
            expected = Twist(w=yaw) if yaw > 0 else STOP
            self.assertEqual(step, motion_step(field.model, start, state, expected, DT))
            self.assertEqual(guard.stats.get('pivot_steps', 0), int(yaw > 0))

    def test_short_hook_hidden_by_averaged_heading(self):
        field = scene(obstacles=[(.435, .12)])
        # The one-cell chord is horizontal. The last oblique segment would
        # sweep a corner over the boundary before the requested heading.
        points = [[-i*.02, 0.] for i in range(60, 1, -1)]
        self.assertIsNone(approach_path(field, points+[[0., 0.]], .4))
        points.extend([[-.015, .01], [0., 0.]])
        tail, info = approach_path(field, points, .4)
        self.assertEqual(tail[-1], points[-1])
        self.assertEqual(info['original_tail'][-2], points[-2])

    def test_omni_blocked_strafe_keeps_only_safe_requested_turn(self):
        for name in ('mecanum', 'orthogonal_omni'):
            field = scene(name, [(-.41, .38)])
            start = Pose(0., .019, 0.)
            state = Actuation.stopped(field.model)
            for yaw in (.2, -.2, 0.):
                guard = NavigationGuard(field)
                step = guard.step(start, state, Twist(w=yaw, vy=.4), DT)
                expected = Twist(w=yaw) if yaw > 0 else STOP
                self.assertEqual(step, motion_step(field.model, start, state, expected, DT))
                self.assertEqual(guard.stats.get('pivot_steps', 0), int(yaw > 0))

    def test_omni_slides_along_edge_only_when_the_controller_requests_it(self):
        for name in ('mecanum', 'orthogonal_omni'):
            field = scene(name, [(-.01, .38)])
            pose = Pose(0., .019, 0.)
            state = Actuation.stopped(field.model)
            guard = NavigationGuard(field)
            for _ in range(12):
                pose, state, _ = guard.step(pose, state, Twist(.25, vy=.4), DT)
                self.assertTrue(field.pose_free(pose))
                self.assertEqual(pose.y, .019)
            self.assertGreater(pose.x, .002)
            self.assertEqual(guard.stats['axis_steps'], 12)
            self.assertEqual(guard.step(pose, state, STOP, DT),
                             motion_step(field.model, pose, state, STOP, DT))

    def test_end_turn_replacement_is_conditional_and_preserves_goal(self):
        # An oblique approach puts the front corner over the boundary.
        points = [[-i*.02, i*.01] for i in range(60, -1, -1)]
        field = scene(obstacles=[(.435, .12)])
        self.assertTrue(field.pose_free(ORIGIN))
        self.assertIsNone(approach_path(scene(), points, .4))
        tail, info = approach_path(field, points, .4)
        self.assertEqual(info['original_tail'], points[info['index']:])
        self.assertEqual(tail[-1], points[-1])
        self.assertEqual(tail[-2][1], 0.)
        for k in ('direction', 'station', 'entry'):
            setattr(field, k, True)
            self.assertIsNone(approach_path(field, points, .4))
            setattr(field, k, None)
        self.assertIsNone(approach_path(field, points[:-1], .4))
