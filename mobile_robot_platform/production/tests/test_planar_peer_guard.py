"""Pure kinematics checks. No ROS or running world is needed."""
from dataclasses import replace
import math
import unittest

from tools.planar_field import HEARTBEAT_S
from tools.planar_guard import REACTION_S
from tools.planar_peer_guard import _Stop, check_peer_braking
from vehicle_core.drive import Actuation, increment, motion_step
from vehicle_core.model import MODELS, Pose, STOP, Twist
from vehicle_core.traffic import overlap


DIFF = MODELS['differential']
OMNI = MODELS['mecanum']
STEER = MODELS['dual_steer']
ORIGIN = Pose(0., 0., 0.)
GAP = .03


def car(x=0., y=0., yaw=0., twist=STOP, model=DIFF):
    return model, Pose(x, y, yaw), twist


class PeerBrakingTests(unittest.TestCase):
    def blocked(self, first, second):
        for a, b in ((first, second), (second, first)):
            with self.assertRaisesRegex(ValueError, 'alpha.*beta'):
                check_peer_braking({'alpha': a, 'beta': b}, GAP)

    def clear(self, first, second):
        for a, b in ((first, second), (second, first)):
            self.assertIsNone(check_peer_braking({'alpha': a, 'beta': b}, GAP))

    def test_parked_closed_boundary_and_all_pairs(self):
        self.assertIsNone(check_peer_braking({}, GAP))
        self.assertIsNone(check_peer_braking({'one': car()}, GAP))
        self.clear(car(), car(x=DIFF.length + GAP + 1e-5))
        self.blocked(car(), car(x=DIFF.length + GAP))
        states = dict(one=car(-5.), two=car(5.), three=car(), four=car(1., twist=Twist(-.45)))
        original = states.copy()
        with self.assertRaisesRegex(ValueError, 'three.*four'):
            check_peer_braking(states, GAP)
        self.assertEqual(states, original)

    def test_hold_and_last_partial_tick_reach_a_parked_peer(self):
        # T = .1 s. A .25 s midpoint tick moves v*.125, even though
        # its output velocity is already zero. Include the command hold.
        moving = car(twist=Twist(.05))
        edge = DIFF.length + GAP + .05 * (REACTION_S + HEARTBEAT_S / 2)
        self.blocked(moving, car(edge))
        self.clear(moving, car(edge + 1e-5))
        # A steering drive uses the right endpoint, with no trapezoid excess.
        steering = car(twist=Twist(.05), model=STEER)
        self.clear(steering, car(edge, model=STEER))

    def test_reverse_and_strafe_use_body_axes(self):
        self.blocked(car(twist=Twist(-.4)), car(-1.))
        for model in (OMNI, MODELS['orthogonal_omni'], STEER):
            for sign in (-1, 1):
                with self.subTest(model=model.name, sign=sign):
                    moving = car(yaw=math.pi/2, twist=Twist(vy=sign*.4), model=model)
                    self.blocked(moving, car(-sign*.68, yaw=math.pi/2, model=model))
                    self.clear(moving, car(sign*.68, yaw=math.pi/2, model=model))

    def test_close_convoy_and_adjacent_lanes(self):
        for yaw in (0., 1.2):
            start = Pose(1., -1., yaw)
            lead = start.compose(Pose(DIFF.length + GAP + .08, 0., 0.))
            v = Twist(1.)
            self.clear((DIFF, start, v), (DIFF, lead, v))
            self.blocked((DIFF, start, v), (DIFF, lead, Twist(.6)))
        self.clear(car(twist=Twist(1.)), car(y=DIFF.width + GAP + .001, twist=Twist(-.45)))

    def test_equal_speed_leader_can_stop_sooner(self):
        # The leading steer drive covers .1875 m with four .25 s ticks.
        # The trailing fixed wheels cover .25 m even without reaction delay.
        self.blocked(car(twist=Twist(.5), model=OMNI),
                     car(OMNI.length + GAP + .05, twist=Twist(.5), model=STEER))

    def test_independent_reaction_times_in_a_convoy(self):
        # If only the follower holds its velocity, the gap shrinks by v*delay.
        v = Twist(.8)
        distance = DIFF.length + GAP + v.v * REACTION_S
        self.blocked(car(twist=v), car(distance - .001, twist=v))
        self.clear(car(twist=v), car(distance + .015, twist=v))

    def test_slow_yaw_deceleration_extends_a_strafing_turn(self):
        m = replace(OMNI, angular_accel=.3)
        s = replace(STEER, linear_accel=.65)
        turn = car(twist=Twist(.3, .7, .24), model=m)
        peer = car(.35, 1.2, .3, Twist(-.1, -.35, -.16), s)
        self.blocked(turn, peer)
        self.clear((OMNI, *turn[1:]), peer)
        self.clear(turn, car(.35, 1.4, .3, peer[2], s))

    def test_late_contact_after_the_leader_has_stopped(self):
        slow = replace(DIFF, linear_accel=.1)
        # At five seconds the rear has travelled at most 3.78 m. It still
        # has over a metre of braking distance left after that point.
        self.blocked(car(twist=Twist(1.), model=slow), car(5.5, twist=Twist(.1)))

    def test_head_on_collision_between_clear_endpoints(self):
        a = car(twist=Twist(1.2))
        b = car(1.5, yaw=math.pi, twist=Twist(1.2))
        for elapsed in (0., 1.2 + REACTION_S):
            boxes = [m.envelope_pose(increment(p, v, elapsed)) for m, p, v in (a, b)]
            self.assertFalse(overlap(*boxes, GAP))
        self.blocked(a, b)

    def test_crossing_depends_on_the_common_time(self):
        m = replace(OMNI, linear_accel=.2)
        north = car(y=-2.2, yaw=math.pi/2, twist=Twist(1.), model=m)
        self.blocked(car(-2.2, twist=Twist(1.), model=m), north)
        # Both sweeps pass through (0,0), but at disjoint times.
        self.clear(car(-.3, twist=Twist(1.), model=m), north)

    def test_diagonal_translation_does_not_fill_the_bounding_rectangle(self):
        m = replace(OMNI, linear_accel=.1)
        self.clear(car(twist=Twist(.4, vy=.4), model=m), car(1.6, -.2, model=m))

    def test_mid_turn_hits_only_an_offset_payload_corner(self):
        loaded = replace(DIFF, angular_accel=.5, payload=(.2, .2, .15, -.52, .22))
        pivot = Twist(w=1.)
        peer = car(-.78 - GAP - .3)
        stationary = DIFF.envelope_pose(peer[1])
        for arc, hit in ((0., False), (.4, True), (1. + REACTION_S, False)):
            box = loaded.envelope_pose(increment(ORIGIN, pivot, arc))
            self.assertEqual(overlap(box, stationary, GAP), hit)
        self.blocked((loaded, ORIGIN, pivot), peer)
        self.clear((DIFF, ORIGIN, pivot), peer)
        self.clear((loaded, ORIGIN, pivot), car(-1.18))
        # Even the farthest corner stays inside a circle of radius .807 m.
        # The peer's facing edge starts .845 m away and recedes slowly.
        self.clear((loaded, ORIGIN, pivot), car(-1.145, twist=Twist(-.01)))

    def test_opposing_pivots_sweep_their_rear_corners_together(self):
        m = replace(DIFF, angular_accel=.5)
        # Rear corners swing into the gap with opposite signs of yaw.
        first = car(yaw=math.pi, twist=Twist(w=1.), model=m)
        second = car(1.2, twist=Twist(w=-1.), model=m)
        for arc, hit in ((0., False), (.44, True), (1. + REACTION_S, False)):
            boxes = [model.envelope_pose(increment(pose, twist, arc))
                     for model, pose, twist in (first, second)]
            self.assertEqual(overlap(*boxes, GAP), hit)
        self.blocked(first, second)
        self.clear(first, car(1.26, twist=Twist(w=-1.), model=m))

    def test_windows_contain_actual_corners_through_irregular_stop_ticks(self):
        # Compare against drive.py, including within-tick motion, for both
        # angular- and translation-limited stops. The first tick may be long.
        for model in MODELS.values():
            for speed, yaw in ((.36, -.42), (.025, .85)):
                cmd = Twist(speed, yaw, -speed/2 if model.holonomic else 0.)
                state = Actuation.stopped(model)
                for _ in range(100):
                    _, state, _ = motion_step(model, ORIGIN, state, cmd, .02)
                self.assertNotEqual(state.twist, STOP)
                for delay in (0., REACTION_S/2, REACTION_S):
                    with self.subTest(model=model.name, cmd=cmd, delay=delay):
                        self.check_windows(model, state, delay)

    def check_windows(self, model, state, delay):
        base = Pose(.75, -.42, .7)
        brake = _Stop('drive', model, base, state.twist)
        pose = increment(base, state.twist, delay)
        t = delay
        for dt in [HEARTBEAT_S, .017, .135, .011]*8:
            dest, new, _ = motion_step(model, pose, state, STOP, dt)
            before, after = state.twist, new.twist
            velocity = after if model.steering else Twist.from_vector(
                tuple((x+y)/2 for x, y in zip(before.vector, after.vector, strict=True)))
            for part in (0., .25, .5, .9, 1.):
                actual = increment(pose, velocity, part*dt)
                stamp = t + part*dt
                center, w, h = brake.box(*brake.span(stamp, stamp))
                local = center.inverse().compose(actual)
                for x, y in model.footprint:
                    point = local.compose(Pose(x, y, 0.))
                    self.assertLessEqual(abs(point.x), w + 1e-10)
                    self.assertLessEqual(abs(point.y), h + 1e-10)
            pose, state, t = dest, new, t + dt
            if state.twist == STOP:
                return
        self.fail('drive did not stop')

    def test_nonfinite_states_and_invalid_limits_fail_closed(self):
        for bad in (car(x=math.nan), car(twist=Twist(w=math.inf)),
                    car(model=replace(DIFF, linear_accel=0.))):
            with self.assertRaises(ValueError):
                check_peer_braking({'bad': bad, 'far': car(100.)}, GAP)
        for margin in (-.01, math.nan, math.inf):
            with self.assertRaises(ValueError):
                check_peer_braking({}, margin)
