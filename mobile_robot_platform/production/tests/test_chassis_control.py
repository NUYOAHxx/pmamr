"""Controller regressions with the production 60 Hz motion integrator, without ROS."""
import json
import math
from pathlib import Path
import tempfile
import unittest

from vehicle_core.batch import metrics

from vehicle_core import drive
from vehicle_core.carter import navigation_model
from vehicle_core.course import DT
from vehicle_core.model import MODELS, Pose, STOP, Twist, wrap


class ControlDiagnostics(unittest.TestCase):
    def test_time_excludes_yields_and_stops_and_fine_angle_wraps(self):
        model = MODELS['dual_steer']
        case = dict(vehicle={'model': model.name}, vehicle_model=model.snapshot(), map_from_world=[0,0,0])
        rows = []
        for ms, mode in [(0, 'stopped'), (10, 'tracking'), (40, 'aligning'), (50, 'braking_for_steer'),
                         (90, 'unreachable'), (120, 'aligning'), (150, 'aligning'), (160, 'fine'), (180, 'fine')]:
            yaw = math.radians(-179 if ms == 180 else 179)
            rows.append(dict(phase='fine' if mode=='fine' else 'nav', stamp_ns=ms*1000000,
                             drive_vxyw=[0,0,0], demand_vxyw=[0 if ms==150 else .1,0,0], actuation=mode,
                             yielding=ms==120, xyz=[0,0,0], xyzw=[0.,0.,math.sin(yaw/2),math.cos(yaw/2)]))
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root/'ros_trial.json').write_text('{}')
            (root/'raw_gt.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows))
            result = metrics(root, case)
        self.assertAlmostEqual(result['nav_steer_demand_s'], .09)
        self.assertAlmostEqual(result['nav_align_s'], .03)
        self.assertAlmostEqual(result['nav_steer_brake_s'], .01)
        self.assertAlmostEqual(result['nav_unreachable_s'], .04)
        self.assertAlmostEqual(result['fine_peak_turn_deg'], 2.)


class SteeringTracking(unittest.TestCase):
    def test_direction_ripple_without_steer_brake_cycle(self):
        for name in ('dual_steer', 'orthogonal_omni', 'mecanum'):
            for period in (1, 2, 3, 6):
                with self.subTest(model=name, period=period):
                    model = MODELS[name]
                    state = drive.Actuation.stopped(model)
                    pose = Pose(0, 0, 0)
                    for i in range(600):
                        angle = math.radians(30 + 3 * ((i // period) % 2))
                        cmd = Twist(.2 * math.cos(angle), vy=.2 * math.sin(angle))
                        pose, state, _ = drive.motion_step(model, pose, state, cmd, DT)
                    self.assertGreater(math.hypot(pose.x, pose.y), 1.8)
                    self.assertAlmostEqual(pose.yaw, 0.)

    def test_rolling_turn_is_one_feasible_body_twist(self):
        model = MODELS['dual_steer']
        state = drive.Actuation.stopped(model)
        for tick in range(180):
            cmd = Twist(.22, .05 if tick % 2 else .025, .021 if tick % 2 else .01)
            old = state
            state = drive.actuate(model, old, cmd, DT)
            self.assertLessEqual(math.hypot(state.twist.v-old.twist.v, state.twist.vy-old.twist.vy),
                                 model.linear_accel * DT + 1e-10)
            self.assertLessEqual(abs(state.twist.w-old.twist.w), model.angular_accel * DT + 1e-10)
            for wheel, a, b, rate, (vx, vy) in zip(model.wheels, old.steers, state.steers, state.rates,
                                                   drive.contacts(model, state.twist), strict=True):
                self.assertLessEqual(abs(b-a), wheel.steer_rate * DT + 1e-10)
                speed = rate * wheel.motor_sign * wheel.radius
                self.assertAlmostEqual(vx, speed * math.cos(b + wheel.yaw))
                self.assertAlmostEqual(vy, speed * math.sin(b + wheel.yaw))
            if tick > 60:
                self.assertGreater(state.twist.v, .18)
        for _ in range(60):
            if state.twist == STOP:
                break
            old = state
            state = drive.actuate(model, old, STOP, DT)
            self.assertLess(state.twist.speed, old.twist.speed)
        self.assertEqual(state.twist, STOP)

    def test_stop_cancels_alignment_and_new_axis_cannot_launch_old_motion(self):
        model = MODELS['dual_steer']
        state = drive.actuate(model, drive.Actuation.stopped(model), Twist(.2, vy=.2), DT)
        self.assertEqual(state.mode, 'aligning')
        for stopped in (drive.actuate(model, state, STOP, DT), state.lock()):
            self.assertEqual(stopped.twist, STOP)
            self.assertEqual(stopped.steers, state.steers)
            self.assertEqual(stopped.aim, STOP)
        for _ in range(40):
            state = drive.actuate(model, state, Twist(.1), DT)
            self.assertEqual(state.twist.vy, 0.)
        self.assertAlmostEqual(state.twist.v, .1)

    def test_at_steering_end_stop_brakes_instead_of_crossing_limit(self):
        model = MODELS['dual_steer']
        state = drive.Actuation.stopped(model)
        for angle in range(0, 106):
            theta = math.radians(angle)
            state = drive.actuate(model, state, Twist(.15*math.cos(theta), vy=.15*math.sin(theta)), DT)
        self.assertAlmostEqual(state.steers[0], model.wheels[0].steer_max)
        theta = math.radians(108)
        state = drive.actuate(model, state, Twist(.15*math.cos(theta), vy=.15*math.sin(theta)), DT)
        self.assertEqual(state.mode, 'braking_for_steer')
        self.assertLessEqual(state.steers[0], model.wheels[0].steer_max)


class DifferentialApproach(unittest.TestCase):
    def test_motion_step_is_independent_of_map_position(self):
        model = MODELS['differential']
        state = drive.Actuation.stopped(model)
        for _ in range(120):
            demand = Twist(model.forward)
            results = [drive.motion_step(model, Pose(x,0,0), state, demand, DT)
                       for x in (0., 1.99999, 2.)]
            self.assertEqual(results[0][1:], results[1][1:])
            self.assertEqual(results[0][1:], results[2][1:])
            state = results[0][1]
        self.assertGreater(state.twist.speed, .1)

    def test_use_remaining_forward_distance_before_reversing(self):
        model = MODELS['differential']
        controller = drive.PrecisionApproach(model, Pose(0,0,0), gate=False)
        controller.command(Pose(-.065,.003,0),STOP)
        self.assertEqual(controller.leg,'cross')

    def test_no_early_success_for_small_residual_or_last_second(self):
        model = MODELS['differential']
        goal = Pose(0., 0., 0.)
        near = Pose(0., .001, 0.)
        controller = drive.PrecisionApproach(model, goal, gate=False)
        self.assertFalse(controller.command(near, STOP)[1])
        for gate, station in ((True, False), (False, True)):
            controller = drive.PrecisionApproach(model, goal, gate=gate, station=station)
            self.assertFalse(controller.command(near, STOP)[1])
        controller = drive.PrecisionApproach(model, goal, gate=True)
        self.assertFalse(controller.command(near, STOP, finishing=True)[1])
        controller = drive.PrecisionApproach(model, goal, gate=False)
        self.assertFalse(controller.command(Pose(0., .002, 0.), STOP)[1])
        controller = drive.PrecisionApproach(model, goal, gate=False)
        self.assertFalse(controller.command(Pose(0., .003, -.008), STOP)[1])

    def test_rear_obstruction_does_not_allow_a_reverse_step(self):
        model = MODELS['differential']
        controller = drive.PrecisionApproach(model, Pose(0., 0., 0.), gate=True)
        pose = Pose(0., -.005, 0.)
        cmd, done = controller.command(pose, STOP)
        self.assertFalse(done)
        self.assertLess(cmd.v, 0.)
        new, state, hits = drive.checked_step(model, pose, drive.Actuation.stopped(model), cmd, DT,
                                               lambda p, travel: ['rear'] if travel else [])
        self.assertEqual((new, state.mode, state.twist, hits), (pose, 'locked', STOP, ['rear']))

    def test_all_models_reach_gate_with_offset_and_interleaved_updates(self):
        goal = Pose(.1, -.15, .8)
        for model in (*MODELS.values(), navigation_model()):
            for x, y, yaw in ((.08, .045, .1), (-.09, -.03, -.09), (-.16, .002, 0.), (.001, 0., .01)):
                with self.subTest(model=model.name, start=(x,y,yaw)):
                    approach = drive.PrecisionApproach(model, goal, gate=True)
                    pose = goal.compose(Pose(x, y, yaw))
                    state = drive.Actuation.stopped(model)
                    for tick in range(40 * 60):
                        if tick % 3 == 0:
                            cmd, done = approach.command(pose, state.twist)
                            if done:
                                break
                        pose, state, _ = drive.motion_step(model, pose, state, cmd, DT)
                    self.assertTrue(done)
                    self.assertEqual(state.twist, STOP)
                    self.assertLess(math.hypot(pose.x-goal.x, pose.y-goal.y), .0001)
                    self.assertLess(abs(wrap(pose.yaw-goal.yaw)), .0002)

    def test_five_mm_side_error_keeps_front_out_of_machine(self):
        for model in (MODELS['differential'], navigation_model()):
            for side in (-.005, .005):
                for period in (1, 3, 6):
                    with self.subTest(model=model.name, side=side, period=period):
                        target = Pose(1., -2., math.pi - .01)
                        start = target.compose(Pose(0., side, 0.))
                        pose = model.base(start)
                        goal = model.base(target)
                        state = drive.Actuation.stopped(model)
                        approach = drive.PrecisionApproach(model, goal, gate=True)
                        front = max(x for x, _ in model.footprint)
                        for tick in range(40 * 60):
                            if tick % period == 0:
                                cmd, done = approach.command(pose, state.twist)
                                self.assertEqual(cmd.vy, 0.)
                                if done:
                                    break
                            pose, state, _ = drive.motion_step(model, pose, state, cmd, DT)
                            error = goal.inverse().compose(pose)
                            self.assertLess(abs(error.yaw), math.radians(6))
                            self.assertLessEqual(max(error.compose(Pose(x,y,0)).x for x,y in model.footprint),
                                                 front + .002)
                        self.assertTrue(done)
                        self.assertEqual(state.twist, STOP)
                        got = model.center(pose)
                        self.assertLess(math.hypot(got.x-target.x, got.y-target.y), .0001)
                        self.assertLess(abs(wrap(got.yaw-target.yaw)), .0002)
