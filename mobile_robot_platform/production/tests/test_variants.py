import json
import math
import unittest

from test_production import Files
from vehicle_core.course import DT, load_case, prepare, read_json, verify_run, write_json
from vehicle_core.drive import Actuation, actuate, checked_step, contacts, fine_command, motion_step, target_heading
from vehicle_core.model import MODEL, MODELS, STOP, Pose, Twist, load_model, wrap
from vehicle_core.nav_config import nav_parameters, parameter_yaml
from vehicle_core.protocol import NANO, Ownership


FIXED_OMNI = ('mecanum', 'orthogonal_omni')
HOLONOMIC = (*FIXED_OMNI, 'dual_steer')


class WheelKinematics(unittest.TestCase):
    def assert_twist(self, obtained, expected):
        for value, goal in zip(obtained.vector, expected.vector):
            self.assertAlmostEqual(value, goal, places=8)

    def test_fixed_omni_pure_axes_sign_and_inverse_round_trip(self):
        for name in FIXED_OMNI:
            with self.subTest(vehicle=name):
                model = load_model({'model': name})
                for twist, signs in ((Twist(.4, 0), (1, 1, 1, 1)), (Twist(0, 0, .33), (-1, 1, 1, -1)),
                                     (Twist(0, .8), (-1, 1, -1, 1))):
                    rates = model.wheel_rates(twist)
                    self.assertEqual(tuple(math.copysign(1, r) for r in rates), signs)
                    self.assert_twist(model.forward_map(rates, (0.,) * 4), twist)
                for twist in (Twist(.31, .8, -.22), Twist(-.15, -.7, .3), Twist(0, 0, -.5)):
                    self.assert_twist(model.forward_map(model.wheel_rates(twist), (0.,) * 4), twist)

    def test_per_wheel_radius_polarity_and_rpm_saturation_preserve_direction(self):
        for name in FIXED_OMNI:
            with self.subTest(vehicle=name):
                model = load_model({'model': name, 'overrides': {'wheels': {'FrontLeft': {
                    'radius': .082, 'width': .043, 'motor_sign': -1, 'max_rad_s': 1.2}}}})
                demand = Twist(.63, -.42, .15)
                actual = actuate(model, Actuation.stopped(model), demand, 1.0)
                scale = actual.twist.v / demand.v
                self.assertLess(scale, 1.0)
                self.assertLess(actual.rates[0], 0)
                self.assertAlmostEqual(abs(actual.rates[0]), 1.2)
                self.assert_twist(actual.twist, demand.scale(scale))
                self.assert_twist(model.forward_map(actual.rates, actual.steers), actual.twist)

    def test_every_holonomic_model_translates_sideways_and_rotates_without_xy_drift(self):
        for name in HOLONOMIC:
            model = MODELS[name]
            for demand in (Twist.from_vector((0, .7, 0)), Twist(0., .8)):
                with self.subTest(vehicle=name, demand=demand):
                    pose = Pose(0, 0, 0)
                    state = Actuation.stopped(model)
                    for _ in range(150):
                        pose, state, _ = motion_step(model, pose, state, demand, DT)
                    if demand.vy:
                        self.assertGreater(pose.y, .20)
                        self.assertAlmostEqual(pose.x, 0.)
                        self.assertAlmostEqual(pose.yaw, 0.)
                        self.assertAlmostEqual(state.twist.vy, .5)
                    else:
                        self.assertGreater(pose.yaw, .50)
                        self.assertAlmostEqual(math.hypot(pose.x, pose.y), 0.)
                        self.assertAlmostEqual(state.twist.w, .8)
                    self.assert_twist(model.forward_map(state.rates, state.steers), state.twist)

    def test_each_type_uses_executed_wheels_and_blocks_a_detected_sweep(self):
        for name, model in MODELS.items():
            with self.subTest(vehicle=name):
                start = Pose(1, 2, .8)
                state = Actuation.stopped(model)
                next_pose, stopped, hits = checked_step(model, start, state, Twist(.35), DT,
                                                       lambda _, padding: ['/Wall'] if padding > 0 else [])
                self.assertEqual(next_pose, start)
                self.assertEqual(stopped.twist, STOP)
                self.assertEqual(hits, ['/Wall'])
                self.assertEqual(stopped.mode, 'locked')

    def test_holonomic_precision_uses_body_offsets_and_converges(self):
        for name in HOLONOMIC:
            with self.subTest(vehicle=name):
                model = load_model({'model': name, 'overrides': {'center_x': .12, 'center_y': -.055}})
                target_center = Pose(.3, .15, math.pi - .04)
                target = model.base(target_center)
                pose = Pose(target.x + .08, target.y - .11, -.9)
                state = Actuation.stopped(model)
                for _ in range(1800):
                    demand, done = fine_command(model, pose, target, state.twist)
                    if done:
                        break
                    self.assertLessEqual(demand.speed, .05 + 1e-12)
                    pose, state, _ = motion_step(model, pose, state, demand, DT)
                self.assertTrue(done)
                center = model.center(pose)
                self.assertLessEqual(math.hypot(center.x - target_center.x, center.y - target_center.y), .003)
                self.assertLessEqual(abs(wrap(center.yaw - target_center.yaw)), math.pi / 60)


class DualSteering(unittest.TestCase):
    model = MODELS['dual_steer']

    def test_standstill_steers_at_90_deg_per_second_before_lateral_motion(self):
        state = Actuation.stopped(self.model)
        start = Pose(0, 0, 0)
        pose = start
        demand = Twist(0, 0, .5)
        for _ in range(60):
            old_steers = state.steers
            pose, state, expansion = motion_step(self.model, pose, state, demand, DT)
            self.assertEqual(pose, start)
            self.assertEqual(state.twist, STOP)
            self.assertFalse(any(state.rates))
            self.assertEqual(expansion, 0)
            self.assertTrue(all(abs(b - a) <= DT * math.pi / 2 + 1e-12
                                for a, b in zip(old_steers, state.steers)))
        pose, state, _ = motion_step(self.model, pose, state, demand, DT)
        self.assertGreater(pose.y, 0)
        self.assertTrue(all(abs(angle - math.pi / 2) < 1e-9 for angle in state.steers))

    def test_unreachable_heading_respects_limits_and_stays_stopped(self):
        limits = {'steer_min': -.4, 'steer_max': .4}
        model = load_model({'model': 'dual_steer', 'overrides': {'wheels': {'FrontLeft': limits}}})
        state = Actuation.stopped(model)
        for _ in range(120):
            state = actuate(model, state, Twist(0, 0, .5), DT)
        self.assertEqual(state.mode, 'unreachable')
        self.assertEqual(state.twist, STOP)
        self.assertFalse(any(state.rates))
        self.assertFalse(any(state.steers))
        self.assertIsNone(target_heading(model.wheels[0], 0, 0, .5))

    def test_heading_at_joint_limit_and_flip_keep_contact_vector(self):
        wheel = self.model.wheels[0]
        angle = wheel.steer_max
        at_max = target_heading(wheel, angle - .01, math.cos(angle), math.sin(angle))
        self.assertAlmostEqual(at_max[0], angle)
        self.assertGreater(at_max[1], 0)
        heading = angle + .20
        target = target_heading(wheel, angle, math.cos(heading), math.sin(heading))
        self.assertTrue(wheel.steer_min <= target[0] <= wheel.steer_max)
        self.assertLess(target[1], 0)
        self.assertAlmostEqual(target[1] * math.cos(target[0]), math.cos(heading))
        self.assertAlmostEqual(target[1] * math.sin(target[0]), math.sin(heading))

    def test_misaligned_new_command_brakes_then_reorients(self):
        demand = Twist(.04)
        state = Actuation.stopped(self.model)
        for _ in range(10):
            state = actuate(self.model, state, demand, DT)
        old = state
        demand = Twist(0, 0, .5)
        state = actuate(self.model, state, demand, DT)
        self.assertEqual(state.mode, 'braking_for_steer')
        self.assertEqual(state.twist.vy, 0)
        self.assertEqual(state.steers, old.steers)
        self.assertAlmostEqual(old.twist.v - state.twist.v, self.model.linear_accel * DT)
        for _ in range(20):
            if state.twist == STOP:
                break
            state = actuate(self.model, state, demand, DT)
        self.assertEqual(state.twist, STOP)
        aligned = actuate(self.model, state, demand, DT)
        self.assertEqual(aligned.mode, 'aligning')
        self.assertEqual(aligned.twist, STOP)

    def test_reverse_uses_negative_motor_rate_without_spinning_joint(self):
        state = Actuation.stopped(self.model)
        for speed in (.3, -.3):
            for _ in range(90):
                state = actuate(self.model, state, Twist(speed), DT)
            self.assertAlmostEqual(state.twist.v, speed)
            self.assertTrue(all(abs(angle) < 1e-12 for angle in state.steers))
            self.assertTrue(all(rate * speed > 0 for rate in state.rates))

    def test_mixed_contact_map_and_velocity_saturation(self):
        model = load_model({'model': 'dual_steer', 'overrides': {'wheels': {'RearRight': {'max_rad_s': 2, 'motor_sign': -1}}}})
        demand = Twist(.37, .5, -.22)
        state = Actuation.stopped(model)
        for _ in range(140):
            state = actuate(model, state, demand, DT)
        self.assertAlmostEqual(abs(state.rates[-1]), 2)
        self.assertGreater(state.twist.v, 0.)
        self.assertAlmostEqual(state.twist.vy / state.twist.v, demand.vy / demand.v)
        self.assertAlmostEqual(state.twist.w / state.twist.v, demand.w / demand.v)
        result = model.forward_map(state.rates, state.steers)
        for actual, reconstructed in zip(state.twist.vector, result.vector):
            self.assertAlmostEqual(actual, reconstructed)
        for wheel, rate, angle, vector in zip(model.wheels, state.rates, state.steers, contacts(model, result)):
            speed = rate * wheel.radius * wheel.motor_sign
            self.assertAlmostEqual(vector[0], speed * math.cos(wheel.yaw + angle))
            self.assertAlmostEqual(vector[1], speed * math.sin(wheel.yaw + angle))


class VariantConfiguration(Files):
    def test_model_selection_drives_each_prepared_nav2_config(self):
        for index, name in enumerate(MODELS):
            with self.subTest(vehicle=name):
                self.settings['vehicle'] = {'model': name}
                write_json(self.course, self.settings)
                run = self.work / str(index)
                prepare(self.course, run)
                case = verify_run(run)
                configured = nav_parameters(case)
                self.assertEqual(case.model.name, name)
                self.assertEqual(case.settings['vehicle_model'], case.model.snapshot())
                self.assertEqual((run / 'nav2.yaml').read_text(), parameter_yaml(configured))
                dwb = configured['controller_server']['ros__parameters']['FollowPath']
                import xml.etree.ElementTree as ET
                tree = ET.parse(run/'replan.xml')
                selector = tree.find('.//ControllerSelector')
                if case.model.holonomic:
                    self.assertEqual(selector.get('default_controller'),'FollowPath')
                    self.assertEqual(selector.get('selected_controller'),tree.find('.//FollowPath').get('controller_id'))
                    self.assertEqual(selector.get('topic_name'),'travel_controller')
                else:
                    self.assertIsNone(selector)
                self.assertEqual(dwb['max_vel_y'], 0.)
                self.assertEqual(dwb['min_vel_y'], 0.)
                self.assertEqual(dwb['vy_samples'], 1)
                self.assertEqual(configured['planner_server']['ros__parameters']['GridBased']['use_astar'], case.model.holonomic)
                self.assertEqual(configured['velocity_smoother']['ros__parameters']['max_velocity'][1], case.model.lateral)
                footprint = configured['local_costmap']['local_costmap']['ros__parameters']['footprint']
                self.assertEqual(json.loads(footprint), case.model.footprint)

    def test_steering_envelope_controls_nav_footprint_and_map_rejection(self):
        self.settings['vehicle'] = {'model': 'dual_steer', 'overrides': {'wheels': {'FrontLeft': {
            'x': .43, 'y': .245, 'joint_radius': .115}}, 'center_x': .06, 'center_y': -.03}}
        write_json(self.course, self.settings)
        case = load_case(self.course)
        model = case.model
        self.assertGreater(model.envelope[2], model.length / 2)
        self.assertAlmostEqual(model.envelope[3], .36)
        shape, half_x, half_y = model.envelope_pose(Pose(0, 0, 0))
        self.assertAlmostEqual(shape.y + half_y, .36)
        self.assertAlmostEqual(shape.x + half_x, .545)
        near_wall = Pose(1.29, 0., 0.)
        self.assertTrue(case.grid.footprint_free(near_wall, MODEL))
        self.assertFalse(case.grid.footprint_free(near_wall, model))

    def test_missing_invalid_or_misassembled_vehicle_refused(self):
        for selection in (None, {'model': 'not-a-model'}, {'model': 'mecanum', 'overrides': {'lateral': .51}},
                          {'model': 'orthogonal_omni', 'overrides': {'wheels': {'FrontRight': {'yaw': 0.}}}},
                          {'model': 'dual_steer', 'overrides': {'wheels': {'RearRight': {'steer_min': .2}}}}):
            self.settings['vehicle'] = selection
            write_json(self.course, self.settings)
            with self.subTest(selection=selection), self.assertRaises(ValueError):
                load_case(self.course)

    def test_stamped_ownership_only_accepts_lateral_for_holonomic_models(self):
        for name, model in MODELS.items():
            with self.subTest(vehicle=name):
                control = Ownership('case', model)
                control.check_clock(NANO, 1.)
                for seq, kind, fields in ((1, 'hello', {'case_sha256': 'case'}), (2, 'reset', {}),
                                         (3, 'phase', {'phase': 'nav'}), (4, 'drive', {
                                             'phase': 'nav', 'source_ns': NANO, 'twist': [0., 2., 0., 0., 0., 0.]})):
                    control.receive(dict(kind=kind, seq=seq, ack_ns=NANO, **fields), 1., STOP)
                self.assertEqual(control.target(1.).vy, .5 if model.holonomic else 0.)
                self.assertEqual(control.fault is None, model.holonomic)


if __name__ == '__main__':
    unittest.main()
