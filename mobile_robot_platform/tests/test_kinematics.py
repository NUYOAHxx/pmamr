"""M03. Synthetic wheel layouts using the shared immutable SI types."""
from dataclasses import replace
from math import hypot, pi, radians
import unittest

from core.kinematics import Kinematics, KinematicsError
from core.models import Envelope, Limits, Pose2D, Vehicle, Wheel


LIMITS = Limits(.8, .5, .5, .05, pi/3, .5, pi/2)
ZERO = (0., 0., 0.)
LAYOUTS = {
    "diff": [(0, .2, 0), (0, -.2, 0)],
    "mecanum": [(.3, .2, 0), (.3, -.2, 0), (-.3, .2, 0), (-.3, -.2, 0)],
    "omni4": [(0, .2, 0), (0, -.2, 0), (.3, 0, pi/2), (-.3, 0, pi/2)],
    "dual_steer": [(.18, .11, 0), (-.23, -.09, 0)],
}


def vehicle(drive, **changes):
    steer = drive == "dual_steer"
    mecanum = drive == "mecanum"
    wheels = []
    for i, (x, y, yaw) in enumerate(LAYOUTS[drive]):
        wheel = Wheel(str(i), (x, y, -.225), .2, .04, yaw,
                      (-1, 0, 0) if yaw else (0, 1, 0),
                      pi/4 if mecanum else None,
                      (-1, 1, 1, -1)[i] if mecanum else None,
                      f"d{i}", 1, 30.,
                      f"s{i}" if steer else None, 1 if steer else None,
                      0. if steer else None, -pi if steer else None,
                      pi if steer else None, pi if steer else None)
        wheels.append(replace(wheel, **changes))
    return Vehicle("parametric", drive, Envelope(.81, .51, .65), 0.,
                   Pose2D(*ZERO), 0., tuple(wheels), None, None, (), ())


class KinematicsTest(unittest.TestCase):
    def close(self, actual, expected):
        self.assertEqual(len(actual), len(expected))
        for a, b in zip(actual, expected):
            self.assertAlmostEqual(a, b, places=10)

    def test_known_rates(self):
        for drive, expected in {
            "diff": [(1, 1), None, (-2, 2)],
            "mecanum": [(1, 1, 1, 1), (-1, 1, 1, -1), (-5, 5, -5, 5)],
            "omni4": [(1, 1, 0, 0), (0, 0, 1, 1), (-2, 2, 3, -3)],
        }.items():
            model = Kinematics(vehicle(drive), LIMITS)
            for cmd, rates in zip([(.1, 0, 0), (0, .1, 0), (0, 0, 1)], expected):
                if rates is None:
                    with self.assertRaises(KinematicsError):
                        model.step(cmd, .1)
                else:
                    self.close(model.inverse(cmd)[0], rates)
                    self.close(model.forward(rates), cmd)

    def test_roundtrip_and_sequential_limits(self):
        for drive in LAYOUTS:
            model = Kinematics(vehicle(drive), LIMITS)
            state = None
            lateral = 0 if drive == "diff" else 1
            for cmd in [(2, 0, 0), (-1, 0, 0), (0, lateral, 0),
                        (0, 0, 3), (.2, -.3*lateral, .5), (2, lateral, -4), ZERO]:
                with self.subTest(drive=drive, cmd=cmd):
                    self.close(model.forward(*model.inverse(cmd)), cmd)
                    for _ in range(60):
                        prev = state.actual if state else ZERO
                        angles = state.steer_rad if state else model.initial
                        state = model.step(cmd, .1, state)
                        x, y, z = state.actual
                        self.assertLessEqual(hypot(x-prev[0], y-prev[1]), .05+1e-10)
                        self.assertTrue(-.500001 <= x <= .800001)
                        self.assertLessEqual(abs(y), .500001)
                        self.assertLessEqual(abs(z), pi/3+1e-10)
                        for a, b in zip(state.steer_rad, angles):
                            self.assertLessEqual(abs(a-b), radians(9)+1e-10)
                    factor = max(1, cmd[0]/.8, -cmd[0]/.5, abs(cmd[1])/.5,
                                 abs(cmd[2])/(pi/3))
                    self.close(state.actual, [v/factor for v in cmd])

    def test_nonstandard_roller_angle(self):
        model = Kinematics(vehicle("mecanum", roller_angle_rad=pi/6), LIMITS)
        h = 3 ** .5
        self.close(model.inverse((0, .1, 0))[0], (-h, h, h, -h))

    def test_steering(self):
        model = Kinematics(vehicle("dual_steer"), LIMITS)
        state = model.step((0, .2, 0), .1)
        self.close(state.steer_rad, [radians(9)]*2)
        self.close(state.actual, ZERO)
        self.close(model.step(ZERO, .1, state).steer_rad, state.steer_rad)
        self.close(model.inverse((-.2, 0, 0))[0], (-2, -2))
        rates, angles = model.inverse((.11, -.18, 1), (.42, 0))
        self.assertEqual(rates[0], 0.)
        self.assertEqual(angles[0], .42)
        self.close(model.forward(rates, angles), (.11, -.18, 1))

    def test_steer_at_stop_and_limit(self):
        model = Kinematics(vehicle("dual_steer", steer_min_rad=-pi/2,
                                   steer_max_rad=pi/2), LIMITS)
        state = model.step((.3, 0, 0), 1.)
        state = model.step((0, .1, 0), .1, state)
        self.assertEqual(state.status, "braking")
        self.close(state.actual, (.25, 0, 0))
        self.close(state.steer_rad, (0, 0))
        rates, angles = model.inverse((0, -.1, 0), (pi/2, pi/2))
        self.close(angles, (pi/2, pi/2))
        self.close(rates, (-1, -1))

    def test_steering_calibration(self):
        model = Kinematics(vehicle("dual_steer", steer_sign=-1, steer_zero_rad=.2,
                                   steer_max_radps=.3, steer_min_rad=-.1,
                                   steer_max_rad=.4), LIMITS)
        cmd = (.2, .04, 0)
        self.close(model.step(cmd, .1).steer_rad, (.17, .17))
        self.close(model.forward(*model.inverse(cmd)), cmd)
        with self.assertRaises(KinematicsError):
            model.inverse((0, .1, 0))

    def test_saturation_and_fine_mode(self):
        v = vehicle("diff")
        left = replace(v.wheels[0], drive_sign=-1, drive_max_radps=1)
        model = Kinematics(replace(v, wheels=(left, v.wheels[1])), LIMITS)
        step = model.step((.5, 0, .5), 1.)
        self.close(step.wheel_radps, (-1, 1.5))
        self.close(step.actual, (.125, 0., .125))
        model = Kinematics(vehicle("omni4"), LIMITS)
        self.close(model.step((.3, .4, 0), 1., fine=True).actual, (.03, .04, 0))
        fast = model.step((.4, 0, 0), 1.)
        with self.assertRaises(KinematicsError):
            model.step(ZERO, .1, fast, fine=True)

    def test_invalid(self):
        for drive in LAYOUTS:
            with self.assertRaises(KinematicsError):
                Kinematics(vehicle(drive, xyz_m=ZERO), LIMITS)
        model = Kinematics(vehicle("mecanum"), LIMITS)
        for cmd, dt in [(ZERO, 0), (ZERO, -1), ((0, float("nan"), 0), .1),
                        ((1, 2), .1), (ZERO, float("inf"))]:
            with self.assertRaises(KinematicsError):
                model.step(cmd, dt)
        with self.assertRaises(KinematicsError):
            model.forward((1, 0, 0, 0))
        with self.assertRaises(KinematicsError):
            Kinematics(vehicle("dual_steer"), LIMITS).forward((1, 0), (0, 0))
