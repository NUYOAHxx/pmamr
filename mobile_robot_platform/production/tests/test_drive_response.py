import math
import unittest

from tools.drive_response import DriveRise
from vehicle_core.model import STOP, Twist


class DriveRiseTests(unittest.TestCase):
    def test_disabled_is_identity_and_bad_values_are_rejected(self):
        cmd = Twist(.2, .4, -.1)
        self.assertIs(DriveRise(0, .5).apply(cmd, .1), cmd)
        for invalid in (-1, 301, True, 1.5):
            with self.assertRaises(ValueError):
                DriveRise(invalid, .5)
        for invalid in (0., math.inf, math.nan):
            with self.assertRaises(ValueError):
                DriveRise(80, invalid)

    def test_same_step_response_at_fine_and_coarse_cadence(self):
        cmd = Twist(.5, -.3, .1)
        for steps in (1, 5, 80):
            response = DriveRise(80, .55)
            for _ in range(steps):
                result = response.apply(cmd, .08/steps)
            for v, target in zip(result.vector, cmd.vector, strict=True):
                self.assertAlmostEqual(v, target*(1-math.exp(-1)))
            self.assertEqual(response.evidence()['affected'], steps)
            slow = Twist(.05, -.03, .01)
            self.assertEqual(response.apply(slow, .01), slow)
            self.assertEqual(response.apply(STOP, .001), STOP)
            self.assertLess(response.apply(cmd, .001).v, .01)

    def test_small_lateral_and_angular_jitter_does_not_restart_acceleration(self):
        response = DriveRise(80, .6)
        for i in range(120):
            command = Twist(.45, .002*(-1)**i, .0001*(-1)**i)
            result = response.apply(command, 1./60)
            self.assertLessEqual(result.v, command.v)
            self.assertAlmostEqual(result.w * command.v, command.w * result.v)
        self.assertGreater(result.v, .449)
        reverse = response.apply(Twist(-.45, 0.), .01)
        self.assertTrue(-.1 < reverse.v < 0.)
