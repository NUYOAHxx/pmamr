import unittest
from math import cos, sin

from evaluation.odometry import diagnostics


def sample(seconds, velocity, wheels=(1., -2.), reset=False):
    return dict(stamp_ns=int(seconds * 1e9), measured_vxyw=velocity, wheel_rad_s=wheels, reset=reset)


class Diagnostics(unittest.TestCase):
    def test_turn_with_constant_body_speed(self):
        result = diagnostics([sample(0, [2,0,1]), sample(1, [2,0,1])])
        self.assertIn('measured_vxyw', result['source'])
        self.assertIn('no IMU sensor', result['imu_proxy']['source'])
        self.assertEqual(result['imu_proxy']['peak_acceleration_xy_m_s2'], 2.)
        self.assertEqual(result['imu_proxy']['peak_abs_yaw_rate_rad_s'], 1.)
        self.assertEqual(result['odometry']['path_m'], 2.)
        for observed, expected in zip(result['odometry']['relative_xy_yaw'], [2*sin(1),2*(1-cos(1)),1.], strict=True):
            self.assertAlmostEqual(observed, expected)

    def test_reset_and_irregular_sampling(self):
        result = diagnostics([sample(0,[10,0,0]), sample(4,[0,0,0],reset=True),
                              sample(4.5,[0,1,0],(3,0)), sample(6,[0,1,0],(3,0))])
        self.assertEqual(result['intervals'], 2)
        self.assertEqual(result['duration_s'], 2.)
        self.assertEqual(result['odometry']['relative_xy_yaw'], [0.,2.,0.])
        self.assertEqual(result['odometry']['wheel_rotation_rad'], [5.5,-.5])
        self.assertEqual(result['imu_proxy']['peak_acceleration_xy_m_s2'], 2.)

    def test_invalid_or_insufficient_samples(self):
        first = sample(0,[0,0,0])
        for rows in ([], [first], [first, first], [first, sample(1,[0,0,0],reset=True)],
                     [first, sample(1,[0,float('nan'),0])], [first, sample(1,[0,0,0],(1,))],
                     [first, dict(stamp_ns=1)]):
            with self.subTest(rows=rows), self.assertRaises(ValueError):
                diagnostics(rows)
