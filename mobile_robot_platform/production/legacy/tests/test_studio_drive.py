"""Independent regression checks for the studio driving adapter."""
import copy
import math
import unittest

from core.kinematics import Kinematics
from studio.config import models, presets
from studio.drive import step


class Driving(unittest.TestCase):
    def setUp(self):
        self.p = presets()
        self.scene = dict(start=dict(x=0, y=0, yaw=0), obstacles=[])

    def run_frame(self, drive="diff", state=None, dt=.1, **cmd):
        payload = dict(params=self.p[drive], scene=self.scene, dt=dt,
                       state=state, cmd={**dict(vx=0, vy=0, wz=0), **cmd})
        saved = copy.deepcopy(payload)
        result = step(payload)
        self.assertEqual(payload, saved)
        return result

    def test_four_models(self):
        for name, p in self.p.items():
            with self.subTest(name=name):
                solution = Kinematics(*models(p)).step((.7, 0, .3), .1)
                frame = self.run_frame(name, vx=.7, wz=.3)
                self.assertEqual(tuple(w["speed"] for w in frame["wheels"]), solution.wheel_radps)
                self.assertEqual(frame["status"], solution.status)
                self.assertIsNone(frame["clearance"])

    def test_control(self):
        self.assertEqual(self.run_frame(vy=.5)["status"], "lateral_blocked")
        self.assertEqual(self.run_frame(vy=.5)["y"], 0)
        self.p["diff"]["max_wheel_speed"] = .3
        s = self.run_frame(vx=1)
        self.assertAlmostEqual(s["wheels"][0]["speed"], .3)
        stopped = self.run_frame(state=s, stop=True, vx=1)
        self.assertEqual(stopped["x"], s["x"])
        self.assertEqual(stopped["vx"], 0)

    def test_steering(self):
        s = self.run_frame("dual_steer", vy=.5)
        self.assertEqual(s["y"], 0)
        self.assertAlmostEqual(s["wheels"][0]["steer"], math.pi/20)
        for _ in range(11):
            s = self.run_frame("dual_steer", state=s, vy=.5)
        self.assertGreater(s["y"], 0)
        self.assertAlmostEqual(s["x"], 0)

    def test_rotated_obstacle_and_diagonal_gap(self):
        self.scene["obstacles"] = [dict(x=.805, y=.855, length=.4, width=.2, yaw=math.pi/2)]
        self.assertAlmostEqual(self.run_frame(dt=0)["clearance"], .5)
        self.scene["obstacles"][0].update(x=.505, y=0)
        self.assertTrue(self.run_frame(dt=0)["collision"])
        self.scene["obstacles"][0].update(x=.4)
        self.assertLess(self.run_frame(dt=0)["clearance"], 0)

    def test_cross_thin_wall(self):
        self.scene["start"]["yaw"] = math.pi/2
        self.scene["obstacles"] = [dict(x=0, y=.6, length=1, width=.001, yaw=0)]
        s = self.run_frame(dt=2, vx=.8)
        self.assertTrue(s["collision"])
        self.assertAlmostEqual(s["y"], .1945, delta=1e-6)
        self.assertEqual(s["vx"], 0)

    def test_corner_sweep(self):
        self.scene["obstacles"] = [dict(x=.47, y=0, length=.005, width=.01, yaw=0)]
        s = self.run_frame(dt=1, wz=1)
        self.assertTrue(s["collision"])
        self.assertLess(s["yaw"], .6)
        self.assertGreater(s["yaw"], .1)
