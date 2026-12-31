"""Body-centre contract and ROS action-to-drive integration (no Isaac dependency)."""
from math import cos, sin, radians
from pathlib import Path
from types import SimpleNamespace as NS
import unittest

from vehicle_core import course
from vehicle_core.drive import Actuation, motion_step
from vehicle_core.model import MODEL, Pose, Twist, STOP
from vehicle_core.nav_config import POINT_ARRIVAL


class Capture(unittest.TestCase):
    def test_limits(self):
        intent = dict(arrival_criterion=course.ARRIVAL_CRITERION, precision_stop=True)
        self.assertFalse(course.direct_arrival(intent, 0))
        for distance in (.05, .15, .2):
            course.check_capture(intent, 0, distance, 0.)
        for distance in (-1., .200001, float('nan')):
            with self.assertRaises(ValueError):
                course.check_capture(intent, 0, distance, 0.)
        point = dict(arrival_criterion=course.ARRIVAL_CRITERION, arrival_profile=POINT_ARRIVAL)
        self.assertTrue(course.direct_arrival(point, 0))
        course.check_capture(point, 0, .001, radians(1))
        for xy, yaw in ((.00101, 0), (0, radians(1.01))):
            with self.assertRaises(ValueError):
                course.check_capture(point, 0, xy, yaw)


class Bridge:
    """Jazzy messages with an immediate action response and a 60 Hz drive plant."""
    def __init__(self, offset):
        self.model = MODEL
        self.run_dir = Path('/tmp')
        self.case = NS(nav_goal=Pose(5., 6., 0.), entry_distance=0., map_from_world=Pose(0., 0., 0.),
                       settings=dict(arrival_criterion=course.ARRIVAL_CRITERION, precision_stop=True))
        self.action = NS(send_goal_async=self.goal)
        self.action_feedback = self.begin_route = lambda: None
        self.sample = dict(stamp_ns=1, seq=1, phase='ready')
        self.pose = MODEL.base(Pose(5.-offset, 6., 0.))
        self.current, self.demand = Actuation.stopped(MODEL), STOP
        self.tick()

    def goal(self, msg, **kwargs):
        self.sent = msg.pose.pose.position.x
        def ready(value):
            return NS(done=lambda: True, result=lambda: value)
        reply = ready(NS(status=4, result=NS(error_code=0)))
        return ready(NS(accepted=True, goal_id=NS(uuid=bytes(16)), get_result_async=lambda: reply))

    def stopped(self):
        return self.current.twist == STOP

    def send(self, kind, phase, **data):
        if kind == 'phase':
            self.sample.update(phase=phase, phase_stamp_ns=self.sample['stamp_ns'])
            self.demand = STOP
        else:
            x, y, _, _, _, w = data['twist']
            self.demand = Twist(x, w, y)

    def tick(self, **kwargs):
        self.pose, self.current, _ = motion_step(MODEL, self.pose, self.current, self.demand, course.DT)
        p = self.pose
        self.sample.update(seq=self.sample['seq']+1, stamp_ns=self.sample['stamp_ns']+16666667,
                           xyz=[p.x, p.y, 0.], xyzw=[0., 0., sin(p.yaw/2), cos(p.yaw/2)],
                           drive_vxyw=self.current.twist.vector)


class TrialHandoff(unittest.TestCase):
    def test_ros_trial(self):
        try:
            import rclpy
        except ImportError:
            self.skipTest('Run inside ROS 2 Jazzy with mrp_bringup on PYTHONPATH')
        from mrp_bringup.trial import Trial, TargetFailure
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        for offset in (.05, .15):
            b = Bridge(offset)
            trial = Trial(b, dict(events=[]))
            trial.navigate()
            self.assertAlmostEqual(b.sent, 5.12)
            self.assertAlmostEqual(trial.evidence['navigation_outcome']['center_error_m'], offset)
            trial.precise_stop()
            self.assertEqual(trial.evidence['fine_exit'], 'converged')
            self.assertLessEqual(abs(MODEL.center(b.pose).x-5.), .00001)
            self.assertEqual(b.sample['phase'], 'done')
        with self.assertRaises(TargetFailure):
            Trial(Bridge(.201), dict(events=[])).navigate()
