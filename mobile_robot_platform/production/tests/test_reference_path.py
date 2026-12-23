import unittest
from evaluation.reference_path import measure


class ReferencePath(unittest.TestCase):
    def test_latest_available_segment_and_goal_changes(self):
        case = {'map_from_world': [4, 1, 0]}
        def plan(stamp, route, y, available=None):
            return dict(route=route, start_ns=1 if route==1 else 6, stamp_ns=stamp,
                        available_ns=available or stamp, poses=2, xy=[[4,y],[6,y]])
        def row(stamp, y):
            return dict(phase='nav', stamp_ns=stamp, xyz=[1,y,0], xyzw=[0,0,0,1])
        trial = dict(plan_observations=[plan(1,1,1),plan(2,1,1),plan(3,1,2,5),plan(7,2,4)])
        samples = [row(1,.1),row(4,.2),row(5,1),row(6,9),row(7,3)]
        result = measure(samples,case,trial)
        self.assertAlmostEqual(result['max_lateral_error_m'],.2)
        self.assertEqual(result['replans'],1)
        self.assertEqual(result['samples'],4)
        del trial['plan_observations'][2]['xy']
        self.assertIsNone(measure(samples,case,trial))
        self.assertIsNone(measure(samples,case,{}))
