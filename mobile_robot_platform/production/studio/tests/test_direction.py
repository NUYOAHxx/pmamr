import unittest
from vehicle_core.direction import DirectionCheck, clipped_fraction, first_conflict, bypasses
from vehicle_core.model import MODELS
from studio.planar_evidence import verify_directions
from studio.projects import DirectionZone
from studio.planar_evidence import verify_project_trace
from studio.point_matrix import measurement


class DirectionTests(unittest.TestCase):
    def setUp(self):
        self.zone = dict(axis='x', sign=1, bounds=[2., 1., 4., 3.])

    def test_clips_full_crossings_and_edge_contacts(self):
        box = self.zone['bounds']
        self.assertAlmostEqual(clipped_fraction((5, 2), (1, 2), box), .5)
        self.assertEqual(clipped_fraction((1, 2), (3, 0), box), 0)
        self.assertEqual(clipped_fraction((5, 1), (1, 1), box), .5)
        self.assertEqual(clipped_fraction((5, 0), (1, 0), box), 0)

    def test_reverse_body_travel_is_not_reverse_displacement(self):
        check = DirectionCheck([self.zone])
        for p in [(0, 2), (2, 2), (3, 2), (3, 2), (3, 3), (6, 3)]:
            self.assertIsNone(check.visit('motion', *p))
        self.assertIsNone(check.visit('plan', 5, 2))
        self.assertIn('规划路径逆向', check.visit('plan', 1, 2))
        self.assertEqual(check.distance, {'plan': [2.], 'motion': [0.]})
        self.assertEqual(check.evidence()['violation'], dict(stage='plan', zone=1,
                                                            xy=[4., 2.], sample=2, against_m=2.))

    def test_direction_rejection_is_not_an_arrival(self):
        from studio.direction_matrix import outcome
        plan = [[5., 2.], [1., 2.]]
        audit = dict(rules=[self.zone], tracking_requested=False, violation=first_conflict([self.zone], plan),
                     failure='blocked', against_m=dict(motion=[0.]))
        row = dict(direction_audit=audit, passed=False, plugins_matched=True, failures=['blocked'],
                   navigation_outcome=dict(center_error_m=9., yaw_error_rad=0.))
        trace = dict(row, plan=plan, samples=[[0.] * 14])
        self.assertEqual(outcome(row, trace), 'blocked')
        self.assertEqual(outcome(row, trace | dict(plan=plan[::-1])), 'failed')
        self.assertEqual(outcome(row, trace | dict(direction_audit=dict(audit, tracking_requested=True))), 'failed')
        self.assertIsNone(measurement(row)['final']['center_mm'])
        self.assertIsNone(measurement(row)['navigation']['yaw_deg'])
        trace['samples'][0][13] = .1
        self.assertEqual(outcome(row, trace), 'failed')

    def test_movement_can_fail_even_with_a_legal_plan(self):
        check = DirectionCheck([self.zone, dict(self.zone, axis='y', sign=-1)])
        check.visit('plan', 2, 3)
        check.visit('plan', 4, 1)
        check.visit('motion', 2, 1)
        self.assertIn('2 · 车身中心轨迹逆向', check.visit('motion', 3, 4))
        self.assertEqual(check.distance['motion'], [0., 2.])
        self.assertEqual(check.violation['xy'], [2., 1.])
        self.assertEqual(check.violation['stage'], 'motion')
        packet = dict(direction_checks=check.rules, navigation_identity={'model':'test'})
        for audit in [None, check.evidence(), dict(check.evidence(), failure=None),
                      dict(check.evidence(), rules=[self.zone]), dict(rules=check.rules, samples={})]:
            with self.assertRaisesRegex(ValueError, '单向区'):
                verify_project_trace(dict(direction_audit=audit, navigation_identity=packet['navigation_identity']), packet, True)

    def test_candidates_are_ordered_on_both_axes_and_rechecked_against_other_zones(self):
        model = MODELS['mecanum']
        self.assertFalse(bypasses(self.zone, (6.,2.), (0.,2.), model, .1, .025, lambda p: False))
        for axis in ('x','y'):
            for sign in (-1,1):
                rule = dict(self.zone, axis=axis, sign=sign)
                index = ('x','y').index(axis)
                start, end = ((6.,2.), (0.,2.)) if not index else ((3.,6.), (3.,0.))
                if sign < 0:
                    start, end = end, start
                self.assertEqual(first_conflict([rule], [start, end])['zone'], 1)
                chains = bypasses(rule, start, end, model, .1, .025, lambda p: True)
                self.assertEqual(len(chains), 2)
                for chain in chains:
                    points = [start, *[(p.x, p.y) for p in chain], end]
                    self.assertLess((points[2][index] - points[1][index])*sign, 0.)
                    self.assertIsNone(first_conflict([rule], points))
                    other = dict(rule, bounds=[-1.,-1.,8.,8.])
                    self.assertEqual(first_conflict([rule, other], points)['zone'], 2)

    def test_trajectory_replay_rejects_false_success(self):
        model = MODELS['mecanum']
        packet = dict(direction_checks=[self.zone], direction_detour=True)
        original = [[5., 2.], [1., 2.]]
        audit = dict(samples=dict(plan=2, motion=4), requested=True, rerouted=True, tracking_requested=True,
                     attempts=[dict(accepted=True, via=[[5,0,0],[1,0,0]])], original_violation=first_conflict([self.zone], original))
        trace = dict(direction_audit=audit, original_plan=original, start_base=[5.,0.,0.], plan=[[5.,0.],[1.,0.]],
                     samples=[[0.,5.,0.,0.],[1.,1.,0.,0.]])
        verify_directions(trace, packet, model)
        for bad in (dict(plan=[[5.,2.],[1.,2.]]), dict(direction_audit=dict(audit, attempts=[])),
                    dict(samples=[[0.,5.,2.,0.],[1.,1.,2.,0.]]),
                    dict(direction_audit=dict(audit, requested=False)), dict(original_plan=original[::-1]),
                    dict(direction_audit=dict(audit, tracking_requested=False))):
            with self.assertRaises(ValueError):
                verify_directions(trace | bad, packet, model)

    def test_rejects_invalid_geometry_and_directions(self):
        DirectionZone.model_validate(self.zone)
        for opt in (dict(axis='z'), dict(sign=True), dict(sign=0), dict(bounds=[0,0,0,1]),
                    dict(bounds=[1,0,float('inf'),1]), dict(foo=0)):
            with self.assertRaises(ValueError):
                DirectionZone.model_validate(dict(self.zone, **opt))
