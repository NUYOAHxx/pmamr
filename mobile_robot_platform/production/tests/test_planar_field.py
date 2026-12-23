import math
import unittest

from tools.planar_field import FIELDS
from vehicle_core.model import MODELS


class TestPlanarField(unittest.TestCase):
    def test_geometry_consistent(self):
        footprint = MODELS['differential'].footprint
        for name, field in FIELDS.items():
            with self.subTest(scene=name):
                self.assertFalse(field.collision(footprint, 0, 0, 0))
                self.assertFalse(field.collision(footprint, *field.goal))
                self.assertEqual(len(field.grid()), 40000)
                self.assertEqual(field.grid().count(100), sum(round((r-l)*(t-b)*400) for l,b,r,t in field.boxes))
        corridor = FIELDS['corridor']
        self.assertEqual(corridor.ranges(0,0,0)[270], .55)
        self.assertEqual(corridor.ranges(0,0,math.pi/2)[180], .55)
        self.assertEqual(corridor.ranges(0,0,0)[180], math.inf)
        self.assertFalse(corridor.collision(footprint, 0, .28, 0))
        self.assertTrue(corridor.collision(footprint, 0, .30, 0))
        self.assertTrue(corridor.collision(footprint, 0, -.02, math.pi/2))

    def test_detour_and_turn(self):
        field = FIELDS['detour']
        self.assertEqual(field.ranges(0,0,0)[180], 1.5)
        self.assertTrue(field.collision(MODELS['differential'].footprint, 1.21, 0., 0.))
        distance, heading = FIELDS['corner'].errors(2., 2., -3*math.pi/2)
        self.assertAlmostEqual(distance, 0.)
        self.assertAlmostEqual(heading, 0.)


class TestPlanarMatrix(unittest.TestCase):
    def test_matrix_never_counts_missing_mismatched_or_failed_records(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory
        import json
        from tools.planar_matrix import candidate, result
        tuning = candidate('navfn', 'dwb', tolerance=.1)
        with TemporaryDirectory() as d:
            path = Path(d)/'run.json'
            def check(code=0):
                return result(path, code, 'detour', 'navfn', 'dwb', tuning)['passed']
            self.assertFalse(check())
            record = dict(scene='detour', planner='navfn', controller='dwb', tuning=tuning,
                          samples=[[1]], hold_s=.5, final_error_m=.09, yaw_error_rad=.1, failures=[])
            path.write_text(json.dumps(record))
            self.assertTrue(check())
            self.assertFalse(check(1))
            for patch in [dict(scene='straight'), dict(tuning={}), dict(hold_s=.2), dict(final_error_m=.101),
                          dict(yaw_error_rad=-.13), dict(samples=[]), dict(failures=['failed'], samples=[])]:
                path.write_text(json.dumps(dict(record, **patch)))
                self.assertFalse(check())

    def test_distinguish_downstream_timeout_from_controller_zero(self):
        from tools.planar_matrix import diagnose
        trace = dict(failures=['105'], columns=['output_age_s','nav_age_s','smooth_age_s','nav_v','nav_w'],
                     samples=[[11., .02, .01, .1, .02]])
        self.assertEqual(diagnose(trace), 'output stale or missing')
        trace['samples'] = [[.01, .02, .01, 0., 0.]]
        self.assertEqual(diagnose(trace), 'controller near zero at last sample')


class PrecisionTests(unittest.TestCase):
    def test_dock_at_center_and_hold_on_all_models(self):
        from tools.planar_field import precision_trial
        from vehicle_core.model import Pose
        from vehicle_core.carter import navigation_model
        for m in [*MODELS.values(), navigation_model()]:
            r = precision_trial(FIELDS['straight'],m,Pose(1.96,.02,.05))
            self.assertTrue(r['passed'], (m.name,r['failure']))
            self.assertLessEqual(r['center_error_m'],.003)
            self.assertGreaterEqual(r['hold_s'],.5)
            contact = precision_trial(FIELDS['detour'],m,Pose(1.55,0,0))
            self.assertEqual(contact['failure'],'precision footprint contact')
