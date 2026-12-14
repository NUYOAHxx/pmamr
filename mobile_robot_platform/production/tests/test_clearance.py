from math import cos, pi, sin
from unittest import TestCase

from test_production import Files
from vehicle_core.carter import navigation_model
from vehicle_core.clearance import arrival_label, capture, replay
from vehicle_core.course import load_case
from vehicle_core.model import MODELS, Pose, raw_pose


class Arrival(TestCase):
    def setUp(self):
        self.settings = dict(floor_z_m=1., coverage=dict(machine_roots=['/Line/Press']),
                             clearance_m=dict(static=.01), measurement_range_m=3.)
        self.sample = dict(seq=17, stamp_ns=340, xyz=[1., -2., 1.],
                           xyzw=[0., 0., sin(pi/4), cos(pi/4)])
        self.press = '/Line/Press/Guard'
        self.wall = '/Line/Wall'
        self.obstacles = {'/Line': [self.press, self.wall]}
        self.model = MODELS['differential']

    def run_query(self, points):
        base = raw_pose(self.sample)
        center, hx, hy = self.model.envelope_pose(base)
        world = [(center.compose(Pose(x*hx+dx, y*hy+dy, 0.)), z, path)
                 for x, y, dx, dy, z, path in points]

        def query(xyz, half, yaw):
            self.assertAlmostEqual(yaw, pi/2)
            self.assertAlmostEqual(xyz[2], 1+self.model.bottom_z+self.model.height/2)
            local = Pose(*xyz[:2], yaw).inverse()
            hits = set()
            for point, z, path in world:
                p = local.compose(point)
                if abs(p.x) <= half[0] and abs(p.y) <= half[1] and abs(z-xyz[2]) <= half[2]:
                    hits.add(path)
            return sorted(hits)

        return capture(self.settings, self.model, self.sample, self.obstacles, query)

    def test_axis_distances_full_height_and_off_center_hit(self):
        for model in (*MODELS.values(), navigation_model()):
            self.model = model
            record = self.run_query([(1, .96, .123, 0, 1.29, self.press),
                                     (0, 1, 0, .054, 1.29, self.press),
                                     (0, -1, 0, -.18, 1.29, self.wall),
                                     (-1, 0, -.08, 0, 4., self.press)])
            report = replay(self.settings, model, self.sample, self.obstacles, record)
            faces = report['faces']
            for face, expected in [('front', 123.), ('left', 54.), ('right', 180.)]:
                self.assertAlmostEqual(faces[face]['gap_mm'], expected, delta=.1)
            self.assertEqual(faces['front']['machines'], ['/Line/Press'])
            self.assertIsNone(faces['right']['machine_gap_mm'])
            self.assertIsNone(faces['rear']['gap_mm'])
            self.assertIn('F:M', arrival_label(report))
            self.assertIn('B:--', arrival_label(report))

    def test_wall_occludes_machine_and_unclassified_is_not_machine(self):
        points = [(1, 0, .25, 0, 1.35, self.press), (1, 0, .05, 0, 1.35, self.wall)]
        face = self.run_query(points)['report']['faces']['front']
        self.assertEqual(face['status'], 'other_static')
        self.assertIsNone(face['machine_gap_mm'])
        self.settings['coverage']['machine_roots'] = []
        face = self.run_query(points[:1])['report']['faces']['front']
        self.assertEqual(face['status'], 'unclassified_static')

    def test_overlap_and_padding_are_distinct(self):
        for distance in (-.002, .006):
            record = self.run_query([(1, 0, distance, 0, 1.25, self.press)])
            self.assertEqual(record['report']['envelope_overlap'], distance < 0)
            self.assertEqual(record['report']['margin_hits'], [self.press])
            with self.assertRaisesRegex(ValueError, 'unsafe'):
                replay(self.settings, self.model, self.sample, self.obstacles, record)

    def test_unknown_machine_and_altered_query(self):
        record = self.run_query([])
        record['probes'][0][0][1] += .005
        with self.assertRaisesRegex(ValueError, 'inconsistent'):
            replay(self.settings, self.model, self.sample, self.obstacles, record)
        self.settings['coverage']['machine_roots'] = ['/Line/Missing']
        with self.assertRaisesRegex(ValueError, 'audited collider'):
            self.run_query([])


class MachineConfig(Files):
    def test_only_audited_machine_groups(self):
        self.settings['coverage']['machine_roots'] = ['/World/Floor']
        with self.assertRaisesRegex(ValueError, 'audited obstacle'):
            load_case(self.course, self.settings)
        self.settings['coverage']['machine_roots'] = ['/World/Wall']
        self.settings['measurement_range_m'] = -1.
        with self.assertRaisesRegex(ValueError, 'measurement_range_m'):
            load_case(self.course, self.settings)
