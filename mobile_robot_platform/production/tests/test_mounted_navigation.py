import math
from types import SimpleNamespace
import unittest

from vehicle_core.mechanics import selection
from vehicle_core.model import load_model, Pose
from vehicle_core.mounted_navigation import decode, sources, TOPICS
from vehicle_core.nav_config import nav_parameters, safety_configuration, vehicle_profile
from vehicle_core.perception import mounted_hits
from vehicle_core.sensor_coverage import sample


class MountedNavigation(unittest.TestCase):
    def setUp(self):
        self.model = load_model(selection('differential', [840, 510, 612], 1.2,
                                          dict(low_front=True, low_rear=True, mounted_navigation=True)))
        self.geometry = sources(self.model, {})
        self.pose = Pose(2., 1., .6)
        self.stamp = 100000000

    def frame(self, ray=lambda *args: (None,)):
        return sample(self.model, self.pose, ray, [], self.stamp)

    def decode(self, frame):
        return decode(self.model, self.geometry, frame, self.pose, self.stamp)

    def test_sensor_local_rays_and_blind_mask(self):
        def ray(x, y, yaw, height):
            for sensor in self.geometry.values():
                sx, sy, z = sensor['origin']
                origin = self.pose.compose(Pose(sx, sy, 0))
                if (x, y, height) == (origin.x, origin.y, z) and math.isclose(
                        yaw, origin.yaw + math.radians(sensor['yaw_deg'])):
                    return (1.25,)
            return (None,)
        frame = self.frame(ray)
        scans = self.decode(frame)
        for row in frame['scanners']:
            topic = TOPICS[row['name']]
            readings = scans[topic]
            self.assertEqual(readings[180], 1.25)
            self.assertTrue(math.isnan(readings[0]))
            self.assertIn(math.inf, readings)
            for i, value in enumerate(row['ranges_m']):
                actual = readings[(i-self.geometry[topic]['yaw_deg']) % 360]
                self.assertEqual(math.isnan(actual), value == -1)
                self.assertEqual(math.isinf(actual), value is None)
        hits = mounted_hits(self.model, self.geometry, scans)
        self.assertEqual(sum(map(math.isfinite, hits)), 2)
        self.assertNotIn(math.inf, hits)

    def test_reject_corrupt_pairs(self):
        for mutate in [lambda f: f.update(stamp_ns=0), lambda f: f.update(available_ns=self.stamp+1),
                       lambda f: f['scanners'].pop(), lambda f: f['scanners'].append(f['scanners'][0]),
                       lambda f: f['scanners'][0].update(dropped=True),
                       lambda f: f['scanners'][1].update(yaw=0.),
                       lambda f: f['scanners'][0]['ranges_m'].pop(),
                       lambda f: f['scanners'][0]['ranges_m'].__setitem__(225, math.nan),
                       lambda f: f['scanners'][0]['ranges_m'].__setitem__(45, None)]:
            frame = self.frame()
            mutate(frame)
            with self.assertRaises(ValueError):
                self.decode(frame)

    def test_nav2_sources_and_safety(self):
        case = SimpleNamespace(model=self.model, settings={}, frame=lambda f: 'test/'+f)
        params = nav_parameters(case)
        monitor = params['collision_monitor']['ros__parameters']
        self.assertEqual(monitor['observation_sources'], list(self.geometry))
        self.assertNotIn('scan', monitor)
        for scope in ('local_costmap', 'global_costmap'):
            layer = params[scope][scope]['ros__parameters']['obstacle_layer']
            self.assertEqual(layer['observation_sources'].split(), list(self.geometry))
            self.assertNotIn('scan', layer)
            for topic in self.geometry:
                self.assertEqual(monitor[topic]['topic'], topic)
                self.assertEqual(layer[topic]['topic'], '/test/'+topic)
                self.assertEqual(layer[topic]['expected_update_rate'], monitor['source_timeout'])
        report = safety_configuration(self.model, {}, vehicle_profile(self.model))
        self.assertEqual(report['scan']['sources'], self.geometry)
        for sensor in self.geometry.values():
            x, y, _ = sensor['origin']
            for u, v in self.model.footprint:
                self.assertGreater(report['minimum_mark_m'], math.hypot(x-u, y-v)+report['stopping_m'])

    def test_simulator_sends_only_installed_rays_and_reuses_recording(self):
        from isaac_runtime.run import Channel
        sent, recorded = [], []
        channel = SimpleNamespace(wire=SimpleNamespace(send=sent.append), arrival=None, sequence=6,
                                  scan_offset=0, reset=False, last_scan=0, sample={'stamp_ns': self.stamp},
                                  mounted_navigation=self.geometry, model=self.model, pose=self.pose,
                                  mounted_scans=SimpleNamespace(append=recorded.append),
                                  scene=SimpleNamespace(ray=lambda *args: (None,)),
                                  control=SimpleNamespace(watch=None))
        Channel.publish(channel, {'test': channel}, False)
        self.assertNotIn('scan_rings', sent[0])
        self.assertIs(sent[0]['mounted_scan'], recorded[0])
        self.assertEqual(set(self.decode(recorded[0])), set(self.geometry))
        channel.sequence += 1
        channel.sample = {'stamp_ns': self.stamp + 16666667}
        Channel.publish(channel, {'test': channel}, False)
        self.assertNotIn('mounted_scan', sent[1])
        self.assertEqual(len(recorded), 1)

    def test_no_opt_in_keeps_virtual_baseline_and_reject_async_opt_in(self):
        from dataclasses import replace
        baseline = replace(self.model, design=replace(self.model.design, mounted_navigation=False))
        self.assertEqual(sources(baseline, {}), {})
        for settings in ({'scan_delay_ms': 10}, {'scan_loss_pct': 1}, {'low_front': False}, {'low_rear': False}):
            with self.subTest(settings=settings), self.assertRaises(ValueError):
                invalid = replace(self.model, design=replace(self.model.design, **settings))
                sources(invalid, {})

    def test_reject_unavailable_consumers(self):
        for settings in ({'fleet': {}}, {'parked': [1]}, {'comparison': {'entry_options': []}},
                         {'comparison': {'adaptive_entry': True}}):
            with self.assertRaises(ValueError):
                sources(self.model, settings)

    def test_installed_scan_evidence(self):
        from evaluation.verify import check_mounted_navigation
        from vehicle_core.mounted_navigation import evidence
        rows = [dict(seq=i,stamp_ns=i*1000,phase='nav') for i in range(1,13)]
        case = dict(vehicle=dict(design=dict(mounted_navigation=True)))
        proof = dict(evidence(),first_stamp_ns=1000,last_stamp_ns=12000,frames=3,subscribers_matched=True)
        self.assertEqual(check_mounted_navigation(case,{'mounted_navigation':proof},rows),proof)
        late = dict(proof,first_stamp_ns=4000)
        with self.assertRaises(ValueError):
            check_mounted_navigation(case,{'mounted_navigation':late},rows)
        startup = [dict(r,phase='idle') if r['seq']<4 else r for r in rows]
        self.assertEqual(check_mounted_navigation(case,{'mounted_navigation':late},startup),late)
        for patch in [dict(subscribers_matched=False),dict(last_stamp_ns=6000),dict(frames=2),dict(topics=['scan'])]:
            with self.assertRaises(ValueError):
                check_mounted_navigation(case,{'mounted_navigation':dict(proof,**patch)},rows)
        with self.assertRaises(ValueError):
            check_mounted_navigation(case,{},rows)

    def test_rgb_tf_matches_lens(self):
        from vehicle_core.mounted_navigation import optical_frame
        from vehicle_core.visual import multiply
        from vehicle_core.sensor_mount import layout
        from dataclasses import replace
        from math import sin,cos,radians
        for integrated in (True,False):
            m=replace(self.model,design=replace(self.model.design,integrated_sensors=integrated,front_camera=True,camera_pitch_deg=15))
            eye,q=optical_frame(m)
            self.assertEqual(eye,layout(m)['camera'])
            ray=multiply(multiply(q,(0,0,1,0)),(-q[0],-q[1],-q[2],q[3]))
            self.assertAlmostEqual(ray[0],cos(radians(15)))
            self.assertAlmostEqual(ray[2],-sin(radians(15)))
