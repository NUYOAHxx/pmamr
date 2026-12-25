import math
import unittest

from tools.planar_field import FIELDS
from vehicle_core.drive import FINE_XY_M
from vehicle_core.model import MODELS


class TestPlanarField(unittest.TestCase):
    def test_graceful_sampling_preserves_the_endpoint_and_last_segment(self):
        from types import SimpleNamespace as NS
        from tools.nav2_planar import sample_final_segment
        def point(x, y):
            return NS(pose=NS(position=NS(x=x, y=y), heading=1.5))
        start, target = point(1., 2.), point(4., 6.)
        poses = [start, target]
        self.assertTrue(sample_final_segment(poses, 5e-6))
        self.assertEqual(len(poses), 3)
        self.assertIs(poses[0], start)
        self.assertIs(poses[-1], target)
        self.assertEqual(target, point(4., 6.))
        mid = poses[1].pose.position
        self.assertAlmostEqual((4.-mid.x)*4, (6.-mid.y)*3)
        gap = math.hypot(4.-mid.x, 6.-mid.y)
        self.assertGreater(gap, 5e-6)
        self.assertLess(gap/2, 5e-6)
        self.assertFalse(sample_final_segment([target, target], 5e-6))
        self.assertFalse(sample_final_segment([point(4., 6.-1e-6), target], 5e-6))

    def test_terminal_observation_uses_center_and_cannot_hide_reversal(self):
        from tools.planar_field import navigation_outcome, precision_trial
        from vehicle_core.model import Pose
        model = MODELS['differential']
        goal = Pose(2.,0.,0.)
        trace = [(0.,1.9,0.,0.,.1),(.1,2.001,0.,0.,.1),(.2,2.,0.,0.,-.01)]
        result = navigation_outcome(model,goal,trace,0.)
        self.assertEqual(result['center_error_m'],0.)
        self.assertAlmostEqual(result['overshoot_m'],.001)
        self.assertAlmostEqual(result['reverse_m'],.001)
        result = navigation_outcome(model,goal,[(0.,2.,0.,.1,0.)])
        self.assertFalse(result['terminal_active'])
        self.assertGreater(result['center_error_m'],.01)
        at = Pose(2.-FINE_XY_M/2,0.,0.)
        hold = precision_trial(FIELDS['straight'],model,at)
        self.assertTrue(hold['passed'])
        self.assertEqual(hold['elapsed_s'],.5)
        self.assertFalse(hold['corrected'])
        self.assertTrue(precision_trial(FIELDS['straight'],model,Pose(1.99,0.,0.))['corrected'])
        self.assertEqual(hold['final_base'],[at.x,at.y,at.yaw])

    def test_strict_target_never_uses_corrections_or_action_success_alone(self):
        from vehicle_core.nav_config import native_arrival, NATIVE_TARGET, NATIVE_RPP_STRAIGHT, tuning
        options = tuning({'nav_tuning': NATIVE_RPP_STRAIGHT})
        evidence = dict(center_error_m=.00001, yaw_error_rad=NATIVE_TARGET['goal_yaw_rad'], terminal_active=False)
        self.assertTrue(native_arrival(evidence, True, options))
        self.assertFalse(native_arrival(evidence, False, options))
        self.assertFalse(native_arrival(evidence, True, dict(options, terminal_range_m=.85)))
        for patch in [dict(center_error_m=.00001001),dict(yaw_error_rad=-.000175), dict(terminal_active=True)]:
            self.assertFalse(native_arrival(dict(evidence, **patch), True, options))

    def test_same_tick_peer_visibility_and_fail_closed_sweeps(self):
        from tools.planar_fleet import world_step
        from types import SimpleNamespace
        from vehicle_core.model import Pose
        events = []
        def robot(name, x):
            def advance(now):
                events.append((name,now))
                return Pose(x,0,0), Pose(x+.01,0,0), .01
            def publish(stamp,peers):
                events.append((name,stamp,peers[0][0].x))
            return SimpleNamespace(case=SimpleNamespace(model=MODELS['differential']),advance=advance,publish=publish)
        world_step({'a':robot('a',1.), 'b':robot('b',4.)}, 10., 123, .05)
        self.assertEqual(events[:2], [('a',10.), ('b',10.)])
        self.assertEqual([e[1] for e in events[2:]], [123,123])
        self.assertAlmostEqual(events[2][2]-events[3][2],3.)
        self.assertAlmostEqual(events[2][2],MODELS['differential'].envelope_pose(Pose(4.01,0,0))[0].x)
        events.clear()
        with self.assertRaisesRegex(ValueError,'blocked relative sweep'):
            world_step({'a':robot('a',1.), 'b':robot('b',1.4)}, 11., 124, .05)
        self.assertEqual(len(events),2)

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

    def test_standard_clearance_does_not_expand_scan_obstacles(self):
        from dataclasses import replace
        from tools.planar_field import STANDARD_CLEARANCE_M
        raw = FIELDS['corridor']
        safe = replace(raw, margin=STANDARD_CLEARANCE_M)
        self.assertEqual(safe.grid(),raw.grid())
        self.assertEqual(safe.ranges(0,0,0),raw.ranges(0,0,0))
        footprint = MODELS['differential'].footprint
        self.assertFalse(raw.collision(footprint,0,.22,0))
        self.assertTrue(safe.collision(footprint,0,.22,0))
        self.assertFalse(safe.collision(footprint,0,0,0))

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
                          samples=[[1]], navigation_passed=True, hold_s=.5, final_error_m=.09, yaw_error_rad=.1, failures=[])
            path.write_text(json.dumps(record))
            self.assertTrue(check())
            self.assertFalse(check(1))
            for patch in [dict(takeover_m=.199), dict(navigation_passed=False), dict(precision={}), dict(scene='straight'), dict(tuning={}), dict(hold_s=.2), dict(final_error_m=.101),
                          dict(yaw_error_rad=-.13), dict(samples=[]), dict(failures=['failed'], samples=[])]:
                path.write_text(json.dumps(dict(record, **patch)))
                self.assertFalse(check())

            tuning['terminal_range_m'] = .85
            path.write_text(json.dumps(record))
            self.assertFalse(check())
            evidence = dict(terminal_active=True, center_error_m=.001, yaw_error_rad=.001,
                            overshoot_m=0., reverse_m=0.)
            for patch in ({}, {'reverse_m':.001}, {'overshoot_m':.001}, {'terminal_active':False}):
                record['navigation_outcome'] = dict(evidence, **patch)
                path.write_text(json.dumps(record))
                self.assertEqual(check(),not patch)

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
            self.assertLessEqual(r['center_error_m'],1e-5)
            self.assertLessEqual(abs(r['yaw_error_rad']),math.radians(.01))
            self.assertGreaterEqual(r['hold_s'],.5)
            contact = precision_trial(FIELDS['detour'],m,Pose(1.55,0,0))
            self.assertEqual(contact['failure'],'precision footprint contact')


class ProjectDockTests(unittest.TestCase):
    def test_project_margin_is_not_body_contact(self):
        from tools.planar_project import ProjectField
        from vehicle_core.course import Grid
        field = ProjectField.__new__(ProjectField)
        field.model = m = MODELS['differential']
        field.margin = .10
        field.clearance_failure = None
        field.map = Grid(100,100,.02,[-1,-1,0],bytes([1])*10000)
        self.assertFalse(field.collision(m.footprint,0,0,0))
        self.assertTrue(field.collision(m.footprint,.65,0,0))
        self.assertEqual(field.clearance_failure['required_m'],.10)
        field.clearance_failure = None
        self.assertTrue(field.collision(m.footprint,.8,0,0))
        self.assertIsNone(field.clearance_failure)

    def test_insert_after_capture_and_reject_contact(self):
        from types import SimpleNamespace
        from tools.planar_field import precision_trial
        from vehicle_core.model import Pose
        m = MODELS['differential']
        gate = m.base(Pose(1,0,0))
        field = SimpleNamespace(goal=(gate.x,gate.y,gate.yaw), destination=Pose(1.16,0,0),
                                entry=dict(back_m=.16,lateral_m=0),collision=lambda *args:False)
        r = precision_trial(field,m,gate)
        self.assertTrue(r['passed'],r['failure'])
        self.assertLess(r['center_error_m'],.003)
        self.assertIn('insert',[row[3] for row in r['samples']])
        field.collision = lambda footprint,x,y,yaw:x > gate.x+.04
        self.assertEqual(precision_trial(field,m,gate)['failure'],'insert footprint contact')

    def test_delayed_scan_preserves_timestamp_and_invalid_ranges(self):
        from tools.planar_project import ScanChannel
        from types import SimpleNamespace
        q = ScanChannel(dict(seed=42,sigma_mm=10,delay_ms=100,loss_pct=0))
        def msg(t):
            return SimpleNamespace(stamp=t,ranges=[1.,float('inf')],range_min=.03,range_max=12.)
        out=[]
        q.push(0,msg(0),out.append)
        self.assertFalse(out)
        q.push(.101,msg(.101),out.append)
        self.assertEqual(out[0].stamp,0)
        self.assertNotEqual(out[0].ranges[0],1.)
        self.assertEqual(out[0].ranges[1],float('inf'))
        q.profile['loss_pct']=100
        q.push(.3,msg(.3),out.append)
        self.assertEqual(q.stats,dict(input=3,dropped=1,published=2))
