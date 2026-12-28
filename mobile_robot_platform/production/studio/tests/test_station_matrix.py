import tempfile
import math
from pathlib import Path
import unittest

from studio.planar import advance_route, project_leg
from studio.planar_evidence import verify_project_trace
from studio.projects import FAB, Projects
from studio.rehearsal import compile_project
from studio.station_matrix import station_draft
from tools.planar_field import MOTION_FIELDS, departure_trial, precision_trial
from tools.planar_project import ProjectField
from vehicle_core.model import MODELS, Pose, load_model
from vehicle_core.nav_config import station_strategies


class StationRoute(unittest.TestCase):
    def test_incoming_plan_preserves_all_vertices(self):
        from studio.planar_evidence import verify_incoming_path
        vertices = [[0., 0.], [1., 0.], [1., 1.]]
        plan = dict(start=[0., 0., 0.], path=[p+[0., 1.] for p in vertices])
        trace = dict(start_base=plan['start'], used_preplan=True, plan=vertices)
        verify_incoming_path(trace, plan, None)
        sampled = dict(trace, final_segment_sampled=True, plan=vertices[:2]+[[1., .8], vertices[-1]])
        verify_incoming_path(sampled, plan, 'graceful-v1')
        for altered in (vertices[::2], [vertices[0], [.8, 0.], vertices[-1]],
                        vertices[:2]+[[.9, .8], vertices[-1]]):
            with self.assertRaisesRegex(ValueError, '退站前规划'):
                verify_incoming_path(dict(sampled, plan=altered), plan, 'graceful-v1')

    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.store = Projects(Path(tmp.name), Path(tmp.name)/'runs', [FAB])

    def draft(self, name, gap=145, opening=65, route=True):
        strategy = next(s for s in station_strategies(MODELS[name])
                        if s['planner'] == 'navfn' and s['controller'] == 'mppi')
        return station_draft(self.store, name, strategy, route=route, opening=opening,
                             gap=gap, options={}, names=['P01A', 'P02A'])

    def test_station_curve_uses_measured_handoff_and_preserves_exit(self):
        from studio.planar_evidence import verify_point_alignment
        from vehicle_core.direction import DirectionCheck
        from vehicle_core.drive import Actuation
        from tools.planar_approach import smooth_approach
        from unittest.mock import patch
        view, payload, _ = compile_project(self.store, self.draft('differential', gap=150))
        leg = project_leg(payload, view['key'], 0)
        model = load_model(leg['vehicle'])
        field = ProjectField(leg, model)
        start = Pose(*field.goal).compose(Pose(-.038153, -.010018, .039775))
        fine = precision_trial(field, model, start)
        self.assertTrue(fine['passed'] and fine['smooth_approach'])
        self.assertLessEqual(fine['peak_distance_m'], fine['start_distance_m']+1e-5)
        self.assertTrue(all(v >= 0 for v, w in fine['curve_steps']))
        self.assertEqual({s[3] for s in fine['samples']}, {'curve', 'insert'})
        self.assertTrue(departure_trial(field, model, fine)['passed'])
        # Do not send a partly inserted vehicle back to reserve a fixed 40 mm.
        short = model.base(field.destination).compose(Pose(-.03, .001, 0.))
        short_fine = precision_trial(field, model, short)
        self.assertTrue(short_fine['passed'] and short_fine['smooth_approach'])
        self.assertLessEqual(short_fine['peak_distance_m'], .0301)
        verify_point_alignment(dict(precision=short_fine), leg, model, True)
        verify_point_alignment(dict(precision=fine), leg, model, True)
        for bad in (dict(gate_error_m=0), dict(joined_insertion=True), dict(insert_from=1),
                    dict(smooth_approach=False), dict(peak_distance_m=.5), dict(reverse_m=.03),
                    dict(curve_steps=fine['curve_steps'][1:]),
                    dict(curve_steps=[[.1, 0.]]+fine['curve_steps'][1:]),
                    dict(samples=fine['samples'][1:]+fine['samples'][-1:])):
            with self.assertRaisesRegex(ValueError, '连续对正'):
                verify_point_alignment(dict(precision=fine | bad), leg, model, True)
        # Reject swept contact even if the unexpanded static footprint fits.
        with patch.object(type(field.map), 'footprint_free',
                          side_effect=lambda c, m, margin: margin <= field.margin):
            self.assertIsNone(smooth_approach(field, model, start, Actuation.stopped(model)))
        sign = -1 if math.sin(field.destination.yaw) > 0 else 1
        field.direction = DirectionCheck([dict(bounds=[0, 0, 30, 30], axis='y', sign=sign)])
        self.assertIsNone(smooth_approach(field, model, start, Actuation.stopped(model)))
        self.assertIsNone(field.direction.failure)
        self.assertEqual(field.direction.count['motion'], 0)

    def test_original_stations_stay_blocked(self):
        with self.assertRaisesRegex(ValueError, 'goal vehicle footprint is not map-free.*100 mm.*86'):
            compile_project(self.store, self.draft('differential', 120, 60, False))

    def test_independent_trials_never_depart_or_inherit_pose(self):
        view, payload, _ = compile_project(self.store, self.draft('mecanum', route=False))
        for i in range(2):
            leg = project_leg(payload, view['key'], i)
            self.assertFalse(leg['depart'])
            self.assertNotIn('base', leg)
            self.assertNotIn('start_steers', leg)

    def test_measured_exit_pose_and_steering_are_the_next_start(self):
        for name in ('differential', 'mecanum', 'orthogonal_omni', 'dual_steer'):
            with self.subTest(name=name):
                view, payload, _ = compile_project(self.store, self.draft(name))
                leg = project_leg(payload, view['key'], 0)
                self.assertTrue(leg['depart'])
                model = load_model(leg['vehicle'])
                field = ProjectField(leg, model)
                fine = precision_trial(field, model, Pose(*field.goal))
                self.assertTrue(fine['passed'], fine.get('failure'))
                departure = departure_trial(field, model, fine)
                self.assertTrue(departure['passed'], departure.get('failure'))
                self.assertGreater(departure['reverse_m'], 1.)
                following = leg['next_stop']
                self.assertEqual(following['center'], payload['entries'][1]['gate'])
                next_pose = model.base(Pose(*following['center']))
                goal = [next_pose.x, next_pose.y, next_pose.yaw]
                start = departure['final_base']
                plan = dict(key=leg['key'], next=following, planner='navfn', start=start,
                            goal=goal, steers=departure['final_steers'],
                            path=[[*pose[:2], math.sin(pose[2]/2), math.cos(pose[2]/2)] for pose in (start, goal)])
                trace = dict(project_key=leg['key'], navigation_identity=leg['navigation_identity'], station=True, entry=leg['entry'], destination=leg['target'],
                             static_clearance_m=.1, disturbance=None, motion={k:getattr(model,k) for k in MOTION_FIELDS},
                             start_base=[field.start.x,field.start.y,field.start.yaw], precision=fine, departure=departure,
                             departure_plan=plan,
                             at_success={'speed':0.}, elapsed_s=0., settle_s=0.,
                             columns=['seconds','x','y','yaw','v','w','vy'],
                             samples=[[i/60.,*field.goal,0.,0.,0.] for i in range(31)])
                verify_project_trace(trace, leg, True)
                for bad in [None, dict(plan, path=[]), dict(plan, goal=start), dict(plan, next=dict(following, index=9)),
                            dict(plan, start=goal), dict(plan, path=plan['path'][::-1])]:
                    with self.assertRaises(ValueError):
                        verify_project_trace(dict(trace, departure_plan=bad), leg, True)
                    with self.assertRaises(ValueError):
                        advance_route(payload, leg, dict(trace, departure_plan=bad), True)
                    self.assertNotIn('base', payload)
                with self.assertRaisesRegex(ValueError, '配置核验'):
                    verify_project_trace(dict(trace, navigation_identity={}), leg, True)
                for bad in [dict(reverse_m=0), dict(samples=departure['samples'][::-1]),
                            dict(samples=[r for r in departure['samples'] if r[3] != 'turn'])]:
                    with self.assertRaisesRegex(ValueError, '退站'):
                        verify_project_trace(dict(trace, departure=departure | bad), leg, True)
                tail = fine['hold_samples']
                self.assertEqual(len(tail), 31)
                self.assertTrue(all(r[1:4] == fine['final_base'] and not any(r[4:]) for r in tail))
                for bad_tail in (tail[1:], tail[:-1] + [tail[-2]],
                                 tail[:7] + [tail[7][:6] + [.001]] + tail[8:],
                                 tail[:8] + [[tail[8][0], 0., *tail[8][2:]]] + tail[9:]):
                    with self.assertRaisesRegex(ValueError, '停稳证据'):
                        verify_project_trace(dict(trace, precision=dict(fine, hold_samples=bad_tail)), leg, True)
                for invalid in [dict(samples=trace['samples'][:-1]), dict(samples=trace['samples'][::-1]),
                                dict(precision=None), dict(precision=dict(fine, start_base=leg['target'])),
                                dict(precision=dict(fine, elapsed_s=.1)), dict(precision=dict(fine, passed=False)),
                                dict(samples=trace['samples'][:-1]+[[.5,*field.goal,0.,0.,1.]]),
                                dict(precision=dict(fine, final_base=list(field.goal))),
                                dict(precision=dict(fine, center_error_m=.1)),
                                dict(start_base=leg['target']), dict(settle_s=-.1)]:
                    with self.subTest(invalid=list(invalid)), self.assertRaises(ValueError):
                        verify_project_trace(trace | invalid, leg, True)
                advance_route(payload, leg, trace, True)
                second = project_leg(payload, view['key'], 1)
                self.assertFalse(second['depart'])
                self.assertNotIn('next_stop', second)
                self.assertEqual(second['incoming_plan'], plan)
                self.assertNotEqual(second['base'], fine['final_base'])
                self.assertEqual(second['base'], departure['final_base'])
                self.assertEqual(second['start_steers'], departure['final_steers'])
                self.assertEqual(ProjectField(second, model).start, Pose(*departure['final_base']))
                with self.assertRaisesRegex(ValueError, '起点'):
                    advance_route(payload, second, trace, True)
                if model.steering:
                    with self.assertRaisesRegex(ValueError, '舵角'):
                        verify_project_trace(dict(trace, destination=second['target'], entry=second['entry'],
                                                  start_steers=[]), second, True)
                field.collision = lambda *args: True
                self.assertFalse(departure_trial(field, model, fine)['passed'])
                with self.assertRaisesRegex(ValueError, 'settled'):
                    departure_trial(field, model, dict(fine, hold_s=.1))
