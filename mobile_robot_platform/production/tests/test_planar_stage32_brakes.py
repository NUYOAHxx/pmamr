"""fab_map_true 实测摘录、连续制动包络和巡回软优先级环。仅离线。"""
from copy import deepcopy
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path
import unittest

from tools.planar_brake_trial import _forecast, review_sample
from tools.planar_fleet import check_watchdog_stop
from tools.planar_routes import RouteCoordinator, verify_routes
from tools.planar_traffic_stress import simulate, site
from vehicle_core.model import MODELS, Pose, STOP, Twist, load_model

DOC = Path(__file__).resolve().parents[1]/'docs/studio/site32/brakes'
A,B,C = ('robot01','robot02','robot03')


class Watchdog(unittest.TestCase):
    def test_safe_endpoints_do_not_permit_crossing(self):
        m = MODELS['mecanum']
        states = {A:(m,Pose(3.5,6.3,0.),Twist(1.2)), B:(m,Pose(5.5,6.3,0.),Twist(-1.2))}
        self.assertGreater(_forecast(states), .05)
        with self.assertRaisesRegex(ValueError, 'watchdog sweep'):
            check_watchdog_stop(states,.05)

    def test_parked_obstacle_remains_until_last_stop(self):
        m = replace(MODELS['mecanum'], linear_accel=.25)
        for v in (STOP,Twist(.05)):
            states = {A:(m,Pose(3.5,6.3,0.),Twist(1.2)), B:(m,Pose(5.,6.3,0.),v)}
            self.assertGreater(_forecast(states), .05)
            with self.assertRaisesRegex(ValueError, 'watchdog sweep'):
                check_watchdog_stop(states,.05)

    def test_convoy_with_overlapping_spatial_paths(self):
        m = MODELS['mecanum']
        check_watchdog_stop({A:(m,Pose(3.5,6.3,0.),Twist(1.2)),
                             B:(m,Pose(4.6,6.3,0.),Twist(1.2))},.05)


class TourCycle(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        grid,identity = site()
        data = simulate('priority_cycle',grid,identity)[0]
        cls.traces = data['traces']
        cls.project = dict(data['spec'], precision_stop=True, fleet_tour=dict(version=1,leg=2),
                           reservations=data['schedule']['reservations'],
                           settings=dict(clearance_m=identity['clearance_m']))
        for name,m in zip((A,B,C),cls.project['members'],strict=True):
            p = load_model(m['vehicle']).base(Pose(*m['start']))
            m.update(robot=name, visit=dict(center=m['target']), base=[p.x,p.y,p.yaw])

    def requested(self,project):
        book = RouteCoordinator(project)
        for n in (C,B,A):
            book.request(n,'goal',project['paths'][n],.1)
        return book

    def test_real_path_priority_cycle_and_frozen_wait(self):
        before = deepcopy(self.project)
        book = self.requested(self.project)
        self.assertEqual(book.records[A][0]['priority_cycle'], [A,C,B,A])
        self.assertFalse(book.grant(A,{},.2))
        with self.assertRaisesRegex(ValueError,'Unverified'):
            book.grant(B,{A+':arrived':.2},.2)
        self.assertTrue(book.grant(C,{},.2))
        self.assertEqual(before,self.project)
        verify_routes(self.traces,self.project)
        changed = deepcopy(self.traces)
        changed[0]['routes'][0]['channel_after'] = []
        with self.assertRaisesRegex(ValueError,'priority cycle'):
            verify_routes(changed,self.project)

    def test_inconsistent_tour_does_not_enable_reordering(self):
        for field,value in [('robot',B),('base',[0.,0.,0.]),('visit',None),('precision_stop',False)]:
            project = deepcopy(self.project)
            project['members'][0][field] = value
            self.assertFalse(RouteCoordinator(project).resolve_priority)

    def test_hard_cycle_stays_blocked(self):
        project = deepcopy(self.project)
        project['reservations'][C]['after'] = [B+':arrived']
        book = self.requested(project)
        self.assertFalse(any('priority_cycle' in r[0] for r in book.records.values()))
        with self.assertRaisesRegex(ValueError,'互锁'):
            for n in (A,B,C):
                self.assertFalse(book.grant(n,{},.2))
        self.assertFalse(book.active)


class Recorded(unittest.TestCase):
    def test_joint_intervention(self):
        report = json.loads((DOC/'实测汇总.json').read_text())
        for name,digest in report['摘录SHA256'].items():
            self.assertEqual(sha256((DOC/name).read_bytes()).hexdigest(),digest)
        sample = json.loads((DOC/'联合制动关键帧.json').read_text())
        self.assertEqual(sample['sha256'],report['原始SHA256']['east/fleet.json'])
        result = review_sample(sample)
        self.assertTrue(result['same_tick_joint'])
        for k,v in result.items():
            self.assertEqual(v,report['east'][k])

    def test_ring_stop_and_resume_order(self):
        sample = json.loads((DOC/'三车换位关键帧.json').read_text())
        legs = sorted([(leg['route']['granted_s'],t['robot'],leg)
                       for t in sample['members'] for leg in t['legs']])
        self.assertEqual([n for _,n,_ in legs],[C,B,A,C])
        last = 0.
        for grant,n,leg in legs:
            route = leg['route']
            self.assertLessEqual(last,route['requested_s'])
            self.assertLessEqual(route['requested_s'],grant)
            self.assertGreater(abs(leg['moving'][4])+abs(leg['moving'][13]),0.)
            last = route['released_s']
            tail = leg['stop']
            self.assertLessEqual(last-tail[-1][0],.25)
            start = tail[-1][0]
            for r in reversed(tail):
                if any(r[k] for k in (4,5,13)) or r[1:4] != tail[-1][1:4]:
                    break
                self.assertLessEqual(start-r[0],.25)
                start = r[0]
            self.assertGreaterEqual(tail[-1][0]-start,.5-1e-8)
