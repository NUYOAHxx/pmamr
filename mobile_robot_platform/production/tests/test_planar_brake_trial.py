"""真实 ROS 记录复核、合成保护边界及四车动态互锁。测试本身不启动 ROS。"""
from copy import deepcopy
from hashlib import sha256
import json
from pathlib import Path
from types import SimpleNamespace
import unittest

from tools.planar_brake_trial import review_sample
from tools.planar_fleet import BrakeInterlock, Proposal, check_watchdog_stop, world_step
from tools.planar_peer_guard import check_peer_braking
from tools.planar_routes import RouteCoordinator, verify_routes
from tools.planar_traffic_stress import Drive, allocation, fixture, simulate, site, verify
from vehicle_core.course import DT
from vehicle_core.model import MODELS, Pose, STOP, Twist


EVIDENCE = Path(__file__).resolve().parents[1]/'docs/studio/site31/brakes'
A,B,C,D = (f'robot{i:02}' for i in range(1,5))


class RecordedBrakes(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sample = json.loads((EVIDENCE/'关键帧.json').read_text())

    def test_real_joint_stop_excerpt_matches_full_audit(self):
        summary = json.loads((EVIDENCE/'实测汇总.json').read_text())
        self.assertEqual(sha256((EVIDENCE/'关键帧.json').read_bytes()).hexdigest(),summary['关键帧SHA256'])
        expected = summary['实验'][self.sample['case']]
        self.assertEqual(self.sample['sha256'],expected['原始轨迹SHA256'])
        self.assertEqual(self.sample['project_key'],expected['项目键'])
        joint = review_sample(self.sample)
        self.assertTrue(joint['same_tick_joint'])
        self.assertIsNone(self.sample['disturbance'])
        for k,v in joint.items():
            self.assertEqual(v,expected['复核结果'][k])
        event, = joint['triggers']
        self.assertEqual(event['selected'],[A,B])
        self.assertLess(event['predicted_gap_m'], .05)
        self.assertTrue(all(v < .05 for v in event['omit_one_gap_m'].values()))
        self.assertGreater(event['committed_forecast_m'], .05)
        self.assertGreaterEqual(joint['hold_s'], .5)
        self.assertTrue(all(r['seconds'] > joint['released_brake_s'] for r in joint['resumed']))

    def reject(self, mutate, reason):
        trace = deepcopy(self.sample)
        events, members = trace['brake_events'], trace['members']
        tick = next(i for i,r in enumerate(members[0]['samples']) if r[0] == events[0]['seconds'])
        mutate(events, members, tick)
        with self.assertRaisesRegex(ValueError,reason):
            review_sample(trace)

    def test_reject_changed_proposal_and_invented_trigger(self):
        def altered(events,members,i):
            events[0]['proposed'][A]['twist'][0] += .01
        self.reject(altered,'提案')
        self.reject(lambda events,_,i: events[0].update(cause='test injection'), '无法复现')
        self.reject(lambda events,_,i: events[0].update(selected=[A]), '提案')

    def test_reject_stale_nav2_and_synthetic_zero(self):
        def stale(events,members,i):
            members[0]['samples'][i][10] = .2
        def zero(events,members,i):
            members[1]['samples'][i][14] = 0.
        self.reject(stale,'实时 Nav2')
        self.reject(zero,'实时 Nav2')

    def test_reject_missing_frame_counter_and_short_hold(self):
        self.reject(lambda events,_,i: events.pop(-2), '不连续')
        self.reject(lambda events,_,i: events.pop(), '共同停稳')
        self.reject(lambda events,members,i: members[1].update(peer_brakes=2), '计数')

    def test_reject_unmeasured_resume_and_changed_stop(self):
        def altered(events,members,i):
            members[1]['samples'][-1][4] += .01
        def drift(events,members,i):
            members[0]['samples'][i+len(events)-2][1] += .00002
        self.reject(altered,'恢复运动')
        self.reject(drift,'提案|制动运动|位姿变化')

    def test_reject_resume_without_fresh_controller(self):
        def no_commands(events,members,i):
            for row in members[0]['samples'][i+len(events):]:
                row[10] = .21
        self.reject(no_commands,'重新行驶')


class InterlockSafety(unittest.TestCase):
    def test_watchdog_is_additive(self):
        # A longer command hold can cause a conflict despite a clear
        # ordinary reaction sweep. No velocity or sensor is injected in ROS.
        model = MODELS['mecanum']
        states = {A:(model,Pose(4.,6.3,0.),Twist(.5)),
                  B:(model,Pose(5.55,6.3,0.),Twist(-.5))}
        check_peer_braking(states,.05)
        with self.assertRaisesRegex(ValueError,'watchdog'):
            check_watchdog_stop(states,.05)
        states[B] = model, Pose(5.55,6.3,0.), STOP
        check_watchdog_stop(states,.05)

    def test_latch_requires_continuous_stop_and_no_fabricated_motion(self):
        grid,site_id = site()
        items = fixture('head_on')['members']
        cars = {n:Drive(m,grid,.1) for n,m in zip((A,B),items,strict=True)}
        latch = BrakeInterlock()
        for car in cars.values():
            car.case.begin = 0.
            car.demand = Twist(.65)
        for i in range(1,600):
            world_step(cars,i*DT,i,site_id['clearance_m']['vehicle'],interlock=latch)
            if latch.events and 'stopped_since_s' in latch.events[-1]:
                break
        self.assertFalse(latch.latched)
        self.assertTrue(all(c.state.twist == STOP for c in cars.values()))
        end = latch.events[-1]
        self.assertGreaterEqual(end['seconds']-end['stopped_since_s'],.5)
        self.assertTrue(all(c.demand == Twist(.65) for c in cars.values()))
        for car in cars.values():
            car.demand = STOP
        world_step(cars,(i+1)*DT,i+1,.05,interlock=latch)
        self.assertTrue(all(c.state.twist == STOP for c in cars.values()))

    def test_unavailable_latched_brake_no_commit(self):
        latch = BrakeInterlock()
        latch.latched.add(A)
        commits = []
        pose = Pose(4.,6.3,0.)
        p = Proposal(pose,pose,.1,Twist(.1),lambda:commits.append(1))
        car = SimpleNamespace(advance=lambda now:p)
        with self.assertRaisesRegex(ValueError,'No brake'):
            world_step({A:car},1.,1,.05,interlock=latch)
        self.assertFalse(commits)
        self.assertFalse(latch.events)

    def test_hold_restarts_on_gap(self):
        latch = BrakeInterlock()
        pose = Pose(4.,6.3,0.)
        car = Proposal(pose,pose,0.,STOP,None)
        frame = {A:car}
        for now in (0.,.25,.625,.875):
            latch.record(now,frame,{},frame if not now else {},frame,None)
        self.assertEqual(latch.latched,{A})
        latch.record(1.125,frame,{},{},frame,None)
        self.assertFalse(latch.latched)


class ParkedPriority(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid,cls.identity = site()
        cls.data = simulate('parked_priority',cls.grid,cls.identity)[0]

    def project(self):
        spec = deepcopy(self.data['spec'])
        return dict(spec, settings=dict(clearance_m=self.identity['clearance_m']),
                    reservations=allocation(spec,self.grid,self.identity['clearance_m'])['reservations'])

    def test_three_movers_with_parked_peer(self):
        result = verify(self.data,self.grid,self.identity)
        self.assertEqual(result['wait_cycle'],[A,C,B,A])
        self.assertEqual([n for _,n in result['arrivals']],[C,A,B])
        self.assertEqual(result['completed'],3)
        self.assertEqual(self.data['schedule']['reservations'][B]['after'],[A+':arrived'])
        parked = self.data['traces'][-1]
        self.assertEqual(len(parked['samples']),result['ticks'])
        self.assertFalse(parked['routes'] or parked['traffic'])
        self.assertTrue(all(r[1:4] == parked['start_base'] for r in parked['samples']))

    def test_parked_obstruction_and_frozen_cycle_never_reordered(self):
        for physical in (True,False):
            project = self.project()
            if physical:
                project['members'][-1].update(start=[6.8,5.82,0.],target=[6.8,5.82,0.])
            else:
                project['reservations'][C]['after'] = [B+':arrived']
            book = RouteCoordinator(project)
            book.initial.discard(D)
            with self.assertRaisesRegex(ValueError,'Parked member'):
                book.request(D,'goal',project['paths'][D],0.)
            for n in (B,C,A):
                book.request(n,'goal',project['paths'][n],0.)
            self.assertTrue(all('priority_cycle' not in book.records[n][0] for n in (A,B,C)))
            with self.assertRaisesRegex(ValueError,'互锁'):
                for n in (A,B,C):
                    self.assertFalse(book.grant(n,{},.1))
            self.assertFalse(book.active)

    def test_early_grant_fake_release_and_deleted_order(self):
        project = self.project()
        book = RouteCoordinator(project)
        for n in (C,B,A):
            book.request(n,'goal',project['paths'][n],.1)
        self.assertFalse(book.grant(C,{},.2))
        book.initial.discard(D)
        with self.assertRaisesRegex(ValueError,'before all requests'):
            book.grant(C,{},.05)
        with self.assertRaisesRegex(ValueError,'Unverified'):
            book.grant(A,{C+':arrived':.2},.2)
        self.assertTrue(book.grant(C,{},.2))
        for key in ('requested_s','channel_after'):
            traces = deepcopy(self.data['traces'])
            traces[0]['routes'][0][key] = .1 if key == 'requested_s' else []
            with self.assertRaisesRegex(ValueError,'precedence'):
                verify_routes(traces,project)
