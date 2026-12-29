"""Protocol-2 channels on the current fab_map_true grid, without ROS."""
import base64
from copy import deepcopy
from dataclasses import replace
from types import SimpleNamespace
import unittest
import zlib

from studio.planar_evidence import verify_fleet_motion, verify_fleet_ticks
from tools.planar_fleet import Proposal, world_step
from tools.planar_routes import RouteCoordinator, channel_reservations, verify_routes
from tools.planar_traffic_stress import DT, Drive, fixture, simulate, site, verify
from vehicle_core.model import Pose, STOP, Twist, load_model


A,B,C,D = (f'robot{i:02}' for i in range(1,5))


class Channels(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid, cls.site = site()
        cls.gaps = cls.site['clearance_m']
        cls.double = simulate('double_exchange', cls.grid, cls.site)[0]
        cls.detour = simulate('channel_detour', cls.grid, cls.site)[0]

    def project(self, data):
        grid = self.grid
        return dict(members=data['spec']['members'], settings=dict(clearance_m=self.gaps),
                    fleet_protocol=2, precision_stop=True, reservations=data['schedule']['reservations'],
                    width=grid.width, height=grid.height, origin=grid.origin, resolution=grid.resolution,
                    cells=base64.b64encode(zlib.compress(grid.data)).decode())

    def test_two_cycles_in_worker_and_independent_evidence(self):
        data = self.double
        before = deepcopy(data)
        result = verify(data,self.grid,self.site)
        self.assertEqual(result['wait_cycles'], [[A,B,A],[C,D,C]])
        self.assertEqual((result['completed'],result['peak_moving']), (4,2))
        self.assertGreater(result['min_sample_gap_m'],self.gaps['vehicle'])
        first,second = result['bay_grants']
        self.assertEqual((first[2],second[2],first[1]), (B,D,second[0]))
        self.assertEqual([row[1] for row in result['arrivals']][-2:], [D,B])
        project = self.project(data)
        verify_routes(data['traces'],project)
        verify_fleet_ticks(data['traces'])
        verify_fleet_motion(data['traces'], [load_model(m['vehicle']) for m in project['members']], .05)
        self.assertEqual(data,before)

    def test_reject_lone_bay_duplicate_bays_and_insufficient_clearance(self):
        spec = fixture('double_exchange')
        for bays in ([], spec['bays'][:1], spec['bays'][:1]*2, [[3.,4.,0.],[15.4,6.87,0.]]):
            with self.subTest(bays=bays), self.assertRaisesRegex(ValueError,'No safe pullout'):
                channel_reservations(spec['members'], self.grid, bays)
        spec['members'][0]['settings']['clearance_m']['static'] = .099
        with self.assertRaisesRegex(ValueError,'clearance'):
            channel_reservations(spec['members'], self.grid, spec['bays'])

    def test_no_grant_on_fabricated_or_incomplete_stop(self):
        book = RouteCoordinator(self.project(self.double))
        for n in (D,B):
            p = book.parked[n]
            book.request(n,'bay',[[p.x,p.y], book.rules[n]['bay'][:2]],0.)
        self.assertFalse(book.grant(D,{},0.))
        with self.assertRaisesRegex(ValueError,'Unverified'):
            book.grant(D,{B+':clear':0.},0.)
        self.assertTrue(book.grant(B,{},0.))
        bay = Pose(*book.rules[B]['bay'])
        sample = Proposal(bay,bay,0.,STOP,None)
        for tick in range(30):
            book.observe(B,sample,1.+tick*DT)
        with self.assertRaisesRegex(ValueError,'Incomplete'):
            book.release(B,bay,1.5)
        self.assertIn(B,book.active)
        book.observe(B,sample,1.5)
        book.release(B,bay,1.5)
        self.assertTrue(book.grant(D,{B+':clear':1.5},1.5))

    def test_actual_return_path_must_avoid_parked_finisher(self):
        data = deepcopy(self.double)
        t = data['traces'][3]
        path = [t['plan'][0], [15.4,5.82], t['plan'][-1]]
        t['plan'] = t['routes'][1]['path'] = path
        with self.assertRaisesRegex(ValueError,'parked peer robot03'):
            verify_routes(data['traces'],self.project(data))

    def test_measured_bay_pose_is_used_for_a_changed_path(self):
        book = RouteCoordinator(self.project(self.double))
        rule = book.rules[B]
        book.request(B,'bay',[[5.5,5.82],rule['bay'][:2]],0.)
        self.assertTrue(book.grant(B,{},0.))
        actual = Pose(5.5,6.79,0.)
        for tick in range(31):
            book.observe(B,Proposal(actual,actual,0.,STOP,None),1.+tick*DT)
        book.release(B,actual,1.5)
        path = [[15.4,5.82],[15.4,6.87],[6.7,6.87],[6.7,6.0],[5.5,6.0]]
        book.request(D,'bay',path+path[-2:0:-1],1.5)
        nominal = book.models[B].envelope_pose(Pose(*rule['bay']))
        self.assertFalse(book.pending[D].blocks(nominal,.05))
        self.assertTrue(book.pending[D].blocks(book.models[B].envelope_pose(actual),.05))
        with self.assertRaisesRegex(ValueError,'parked robot02'):
            book.grant(D,{B+':clear':1.5},1.5)
        self.assertFalse(book.active)

    def test_delayed_bay_clearance_and_changed_stop_are_rejected(self):
        for field in ('order','speed','stamp','precision','yaw','dependencies'):
            data = deepcopy(self.double)
            b,d = data['traces'][1::2]
            if field == 'order':
                d['routes'][0]['granted_s'] = .5
            elif field == 'speed':
                b['samples'][238][13] = .001
            elif field == 'stamp':
                d['routes'][-1]['requested_s'] = 8.
            elif field == 'dependencies':
                data['schedule']['reservations'][D]['bay_after'] = []
            else:
                for row in b['samples'][-31:]:
                    row[1 if field=='precision' else 3] += .000011 if field=='precision' else .000175
            with self.subTest(field=field), self.assertRaises(ValueError):
                verify(data,self.grid,self.site)

    def test_actual_detours_drive_priority_not_disjoint_chords(self):
        data = deepcopy(self.detour)
        result = verify(data,self.grid,self.site)
        self.assertEqual((result['intent_conflicts'],result['conflicts'],result['peak_moving']), ([],1,1))
        leg = data['traces'][0]['routes'][0]
        self.assertEqual(leg['channel_after'],[B+':arrived'])
        leg['channel_after'] = []
        with self.assertRaisesRegex(ValueError,'precedence'):
            verify_routes(data['traces'],self.project(data))

    def test_ordinary_protocol_priority_cycle_retains_frozen_rule(self):
        data = simulate('priority_cycle',self.grid,self.site)[0]
        result = verify(data,self.grid,self.site)
        self.assertEqual(result['wait_cycle'],[A,C,B,A])
        self.assertEqual([n for _,n in result['arrivals']],[C,A,B])
        self.assertEqual(data['schedule']['reservations'][B]['after'], [A+':arrived'])
        project = self.project(data)
        untouched = RouteCoordinator(dict(project,fleet_tour={'leg':1}))
        for t in data['traces']:
            untouched.request(t['robot'],'goal',t['plan'],0.)
        self.assertFalse(any('priority_cycle' in leg for legs in untouched.records.values() for leg in legs))
        for t in data['traces']:
            t['routes'][0].pop('channel_after')
            t['routes'][0].pop('priority_cycle')
        with self.assertRaisesRegex(ValueError,'priority cycle'):
            verify_routes(data['traces'],project)

    def test_before_last_request_and_new_actual_cycle(self):
        book = RouteCoordinator(self.project(self.detour))
        book.request(A,'goal',[[2.4,5.82],[2.4,6.87],[5.5,5.82]],0.)
        self.assertFalse(book.grant(A,{},0.))
        with self.assertRaisesRegex(ValueError,'No safe pullout'):
            book.request(B,'goal',[[2.4,6.87],[2.4,5.82],[5.5,6.87]],1.)
        self.assertFalse(book.grant(A,{},1.))
        self.assertFalse(book.active)

    def test_reject_motion_without_grant_atomically(self):
        book = RouteCoordinator(self.project(self.detour))
        commits = []
        cars = {}
        for name,pose in book.parked.items():
            step = Proposal(pose,pose,.001,Twist(.01) if name == B else STOP,lambda: commits.append(1))
            case = SimpleNamespace(routes=book,model=book.models[name],begin=0.)
            cars[name] = SimpleNamespace(case=case,advance=lambda now,p=step:p,publish=lambda *_: None)
        with self.assertRaisesRegex(ValueError,'without channel grant'):
            world_step(cars,DT,1,.05)
        self.assertFalse(commits)

    def test_sixteen_simultaneous_brakes_or_no_world_commit(self):
        spec = fixture('burst_16')
        cars = {f'robot{i:02}': Drive(m,self.grid,.1) for i,m in enumerate(spec['members'],1)}
        for car in cars.values():
            car.demand = Twist(.65)
        for tick in range(1,141):
            world_step(cars,tick*DT,tick,self.gaps['vehicle'])
        last = cars['robot16']
        advance = last.advance
        last.advance = lambda now: replace(advance(now),brake=None)
        with self.assertRaisesRegex(ValueError,'unavailable'):
            world_step(cars,141*DT,141,self.gaps['vehicle'])
        self.assertTrue(all(len(c.samples)==140 and not c.case.peer_brakes for c in cars.values()))
        last.advance = advance
        world_step(cars,141*DT,141,self.gaps['vehicle'])
        self.assertTrue(all(len(c.samples)==141 and c.samples[-1][9] and c.case.peer_brakes == 1
                            for c in cars.values()))
