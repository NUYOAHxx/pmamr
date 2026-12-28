"""Runtime path ownership and atomic braking in the shared GT world."""
from copy import deepcopy
from types import SimpleNamespace
import unittest

from tools.planar_fleet import Proposal, world_step
from tools.planar_routes import RouteCoordinator, verify_routes
from vehicle_core.course import DT
from vehicle_core.drive import Actuation, motion_step
from vehicle_core.model import MODELS, Pose, STOP, Twist


class TestRoutes(unittest.TestCase):
    def setUp(self):
        self.names = ('robot01', 'robot02')
        self.project = dict(members=[
            dict(vehicle=dict(model='differential'), start=[0,y,0], target=[6,y,0], priority=p)
            for p, y in enumerate((0., 3.))],
            reservations={n: dict(after=[], bay=None) for n in self.names},
            settings=dict(clearance_m=dict(vehicle=.05)))
        self.paths = [[[0.,y],[3.,1.5],[6.,y]] for y in (0.,3.)]

    def test_detours_cross_despite_disjoint_chords_and_wait_through_hold(self):
        a,b = self.names
        routes = RouteCoordinator(self.project)
        routes.request(a, 'goal', self.paths[0], .1)
        self.assertFalse(routes.grant(a, {}, .2))
        routes.request(b, 'goal', self.paths[1], .3)
        self.assertFalse(routes.grant(a, {}, .4))
        self.assertTrue(routes.grant(b, {}, .5))
        self.assertFalse(routes.grant(a, {}, 2.))
        routes.release(b, Pose(6.12,3.,0.), 3.)
        self.assertTrue(routes.grant(a, {b+':arrived':3.}, 3.1))
        self.assertEqual(routes.records[a][0]['blockers'], [b])
        routes.release(a, Pose(6.12,0.,0.), 5.)
        traces = [dict(robot=n, plan=self.paths[i], routes=deepcopy(routes.records[n]),
                       traffic=[dict(event='start', seconds=start), dict(event='arrived', seconds=end)])
                  for i,(n,start,end) in enumerate(((a,3.1,5.),(b,.5,3.)))]
        verify_routes(traces, self.project)
        traces[0]['routes'][0]['granted_s'] = traces[0]['traffic'][0]['seconds'] = 2.5
        with self.assertRaisesRegex(ValueError, 'Overlapping'):
            verify_routes(traces, self.project)
        traces[0]['routes'][0]['path'][1][0] += .01
        with self.assertRaisesRegex(ValueError, 'tracking'):
            verify_routes(traces, self.project)

    def test_disjoint_grants_and_occupied_destination(self):
        a,b = self.names
        routes = RouteCoordinator(self.project)
        for i,n in enumerate(self.names):
            routes.request(n, 'goal', [[0.,3.*i],[6.,3.*i]], .1)
        self.assertTrue(routes.grant(a, {}, .2))
        self.assertTrue(routes.grant(b, {}, .2))
        routes = RouteCoordinator(self.project)
        routes.request(a, 'goal', [[0.,0.],[6.,3.],[6.,0.]], .1)
        routes.request(b, 'goal', [[0.,3.],[6.,3.]], .1)
        # The nominal winner would park across the other's detour.
        self.assertFalse(routes.grant(b, {}, .2))
        self.assertTrue(routes.grant(a, {}, .2))

    def test_deadlock_stops_before_motion(self):
        a,b = self.names
        routes = RouteCoordinator(self.project)
        for i,n in enumerate(self.names):
            routes.request(n, 'goal', [[0.,3.*(1-i)], [6.,3.*i]], .1)
        self.assertFalse(routes.grant(a, {}, .2))
        with self.assertRaisesRegex(ValueError, '互锁'):
            routes.grant(b, {}, .2)
        self.assertFalse(routes.active)

    def test_world_brakes_before_contact_with_parked_peer(self):
        from dataclasses import replace
        model = MODELS['differential']
        cars = {}
        for i, n in enumerate(self.names):
            case = SimpleNamespace(model=model, project=dict(priority=i), peer_brakes=0)
            cars[n] = SimpleNamespace(case=case, pose=Pose(1.4*i, 0.,0.),
                                      state=Actuation.stopped(model), publish=lambda *_: None)
        first, parked = cars.values()
        first.state = replace(first.state, twist=Twist(.4))
        def prepare(car, requested):
            def advance(now):
                def make(demand):
                    after, state, bound = motion_step(model, car.pose, car.state, demand, DT)
                    def commit():
                        car.pose, car.state = after, state
                    return Proposal(car.pose, after, bound, state.twist, commit,
                                    (lambda: make(STOP)) if demand != STOP else None)
                return make(requested)
            return advance
        first.advance = prepare(first, Twist(.5))
        parked.advance = prepare(parked, STOP)
        for tick in range(180):
            world_step(cars, tick*DT, tick, .05)
            if first.case.peer_brakes:
                first.advance = prepare(first, STOP)
        self.assertGreater(first.case.peer_brakes, 0)
        self.assertEqual(first.state.twist, STOP)
        self.assertEqual(parked.pose.x, 1.4)
        self.assertGreater(parked.pose.x-first.pose.x, .84+.05)
