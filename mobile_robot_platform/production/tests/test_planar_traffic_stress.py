"""Offline deterministic stress, admission and tamper checks on the configured site."""
from copy import deepcopy
from dataclasses import replace
from itertools import combinations
from random import Random
from types import SimpleNamespace
import unittest

from tools.planar_fleet import Proposal, select_brakes
from tools.planar_peer_guard import check_peer_braking
from tools.planar_routes import channel_plan
from tools.planar_traffic_stress import (BRAKING, DT, Drive, allocation, compare_brakes,
                                         fixture, simulate, site, verify)
from vehicle_core.model import MODELS, Pose, STOP, Twist
from vehicle_core.traffic import check_sweeps


class TrafficStress(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid, cls.identity = site()
        cls.gaps = cls.identity['clearance_m']

    def run_case(self, name):
        return simulate(name, self.grid, self.identity)[0]

    def replay(self, data):
        return verify(data, self.grid, self.identity)

    def test_forced_brakes_preserve_exhaustive_order(self):
        """Compare with every legal subset for small mixed, simultaneous conflicts."""
        rng = Random(491)
        results = set()
        for case in range(240):
            robots, group, brakes = {}, {}, {}
            x = 0.
            for idx in range(2 + case % 4):
                name = f'robot{idx+1:02}'
                model = rng.choice(list(MODELS.values()))
                robots[name] = SimpleNamespace(case=SimpleNamespace(
                    model=model, project={'priority': rng.randrange(3)}))
                x += rng.uniform(.87, 1.45)
                pose = Pose(x, rng.uniform(-.1,.1), 0.)
                speed = rng.uniform(-.85, .85)
                brake = Proposal(pose, pose, 0., STOP, None)
                if rng.random() > .12:
                    brakes[name] = brake
                group[name] = Proposal(pose, pose.compose(Pose(speed*DT,0.,0.)), abs(speed)*DT,
                                       Twist(speed), None, (lambda b=brake: b) if name in brakes else None)
            order = sorted(brakes, key=lambda n: (robots[n].case.project['priority'], -int(n[-2:])))
            expected = None
            for size in range(len(order)+1):
                for subset in combinations(order, size):
                    trial = group | {n: brakes[n] for n in subset}
                    try:
                        check_sweeps({n: (robots[n].case.model.envelope_pose(p.before), p.reach)
                                      for n,p in trial.items()}, .05)
                        check_peer_braking({n: (robots[n].case.model, p.after, p.twist)
                                            for n,p in trial.items()}, .05)
                    except ValueError:
                        continue
                    expected = subset
                    break
                if expected is not None:
                    break
            if expected is None:
                with self.assertRaises(ValueError):
                    select_brakes(robots, group, .05)
                results.add(-1)
            else:
                self.assertEqual(tuple(select_brakes(robots, group, .05)), expected, case)
                results.add(len(expected))
        self.assertTrue({-1, 0, 1, 2} <= results)

    def test_actual_proposals_require_peer_braking(self):
        for case in BRAKING:
            with self.subTest(case=case):
                data = self.run_case(case)
                metrics = self.replay(data)
                self.assertEqual(metrics['completed'], 0)
                self.assertGreater(metrics['min_sample_gap_m'], self.gaps['vehicle'])
                event, = metrics['intervention']
                comparison = compare_brakes(data, self.grid, metrics, repeats=1)
                self.assertEqual(comparison['brakes'], event['brakes'])
                self.assertIn('blocked peer braking sweep', event['cause'])
                self.assertEqual(len(event['brakes']), 2 if case == 'head_on' else 1)
                for trace in data['traces']:
                    if trace['robot'] in event['brakes']:
                        frame = trace['samples'][event['tick']-1]
                        self.assertTrue(frame[9])
                        self.assertGreater(frame[10], frame[4])
                        self.assertGreater(frame[4], 0.)
                if case == 'parked':
                    parked = data['traces'][1]
                    self.assertTrue(all(s[1:4] == parked['start_base'] for s in parked['samples']))

    def test_eight_simultaneous_brakes_and_one_missing(self):
        data = self.run_case('burst_8')
        result = self.replay(data)
        event, = result['intervention']
        self.assertEqual(result['peak_moving'], 8)
        self.assertTrue(compare_brakes(data, self.grid, result, repeats=1)['matches_world_step'])
        self.assertEqual(event['brakes'], [t['robot'] for t in data['traces']])
        self.assertEqual(result['completed'], 0)
        trace = data['traces'][-1]
        trace['peer_brakes'] = 0
        trace['samples'][event['tick']-1][9] = False
        with self.assertRaisesRegex(ValueError, 'Committed motion'):
            self.replay(data)
        # Make the omitted brake physically consistent as well. This leaves
        # an unsafe pair even though the other seven cars braked correctly.
        car = Drive(data['spec']['members'][-1], self.grid, self.gaps['static'])
        for row in trace['samples'][:event['tick']]:
            car.demand = Twist.from_vector(row[6:9])
            car.advance(row[0]).commit()
        trace['samples'][event['tick']-1] = car.samples[-1]
        with self.assertRaisesRegex(ValueError, 'blocked peer braking sweep: robot07 / robot08'):
            self.replay(data)

    def test_brake_search_refuses_partial_world_budget_or_missing_brake_without_commit(self):
        data = self.run_case('head_on')
        tick = self.replay(data)['intervention'][0]['tick']
        cars = {t['robot']: Drive(m, self.grid, self.gaps['static'])
                for t,m in zip(data['traces'], data['spec']['members'], strict=True)}
        for car in cars.values():
            car.demand = Twist(.65)
            for i in range(1,tick):
                car.advance(i*DT).commit()
        group = {n: c.advance(tick*DT) for n,c in cars.items()}
        gap = self.gaps['vehicle']
        with self.assertRaisesRegex(ValueError, 'Incomplete world'):
            select_brakes(cars, {'robot01':group['robot01']}, gap)
        with self.assertRaisesRegex(ValueError, 'budget'):
            select_brakes(cars, group, gap, max_trials=0)
        with self.assertRaisesRegex(ValueError, 'unavailable'):
            select_brakes(cars, dict(group, robot02=replace(group['robot02'], brake=None)), gap)
        with self.assertRaisesRegex(ValueError, 'No safe'):
            select_brakes(cars, dict(group, robot02=replace(group['robot02'], brake=lambda: group['robot02'])), gap)
        self.assertEqual(set(select_brakes(cars, group, gap, max_trials=1)), set(cars))
        self.assertTrue(all(len(c.samples) == tick-1 for c in cars.values()))

    def test_deterministic_frames_and_changed_braking_evidence(self):
        data = self.run_case('head_on')
        self.assertEqual(data, self.run_case('head_on'))
        tick = self.replay(data)['intervention'][0]['tick']
        for col,value in ((0, 1.), (1, 2.), (4, .65), (6, 0.), (9, False), (10, .2)):
            bad = deepcopy(data)
            bad['traces'][0]['samples'][tick-1][col] = value
            with self.subTest(col=col), self.assertRaises(ValueError):
                self.replay(bad)
        bad = deepcopy(data)
        bad['traces'][0]['peer_brakes'] = 0
        with self.assertRaisesRegex(ValueError, 'counters'):
            self.replay(bad)
        bad = deepcopy(data)
        bad['traces'][1]['routes'] = [{'kind':'goal', 'released_s':1.}]
        with self.assertRaisesRegex(ValueError, 'no route releases'):
            self.replay(bad)
        for trace in data['traces']:
            trace['samples'].pop()
        with self.assertRaisesRegex(ValueError, 'final stop'):
            self.replay(data)

    def test_actual_detour_conflict_and_priority(self):
        members = [dict(vehicle={'model':'mecanum'}, priority=i, start=[0.,y,0.], target=[6.,y,0.])
                   for i,y in enumerate((0.,3.))]
        paths = {'robot01':[[0.,0.],[6.,0.]], 'robot02':[[0.,3.],[6.,3.]]}
        def plan():
            return channel_plan(members, paths, .05, clear=lambda n,route: True)
        self.assertEqual(plan()['conflicts'], [])
        for path in paths.values():
            path.insert(1, [3.,1.5])
        self.assertEqual(plan()['reservations']['robot01']['after'], ['robot02:arrived'])
        members[0]['priority'] = 1
        self.assertEqual(plan()['reservations']['robot02']['after'], ['robot01:arrived'])
        # The priority winner must wait when its goal would block a peer.
        paths['robot02'].insert(-1, [6.,0.])
        self.assertEqual(plan()['reservations']['robot01']['after'], ['robot02:arrived'])
        with self.assertRaisesRegex(ValueError, 'map clearance'):
            channel_plan(members, paths, .05, clear=lambda n,route: n != 'robot01')

    def test_no_unsafe_or_unreachable_pullout(self):
        spec = fixture('exchange')
        allowed = allocation(spec, self.grid, self.gaps)
        self.assertEqual(allowed['cycle'], ['robot01','robot02','robot01'])
        self.assertEqual(allowed['pullout']['bay'], [5.5,6.95,0.])
        blocked = deepcopy(allowed['pullout'])
        blocked['out'].insert(1, [3.,4.])
        own_lane, blocked_return = spec['pullouts'][:2]
        for options in ([], [own_lane], [blocked_return], [blocked]):
            with self.subTest(options=options), self.assertRaisesRegex(ValueError, 'No safe pullout'):
                allocation(dict(spec,pullouts=options), self.grid, self.gaps)
        bad = deepcopy(spec)
        bad['paths']['robot01'].insert(1, [3.,4.])
        with self.assertRaisesRegex(ValueError, 'map clearance'):
            allocation(bad, self.grid, self.gaps)

    def test_admission_requires_distinct_stops_valid_paths_and_clearance(self):
        for field in ('start','target'):
            spec = fixture('junction')
            spec['members'][1][field] = spec['members'][0][field]
            with self.assertRaises(ValueError):
                allocation(spec, self.grid, self.gaps)
        for path in ([], [[3.5,6.3]], [[3.5,6.3],[float('nan'),0.]]):
            spec = fixture('junction')
            spec['paths']['robot01'] = path
            with self.assertRaises(ValueError):
                allocation(spec, self.grid, self.gaps)
        spec = fixture('junction')
        for field in ('vehicle', 'static'):
            with self.subTest(field=field), self.assertRaises(ValueError):
                allocation(spec, self.grid, {**self.gaps, field:-.01})
        spec['members'][0]['target'] = spec['members'][0]['start']
        with self.assertRaises(ValueError):
            allocation(spec, self.grid, self.gaps)

    def test_two_independent_cycles_cannot_borrow_one_retreat(self):
        spec = fixture('exchange')
        extra = deepcopy(spec['members'])
        for member in extra:
            for key in ('start','target'):
                member[key][0] += 10.
        spec['members'].extend(extra)
        spec['paths'].update(robot03=[[12.4,5.65],[15.5,5.65]], robot04=[[15.5,5.65],[12.4,5.65]])
        with self.assertRaisesRegex(ValueError, 'No safe pullout'):
            allocation(spec, self.grid, self.gaps)

    def test_scheduled_crossing_and_tampered_grants(self):
        data = self.run_case('junction')
        metrics = self.replay(data)
        self.assertEqual((metrics['queued'], metrics['completed'], metrics['peak_moving']), (1,2,1))
        self.assertFalse(metrics['intervention'])
        for field in ('blockers', 'granted_s', 'path', 'released_s'):
            bad = deepcopy(data)
            trace = bad['traces'][1]
            trace['routes'][0][field] = [] if field == 'blockers' else [[0.,0.]] if field == 'path' else 0.
            if field == 'granted_s':
                trace['traffic'][0]['seconds'] = 0.
            with self.subTest(field=field), self.assertRaises(ValueError):
                self.replay(bad)
        bad = deepcopy(data)
        bad['site']['sha256']['map_pgm'] = 'other'
        with self.assertRaisesRegex(ValueError, 'Site'):
            self.replay(bad)
        data['traces'][1]['samples'][0][6] = .1
        with self.assertRaisesRegex(ValueError, 'requested motion'):
            self.replay(data)

    def test_retreat_clear_hold_and_return_to_original_goal(self):
        data = self.run_case('exchange')
        result = self.replay(data)
        self.assertEqual(result['completed'], 2)
        winner, owner = data['traces']
        outbound, resume = owner['routes']
        self.assertEqual(outbound['released_s'], winner['routes'][0]['granted_s'])
        self.assertEqual(resume['granted_s'], winner['routes'][0]['released_s'])
        self.assertEqual(resume['path'][-1], data['spec']['members'][1]['target'][:2])
        altered = deepcopy(data)
        altered['schedule']['cycle'] = []
        with self.assertRaisesRegex(ValueError, 'wait graph'):
            self.replay(altered)
        owner['samples'][round(outbound['released_s']/DT)-5][4] = .02
        with self.assertRaisesRegex(ValueError, 'full stop'):
            self.replay(data)

    def test_ring_and_large_queues(self):
        ring = allocation(fixture('ring_8'), self.grid, self.gaps)
        self.assertEqual(len(set(ring['cycle'])), 8)
        self.assertEqual(ring['order'][0], 'robot07')
        self.assertEqual(ring['order'][-1], 'robot08')
        for n in (8,16,24):
            allocation_result = allocation(fixture(f'queue_{n}'), self.grid, self.gaps)
            self.assertFalse(allocation_result['cycle'])
            self.assertEqual(len(allocation_result['order']), n)
            self.assertGreaterEqual(len(allocation_result['conflicts']), n)
        for n in (8,16,32):
            p = allocation(fixture(f'parallel_{n}'), self.grid, self.gaps)
            self.assertFalse(p['conflicts'])
        self.assertEqual(self.replay(self.run_case('parallel_8'))['peak_moving'], 8)
