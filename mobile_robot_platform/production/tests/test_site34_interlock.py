"""Replay real actuator steps on fab_map_true with a persistent conflicting request."""
import json
from math import pi
from unittest import TestCase

from tools.planar_fleet import BrakeInterlock, world_step, check_watchdog_stop
from tools.planar_traffic_stress import Drive, site, fixture
from vehicle_core.course import DT, require
from vehicle_core.model import STOP, Twist


def probe(grid, margins, case, speed):
    spec = fixture(case if case in ('parked', 'crossing', 'head_on') else 'head_on')
    cars = {}
    for i, item in enumerate(spec['members']):
        sign = 1 if i == 0 else -1
        demand = Twist(speed, 0.)
        if case == 'parked' and i:
            demand = STOP
        if case in ('reverse', 'strafe', 'turn'):
            item['vehicle']['model'] = 'mecanum'
            if case == 'reverse':
                item['start'][2] += pi
                demand = Twist(-speed, 0.)
            elif case == 'strafe':
                item['start'][2] = -pi/2
                demand = Twist(0., 0., sign*speed)
            else:
                demand = Twist(speed, sign*.035)
        car = Drive(item, grid, margins['static'])
        car.case.begin = 0.
        car.demand = demand
        cars[f'robot{i+1:02}'] = car
    guard = BrakeInterlock()
    for tick in range(1, 601):
        world_step(cars, tick*DT, tick, margins['vehicle'], interlock=guard)
        check_watchdog_stop({n:(c.case.model,c.pose,c.state.twist) for n,c in cars.items()}, margins['vehicle'])
        if guard.events and not guard.latched:
            first, last = guard.events[0], guard.events[-1]
            span = last['seconds'] - last['stopped_since_s']
            require(span >= .5 and first['cause'] and first['selected'], 'Missing intervention')
            return dict(case=case, speed=speed, trigger=first, ticks=tick, hold_s=span,
                        brakes={n:c.case.peer_brakes for n,c in cars.items()})
    raise AssertionError('No release after braking')


class Interlock(TestCase):
    def test_conflict_during_motion(self):
        grid, identity = site()
        for case in ('parked', 'crossing', 'head_on', 'reverse', 'strafe', 'turn'):
            for speed in (.35, .5):
                with self.subTest(case=case, speed=speed):
                    probe(grid, identity['clearance_m'], case, speed)


if __name__ == '__main__':
    grid, identity = site()
    print(json.dumps(dict(site=identity, mode='offline_world_step', dt=DT,
                          probes=[probe(grid, identity['clearance_m'], case, speed)
                                  for case in ('parked','crossing','head_on','reverse','strafe','turn')
                                  for speed in (.35, .5)]), indent=2))
