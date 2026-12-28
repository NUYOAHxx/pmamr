from contextlib import ExitStack
from io import StringIO
import socket
import tempfile
from pathlib import Path
import time
import json
from math import cos, pi, sin
from types import SimpleNamespace
from unittest import TestCase

from evaluation.fleet import verify_frames
from isaac_runtime.run import Channel, dispatch
from test_production import Files, ROOT
from vehicle_core.course import prepare, read_json, verify_run, write_json
from vehicle_core.traffic import parking_boxes
from vehicle_core.fleet import load_fleet, prepare_fleet
from vehicle_core.model import MODEL, MODELS, STOP, Pose, Twist
from vehicle_core.perception import SCAN_COUNT
from vehicle_core.protocol import Wire, validate_sample
from vehicle_core.traffic import add_peers, assignment, check_sweeps, overlap, schedule, yield_set, zone_holds
from vehicle_core.stability import DirectionGuard
from vehicle_core.departure import DepartureQueue
from vehicle_core.protocol import Ownership, NANO
from vehicle_core.traffic import alignment_box, planning_ranges
from vehicle_core.nav_config import nav_parameters


class TerminalTurns(TestCase):
    def test_only_terminal_rotation_and_release(self):
        pose = Pose(0., 0., 0.)
        rotation = Twist(0., .3)
        def turn(phase, gap, actual=STOP, demand=rotation, active=False):
            return alignment_box(MODEL, pose, Pose(gap, 0., 1.), phase, actual, demand, active)
        self.assertTrue(turn('nav', .09))
        self.assertTrue(turn('fine', .00004))
        self.assertTrue(turn('fine', 0., STOP, STOP, True))
        self.assertIsNone(turn('fine', .01))
        self.assertIsNone(turn('nav', .11))
        self.assertIsNone(turn('nav', .01, Twist(0., .2, .08)))
        for phase in ('idle', 'ready', 'nav_stop', 'settle', 'done'):
            self.assertIsNone(turn(phase, 0.))

    def test_offset_corner_arc_and_wrap(self):
        for model in MODELS.values():
            base = Pose(1., -2., .3)
            for angle in (-pi/2, pi/2):
                center, hx, hy = alignment_box(model, base, Pose(1., -2., .3+angle), 'fine', STOP,
                                               Twist(0., angle/5))
                for tick in range(101):
                    local = center.inverse().compose(base.compose(Pose(0., 0., angle*tick/100)))
                    for x, y in model.footprint:
                        corner = local.compose(Pose(x, y, 0.))
                        self.assertLessEqual(abs(corner.x), hx + 1e-9)
                        self.assertLessEqual(abs(corner.y), hy + 1e-9)
        _, _, hy = alignment_box(MODEL, Pose(0., 0., pi-.01), Pose(0., 0., -pi+.01),
                                 'fine', STOP, Twist(0., .04))
        self.assertLess(hy, .28)

    def test_side_turn_does_not_reserve_lane_or_junction(self):
        for kind in ('lane_x', 'junction'):
            zone = {'test': dict(kind=kind, bounds=[-2., -1., 2., 1.])}
            for lateral, expected in ((.95, set()), (.70, {'passing'})):
                base = Pose(-1.6, lateral, 0.)
                states = {'turning': (MODEL, base, Twist(0., -.35)),
                          'passing': (MODEL, Pose(-3., 0., 0.), Twist(.8, 0.))}
                box = alignment_box(MODEL, base, Pose(-1.6, lateral, -pi/2), 'fine', STOP, states['turning'][2])
                for order in (list(states), list(reversed(states))):
                    self.assertEqual(yield_set(states, order, zone, {'turning': box}), expected)

    def test_vehicle_in_turn_can_clear(self):
        base = Pose(0., 0., 0.)
        states = {'turning': (MODEL, base, Twist(0., .35)),
                  'leaving': (MODEL, Pose(.1, .65, 0.), Twist(.7, 0.))}
        box = alignment_box(MODEL, base, Pose(0., 0., pi/2), 'fine', STOP, states['turning'][2])
        self.assertEqual(yield_set(states, list(states), aligning={'turning': box}), {'turning'})

    def test_planning_projection_preserves_nearer_hits_and_raw_scan(self):
        raw = [float('inf')]*SCAN_COUNT
        raw[179] = .4
        origin = Pose(0., 0., 0.)
        box = alignment_box(MODEL, Pose(2., .45, 0.), Pose(2., .45, -pi/2), 'fine', STOP, Twist(0., -.3))
        ranges = planning_ranges(raw, origin, [box])
        self.assertEqual(ranges[179], .4)
        self.assertLess(ranges[185], 2.)
        self.assertEqual(raw[185], float('inf'))
        self.assertEqual(planning_ranges(raw, origin, []), raw)


def task(name, goal, priority=1, resources=()):
    return dict(id=name, priority=priority, goal_center_map=goal,
                eligible=['first', 'second'], resources=list(resources))


def route(start, goal):
    return SimpleNamespace(start=Pose(*start, 0.), goal=Pose(*goal, 0.), model=MODEL)


class Traffic(TestCase):
    def test_parked_vehicle_in_lane_boundary_does_not_reserve_corridor(self):
        lane = {'aisle': dict(kind='lane_x', bounds=[-2, -1, 2, 1])}
        states = {'parked': (MODEL, Pose(-1.6, 0.86, 0.), STOP),
                  'moving': (MODEL, Pose(-3., 0., 0.), Twist(.8, 0.))}
        for order in (list(states), list(reversed(states))):
            self.assertFalse(yield_set(states, order, lane))
            self.assertFalse(zone_holds(lane, states, order))

    def test_blocked_approach_and_offset_bypass(self):
        parked = MODEL, Pose(0., 0.2, 0.), STOP
        states = {'parked': parked, 'moving': (MODEL, Pose(-1., 0., 0.), Twist(.6, 0.))}
        self.assertEqual(yield_set(states, list(states)), {'moving'})
        states['moving'] = MODEL, Pose(-1., -.55, 0.), Twist(.6, 0.)
        self.assertFalse(yield_set(states, list(states)))
        with self.assertRaisesRegex(ValueError, 'blocked relative sweep'):
            check_sweeps({'parked': (MODEL.envelope_pose(parked[1]), 0.),
                          'moving': (MODEL.envelope_pose(Pose(-.82, 0., 0.)), .03)})

    def test_close_vehicles_can_separate(self):
        states = {'first': (MODEL, Pose(0., 0., 0.), Twist(-.2, 0.)),
                  'second': (MODEL, Pose(.86, 0., 0.), Twist(.2, 0.))}
        self.assertFalse(yield_set(states, list(states)))

    def test_priority_inverts_if_only_lower_rank_can_clear(self):
        states = {'first': (MODEL, Pose(-1., 0., 0.), Twist(.8, 0.)),
                  'second': (MODEL, Pose(0., 0., pi/2), Twist(.32, 0.))}
        self.assertEqual(yield_set(states, list(states)), {'first'})

    def test_matching_avoids_greedy_dead_end(self):
        starts = {'first': [0, 0], 'second': [4, 0]}
        tasks = [task('near', [1, 0]), task('far', [5, 0])]
        self.assertEqual(assignment(starts, tasks)['first']['id'], 'near')
        tasks[1]['eligible'] = ['first']
        self.assertEqual(assignment(starts, tasks)['second']['id'], 'near')
        tasks[0]['eligible'] = ['first']
        with self.assertRaises(ValueError):
            assignment(starts, tasks)

    def test_reservation_uses_larger_vehicle_clearance_on_either_route(self):
        from math import hypot
        _, x, y = MODEL.envelope_pose(Pose(0, 0, 0))
        gap = 2*hypot(x, y) + .15
        cases = {'first': route((-4, 0), (2, 0)), 'second': route((-2, gap), (4, gap))}
        jobs = {'first': task('one', [], 1), 'second': task('two', [], 2)}
        self.assertFalse(schedule(cases, jobs)['first'])
        cases['second'].settings = {'clearance_m': {'vehicle': .2}}
        self.assertEqual(schedule(cases, jobs)['first'], ['second'])

    def test_crossing_and_opposite_resource_order(self):
        cases = {'first': route((-3, 0), (3, 0)), 'second': route((0, -3), (0, 3))}
        jobs = {'first': task('one', [], 1), 'second': task('two', [], 2)}
        self.assertEqual(schedule(cases, jobs)['first'], ['second'])
        cases['second'] = route((-3, 3), (3, 3))
        self.assertFalse(schedule(cases, jobs)['first'])
        jobs['first']['resources'] = ['a', 'b']
        jobs['second']['resources'] = ['b', 'a']
        waits = schedule(cases, jobs)
        self.assertEqual(waits, {'second': [], 'first': ['second']})
        channels = {name: SimpleNamespace(group={'conflicts': deps}, control=SimpleNamespace(phase='ready'),
                                          released=False) for name, deps in waits.items()}
        dispatch(channels)
        self.assertTrue(channels['second'].released)
        self.assertTrue(channels['first'].released)

    def test_traffic_is_local_and_allows_convoys(self):
        zones = {'aisle': dict(kind='lane_x', bounds=[-2, -1, 2, 1])}
        states = {'first': (MODEL, Pose(0., 0., 0.), Twist(.5, 0.)),
                  'second': (MODEL, Pose(-3., 0., 0.), Twist(.5, 0.))}
        self.assertFalse(yield_set(states, list(states), zones))
        states['second'] = MODEL, Pose(9., 0., pi), Twist(.5, 0.)
        self.assertFalse(zone_holds(zones, states, list(states)))
        states['second'] = MODEL, Pose(3., 0., pi), Twist(.5, 0.)
        self.assertEqual(zone_holds(zones, states, ['second', 'first']), {'second'})
        states['first'] = MODEL, Pose(6., 0., 0.), Twist(.5, 0.)
        self.assertFalse(zone_holds(zones, states, list(states)))

    def test_reverse_guard_requires_persistent_change_and_never_delays_zero(self):
        guard = DirectionGuard()
        left, right = Twist(.4, .3), Twist(.4, -.3)
        self.assertEqual(guard.filter(0, left), left)
        self.assertEqual(guard.filter(50000000, right), STOP)
        self.assertEqual(guard.filter(100000000, left), left)
        self.assertEqual(guard.filter(150000000, right), STOP)
        self.assertEqual(guard.filter(250000000, right), right)
        self.assertEqual(guard.filter(260000000, STOP), STOP)
        with self.assertRaises(ValueError):
            guard.filter(12000, left)

    def test_nine_independent_lanes_and_overlapping_staging(self):
        cases = {str(index): route((0, index*2), (5, index*2)) for index in range(9)}
        jobs = {name: task(name, []) for name in cases}
        self.assertFalse(any(schedule(cases, jobs).values()))
        cases['1'] = cases['0']
        with self.assertRaises(ValueError):
            schedule(cases, jobs)

    def test_peer_rays_occlusion_and_departure(self):
        def scan(location):
            rings = [[None]*SCAN_COUNT for _ in range(3)]
            rings[0][180] = 0.4
            return add_peers(rings, MODEL, Pose(0., 0., 0.), [(MODEL, location)])
        visible = scan(Pose(2., 0., 0.))
        self.assertEqual(visible[0][180], 0.4)
        self.assertAlmostEqual(visible[1][180], 2. - MODEL.length/2)
        self.assertIsNone(scan(Pose(2., 2., 0.))[1][180])

    def test_relative_motion_and_rotated_sweep(self):
        states = {'first': (MODEL, Pose(-1., 0., 0.), Twist(0.6, 0.)),
                  'second': (MODEL, Pose(0., -1., pi/2), Twist(0.6, 0.))}
        self.assertIn('second', yield_set(states, list(states)))
        states['second'] = (MODEL, Pose(0., 4., pi/2), STOP)
        self.assertFalse(yield_set(states, list(states)))
        first = MODEL.envelope_pose(Pose(0., 0., 0.))
        second = MODEL.envelope_pose(Pose(MODEL.envelope[2]+MODEL.width/2+.03, 0., pi/2))
        self.assertFalse(overlap(first, second))
        with self.assertRaisesRegex(ValueError, 'relative sweep'):
            check_sweeps({'first': (first, .02), 'second': (second, .02)})

    def test_replay_rejects_wrong_clock_contact_and_premature_entry(self):
        models = {'first': MODEL, 'second': MODELS['dual_steer']}
        def replay(stamp, distance, phase):
            streams = {}
            for name in models:
                row = dict(stamp_ns=1 if name == 'first' else stamp, phase='ready' if name == 'first' else phase,
                           xyz=[0 if name == 'first' else distance, 0, 0], xyzw=[0, 0, 0, 1],
                           reset=False, dispatched=False, drive_vxyw=[0, 0, 0])
                streams[name] = StringIO(json.dumps(row))
            return verify_frames(streams, models)
        self.assertEqual(replay(1, 2, 'ready'), 1)
        for values in ((2, 2, 'ready'), (1, 0, 'ready'), (1, 2, 'nav')):
            with self.assertRaises(ValueError):
                replay(*values)


class Departures(TestCase):
    def setUp(self):
        self.policy = dict(center_map=[0, 0, 0], interval_s=5., min_distance_m=2.,
                           rule='any', order=['a', 'b', 'c'])
        self.queue = DepartureQueue(dict(map_from_world=[0, 0, 0], fleet=dict(shared_start=self.policy)),
                                    dict.fromkeys('abc', MODEL))
        self.rows = {name: dict(queued=True, stamp_ns=0, xyz=[-MODEL.center_x, y, 0],
                                xyzw=[0, 0, 0, 1], drive_vxyw=[0, 0, 0]) for name, y in zip('abc', (0, 2, 4), strict=True)}
        self.assertEqual(self.queue.candidate(self.rows), 'a')
        self.queue.advance()
        self.rows['a'].update(queued=False, phase='nav')

    def test_time_starts_with_motion_and_clearance_is_mandatory(self):
        row = self.rows['a']
        row['stamp_ns'] = 200*NANO
        self.assertIsNone(self.queue.candidate(self.rows))
        row['xyz'][0] += .1
        self.assertIsNone(self.queue.candidate(self.rows))
        row['stamp_ns'] += 6*NANO
        self.assertIsNone(self.queue.candidate(self.rows))
        row['xyz'][0] += 1.
        self.assertEqual(self.queue.candidate(self.rows), 'b')

    def test_done_and_returning_vehicles(self):
        self.rows['a'].update(xyz=[2.5, 0, 0], phase='done')
        self.assertEqual(self.queue.candidate(self.rows), 'b')
        self.queue.advance()
        self.rows['b'].update(queued=False, xyz=[-3, 0, 0])
        self.rows['a'].update(xyz=[1.2, 0, 0], phase='nav', drive_vxyw=[-.5, 0, 0])
        self.assertIsNone(self.queue.candidate(self.rows))
        self.rows['a'].update(xyz=[0, 0, 0], phase='done', drive_vxyw=[0, 0, 0])
        self.assertIsNone(self.queue.candidate(self.rows))

    def test_shared_start_respects_turn_sweep(self):
        self.rows['a'].update(xyz=[-.12, .8, 0], phase='fine')
        self.policy['min_distance_m'] = .7
        self.rows['a']['alignment_world'] = [0., .65, 0., .5, .48]
        self.assertIsNone(self.queue.candidate(self.rows))
        del self.rows['a']['alignment_world']
        self.assertEqual(self.queue.candidate(self.rows), 'b')

    def test_rule_and_simulation_time(self):
        self.rows['a']['xyz'][0] += 2.1
        for rule in ('distance', 'any', 'all', 'time'):
            self.policy['rule'] = rule
            self.assertEqual(self.queue.candidate(self.rows), 'b' if rule in ('distance', 'any') else None)
        self.rows['a']['stamp_ns'] = 5*NANO
        self.policy['rule'] = 'all'
        self.assertEqual(self.queue.candidate(self.rows), 'b')

    def test_queue_still_locks_on_lost_feedback_or_early_navigation(self):
        for lost in (True, False):
            owner = Ownership('hash', defer_reset=True)
            owner.check_clock(1, 1.)
            for seq, kind in enumerate(('hello', 'reset'), 1):
                owner.receive(dict(kind=kind, case_sha256='hash', seq=seq, ack_ns=1), 1., STOP)
            self.assertTrue(owner.queued)
            if lost:
                owner.target(2.)
            else:
                owner.receive(dict(kind='phase', phase='nav', seq=3, ack_ns=1), 1., STOP)
            self.assertTrue(owner.fault)


class FleetPreparation(Files):
    def test_shared_manifest_and_parking_checks(self):
        data = read_json(ROOT / 'configs/fleet.shared.example.json')
        data['course'] = self.course.name
        data['shared_start']['center_map'] = [-.85, -.55, 0.]
        config = self.work / 'shared.json'
        for index, lateral in enumerate((.55, -.55)):
            data['tasks'][index]['goal_center_map'] = [.85, lateral, 0.]
        data['robots'][0]['parking_center_map'] = [-.85, .55, 0.]
        for slot in ([-.85, -.55, 0.], [40., 40., 0.], [-.85, .55, 0.]):
            data['robots'][1]['parking_center_map'] = slot
            write_json(config, data)
            with self.assertRaises(ValueError):
                prepare_fleet(config, self.run_dir)
        data['robots'].reverse()
        data['robots'][0]['parking_center_map'] = [-.85, -.55, 0.]
        write_json(config, data)
        prepare_fleet(config, self.run_dir)
        cases = load_fleet(self.run_dir)
        self.assertEqual(cases['robot01'].start, cases['robot02'].start)
        self.assertNotEqual(cases['robot01'].staging, cases['robot02'].staging)
        self.assertEqual(cases['robot01'].settings['fleet']['shared_start']['order'], ['robot02', 'robot01'])

    def test_parking_is_independent_of_goals_and_uses_map_registration(self):
        spec = dict(robot='bay01', vehicle={'model': 'mecanum'}, center_map=[0., -.75, 0.])
        self.settings['parked'] = [spec]
        write_json(self.course, self.settings)
        prepare(self.course, self.run_dir)
        case = verify_run(self.run_dir)
        box, travel = parking_boxes(case.settings)['bay01']
        center = case.map_from_world.compose(box[0])
        self.assertAlmostEqual(center.x, 0.)
        self.assertAlmostEqual(center.y, -.75)
        self.assertEqual(travel, 0.)
        spec['center_map'] = self.settings['goal_center_map']
        write_json(self.course, self.settings)
        with self.assertRaisesRegex(ValueError, 'blocked relative sweep'):
            prepare(self.course, self.work / 'bad')
    def test_two_real_socket_channels_with_stub_geometry(self):
        self.socket_run(False)

    def test_shared_socket_queue_and_replay(self):
        self.socket_run(True)

    def test_socket_turn_is_visible_only_to_peer_planner(self):
        self.socket_run(False, turning=True)

    def socket_run(self, shared, turning=False):
        with ExitStack() as stack:
            root = Path(stack.enter_context(tempfile.TemporaryDirectory(dir='/tmp')))
            channels, clients = {}, {}
            for name, lateral in (('left', 1.), ('right', -1.)):
                folder = root / name
                folder.mkdir()
                write_json(folder / 'case.json', {})
                case = SimpleNamespace(robot=name, settings={'fleet': {'wait_for': []}}, map_from_world=Pose(0, 0, 0))
                scene = SimpleNamespace(case=case, model=MODEL, start=Pose(0, lateral, 0), floor_z=0., preflight={})
                scene.current = scene.start
                scene.goal = Pose(3., lateral, 0.)
                if turning and name == 'left':
                    scene.goal = Pose(.02, lateral, -pi/2)
                if shared:
                    case.settings.update(map_from_world=[0, 0, 0], floor_z_m=0.)
                    case.settings['fleet'].update(parking_center_map=[MODEL.center_x, lateral, 0],
                        shared_start=dict(center_map=[MODEL.center_x, 0, 0], order=['right', 'left'],
                                          interval_s=5., min_distance_m=1., rule='any'))
                    scene.start = Pose(0, 0, 0)
                scene.pose = lambda vehicle=scene: vehicle.current
                scene.set_pose = lambda pose, vehicle=scene: setattr(vehicle, 'current', pose)
                scene.raw = lambda vehicle=scene: dict(xyz=[vehicle.current.x, vehicle.current.y, 0],
                    xyzw=[0, 0, sin(vehicle.current.yaw/2), cos(vehicle.current.yaw/2)])
                scene.chassis_hits = lambda pose, expansion=0.: []
                scene.set_casters = lambda angles, vehicle=scene: setattr(vehicle, 'caster_angles', angles)
                scene.set_wheels = lambda state, spins: (state.steers, spins)
                scene.scan = lambda pose: [[None]*SCAN_COUNT for _ in range(3)]
                channels[name] = Channel(stack, scene, folder, 'test')
                client = stack.enter_context(socket.socket(socket.AF_UNIX, socket.SOCK_STREAM))
                client.connect(str(folder / 'io.sock'))
                clients[name] = Wire(client)
            models = dict.fromkeys(channels, MODEL)
            queue = DepartureQueue(case.settings, models) if shared else None
            steps = [None, None, 'hello', 'reset']
            steps += ['heartbeat', 'phase'] + ['drive']*350 if shared else ['phase', 'drive']
            if turning:
                steps += ['drive']*7
            observed = set()
            for tick, kind in enumerate(steps):
                states = {}
                for name, channel in channels.items():
                    if kind:
                        action = 'heartbeat' if shared and name == 'left' and tick > 3 else kind
                        command = Twist(0., -.3) if turning and name == 'left' else Twist(.2, 0.)
                        clients[name].send(dict(kind=action, seq=tick-1, ack_ns=channel.control.stamp,
                                                case_sha256=channel.control.digest, phase='nav',
                                                source_ns=channel.control.stamp, twist=command.components()))
                    states[name] = channel.receive((tick+1)*16000000, time.monotonic())
                if not tick:
                    continue
                dispatch(channels, queue, states)
                check_sweeps({name: channel.propose(False) for name, channel in channels.items()})
                for channel in channels.values():
                    channel.commit()
                for name, channel in channels.items():
                    channel.publish(channels, False)
                    packets = clients[name].poll()
                    while channel.wire.tx:
                        channel.wire.flush()
                        packets.extend(clients[name].poll())
                    sample, = packets
                    validate_sample(sample, MODEL)
                    if shared:
                        if sample['reset']:
                            self.assertIn('scan_rings', sample)
                            self.assertEqual(sample['measured_vxyw'], [0, 0, 0])
                        continue
                    if kind == 'reset':
                        self.assertEqual(len(sample['fleet_view']), 2)
                        self.assertTrue(all(v is None for ring in sample['scene_rings'] for v in ring))
                        self.assertTrue(any(value is not None for value in sample['scan_rings'][1]))
                    if kind == 'drive':
                        if not turning:
                            self.assertGreater(sample['xyz'][0], 0.)
                        elif 'scan_rings' in sample:
                            observed.add(name)
                            self.assertEqual(len(sample['peer_turns']), int(name == 'right'))
                            self.assertEqual('alignment_world' in sample, name == 'left')
                            self.assertIn(['left', 'aligning'], [entry[:2] for entry in sample['fleet_view']])
            if turning:
                self.assertEqual(observed, set(channels))
            if shared:
                cases = {name: channel.scene.case.settings for name, channel in channels.items()}
                def replay():
                    streams = {name: StringIO((root/name/'raw_gt.jsonl').read_text()) for name in channels}
                    departures = []
                    verify_frames(streams, models, cases, departures)
                    return [entry['robot'] for entry in departures]
                self.assertEqual(replay(), ['right', 'left'])
                self.assertEqual(channels['right'].control.phase, 'nav')
                cases['left']['fleet']['parking_center_map'][1] += .1
                with self.assertRaisesRegex(ValueError, 'parking'):
                    replay()
                cases['left']['fleet']['parking_center_map'][1] = 1.
                for case in cases.values():
                    case['fleet']['shared_start'].update(interval_s=20., min_distance_m=3.)
                with self.assertRaisesRegex(ValueError, 'timing'):
                    replay()

    def test_prepare_from_common_map(self):
        data = read_json(ROOT / 'configs/fleet.example.json')
        data['course'] = self.course.name
        for index, lateral in enumerate((-.55, .55)):
            data['robots'][index]['start_center_map'] = [-.85, lateral, 0.]
            data['tasks'][index]['goal_center_map'] = [.85, lateral, 0.]
        config = self.work / 'fleet.json'
        write_json(config, data)
        waits = prepare_fleet(config, self.run_dir)
        self.assertEqual(waits['robot02'], [])
        cases = load_fleet(self.run_dir)
        self.assertEqual(cases['robot02'].settings['fleet']['clock_owner'], 'robot01')
        self.assertEqual(cases['robot02'].model.name, 'mecanum')
        for case in cases.values():
            params = nav_parameters(case)
            for key in ('local_costmap', 'global_costmap'):
                layer = params[key][key]['ros__parameters']['obstacle_layer']
                self.assertEqual(layer['scan']['topic'], f'/{case.robot}/scene_scan')
                vehicle = params[key][key]['ros__parameters']['vehicle_layer']
                self.assertEqual(vehicle['scan']['topic'], f'/{case.robot}/planning_scan')
            self.assertEqual(params['collision_monitor']['ros__parameters']['scan']['topic'], 'scan')
        self.assertEqual(cases['robot01'].assets['usd'], cases['robot02'].assets['usd'])
        (self.run_dir / 'robot01/manifest.json').write_text('{}')
        with self.assertRaises(ValueError):
            load_fleet(self.run_dir)
