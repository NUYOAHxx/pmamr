import ast
import json
import math
from pathlib import Path
import socket
import tempfile
import unittest
import xml.etree.ElementTree as ET

from evaluation.verify import evaluate, errors
from vehicle_core.course import DT, digest, load_case, load_grid, prepare, read_json, read_pgm, verify_run, write_json
from vehicle_core.drive import Actuation, checked_step, fine_command, measured_twist, motion_step
from vehicle_core.model import MODEL, MODELS, STOP, Pose, Twist, wrap
from vehicle_core.carter import navigation_model
from vehicle_core.clearance import capture
from vehicle_core.nav_config import NAV_TYPE, nav_parameters, parameter_yaml
from vehicle_core.protocol import NANO, Ownership, Wire


TESTS = Path(__file__).resolve().parent
ROOT = TESTS.parent
FIXTURES = TESTS / 'fixtures'


class Files(unittest.TestCase):
    def setUp(self):
        workspace = tempfile.TemporaryDirectory(dir=TESTS, prefix='t-')
        self.addCleanup(workspace.cleanup)
        self.work = Path(workspace.name)
        self.settings = read_json(FIXTURES / 'course.unit.json')
        self.settings['mode'] = 'production'
        for name in ('usd', 'map_yaml', 'map_pgm'):
            self.settings[name] = str(FIXTURES / self.settings[name])
        self.course = self.work / 'case.json'
        write_json(self.course, self.settings)
        self.run_dir = self.work / 'r'


class MapAndConfiguration(Files):
    def test_explicit_inputs_and_no_fixture_fallback(self):
        with self.assertRaisesRegex(ValueError, 'provide a local'):
            prepare(ROOT / 'configs/course.example.json', self.run_dir)
        with self.assertRaisesRegex(ValueError, 'mode=production'):
            load_case(FIXTURES / 'course.unit.json')
        self.assertFalse(self.run_dir.exists())

    def test_map_registration_and_coverage_are_required(self):
        self.settings['coverage']['overlap_probes'].pop()
        write_json(self.course, self.settings)
        with self.assertRaisesRegex(ValueError, 'blocked probe'):
            load_case(self.course)
        self.settings['registration_anchors'][2]['map_xy'] = [0, -1]
        write_json(self.course, self.settings)
        with self.assertRaisesRegex(ValueError, 'non-collinear'):
            load_case(self.course)

    def test_map_rows_are_reversed_and_unknown_is_blocking(self):
        grid = load_grid(FIXTURES / 'map.yaml', FIXTURES / 'map.pgm')
        self.assertEqual(grid.at(0, 0), -1)
        self.assertEqual(grid.at(0, grid.height - 1), 0)
        self.assertEqual(grid.at(grid.width - 1, 3), 100)
        self.assertFalse(grid.footprint_free(Pose(1.6, 0.1, math.pi)))
        self.assertTrue(grid.footprint_free(Pose(0.1, 0.1, math.pi / 3)))

    def test_p5_leading_whitespace_in_raster_is_preserved(self):
        path = self.work / 'raster.pgm'
        path.write_bytes(b'P5\n# fixture\n2 1\n255\n\x20\x00')
        self.assertEqual(read_pgm(path), (2, 1, bytes([32, 0])))

    def test_prepared_snapshot_and_tamper_check(self):
        prepare(self.course, self.run_dir)
        case = verify_run(self.run_dir)
        params = nav_parameters(case)
        self.assertEqual((self.run_dir / 'nav2.yaml').read_text(), parameter_yaml(params))
        with self.assertRaises(FileExistsError):
            prepare(self.course, self.run_dir)
        params['controller_server']['ros__parameters']['enable_stamped_cmd_vel'] = False
        write_json(self.run_dir / 'nav2.yaml', params)
        with self.assertRaisesRegex(ValueError, 'snapshot changed'):
            verify_run(self.run_dir)

    def test_namespaced_stamped_jazzy_interfaces_and_footprint(self):
        params = nav_parameters(load_case(self.course))
        self.assertEqual(NAV_TYPE, 'geometry_msgs/msg/TwistStamped')
        self.assertTrue(all(params[name]['ros__parameters']['enable_stamped_cmd_vel'] for name in (
            'controller_server', 'behavior_server', 'velocity_smoother', 'collision_monitor')))
        self.assertFalse({'amcl', 'slam_toolbox', 'map_server'} & params.keys())
        monitor = params['collision_monitor']['ros__parameters']
        self.assertEqual((monitor['cmd_vel_in_topic'], monitor['cmd_vel_out_topic']), ('cmd_vel_smoothed', 'cmd_vel'))
        for name in ('local_costmap', 'global_costmap'):
            costmap = params[name][name]['ros__parameters']
            self.assertEqual(costmap['robot_base_frame'], 'robot01/base_link')
            self.assertEqual(costmap['obstacle_layer']['scan']['topic'], '/robot01/scan')
            self.assertEqual(json.loads(costmap['footprint']), MODEL.footprint)
        self.assertEqual(costmap['static_layer']['map_topic'], '/map')
        self.assertEqual(params['controller_server']['ros__parameters']['odom_topic'], 'odom')
        self.assertEqual(params['bt_navigator']['ros__parameters']['navigators'], ['navigate_to_pose'])


class DifferentialDrive(unittest.TestCase):
    def test_dimensions_axle_offset_and_wheels(self):
        self.assertEqual((MODEL.length, MODEL.width, MODEL.height), (0.84, 0.51, 0.612))
        self.assertAlmostEqual(MODEL.footprint[2][0] - MODEL.footprint[0][0], MODEL.length)
        self.assertLessEqual(MODEL.track + MODEL.wheels[0].width, MODEL.width)
        base = Pose(2, 3, math.pi / 2)
        self.assertAlmostEqual(MODEL.center(base).y, 3 + MODEL.center_x)
        self.assertAlmostEqual(MODEL.base(MODEL.center(base)).x, base.x)
        left, right = MODEL.wheel_rates(Twist(0, 0.5))
        self.assertLess(left, 0)
        self.assertAlmostEqual(left, -right)

    def test_limits_and_differential_rejection(self):
        self.assertEqual(MODEL.twist([2, 0, 0, 0, 0, 2]), Twist(1.2, math.pi / 3))
        self.assertEqual(MODEL.twist([-2, 0, 0, 0, 0, 0]), Twist(-0.5, 0))
        self.assertEqual(MODEL.twist([-2, 0, 0, 0, 0, 0], fine=True), Twist(-0.05, 0))
        for values in ([0, 0.001, 0, 0, 0, 0], [0, 0, 0, 0, 0, float('nan')]):
            with self.assertRaises(ValueError):
                MODEL.twist(values)

    def test_elapsed_time_acceleration_and_arc(self):
        initial = Pose(0, 0, 0)
        pose, state, _ = motion_step(MODEL, initial, Actuation.stopped(MODEL), Twist(0.8, 0), 0.02)
        self.assertAlmostEqual(pose.x, 0.0001)
        self.assertAlmostEqual(state.twist.v, 0.01)
        pose, state, _ = motion_step(MODEL, pose, state, STOP, 0.01)
        self.assertAlmostEqual(pose.x, 0.000175)
        self.assertAlmostEqual(state.twist.v, 0.005)
        reverse = Twist(-0.5, 1)
        state = Actuation(reverse, MODEL.wheel_rates(reverse), (0., 0.), 'tracking')
        pose, _, _ = motion_step(MODEL, initial, state, reverse, 0.02)
        self.assertLess(pose.x, 0)
        self.assertLess(pose.y, 0)
        self.assertAlmostEqual(pose.yaw, 0.02)

    def test_sweep_hit_holds_original_pose_even_on_rotation(self):
        pose = Pose(1, -2, 0.7)
        queries = []

        def hits(start, expansion):
            queries.append((start, expansion))
            return ['/World/Edge']

        spin = Twist(0, 0.8)
        current = Actuation(spin, MODEL.wheel_rates(spin), (0., 0.), 'tracking')
        next_pose, state, blocked = checked_step(MODEL, pose, current, Twist(0, 1), DT, hits)
        self.assertEqual((next_pose, state.twist, blocked), (pose, STOP, ['/World/Edge']))
        self.assertEqual(queries[0][0], pose)
        self.assertGreater(queries[0][1], 0)

    def test_precision_converges_with_offset_yaw_and_reverse(self):
        goal = Pose(0.2, -0.3, 3.125)
        for dx, dy, yaw in ((0.1, 0.08, -3.0), (-0.12, 0.05, 1.0), (0.003, -0.002, 0.2), (0, 0, 0.0)):
            with self.subTest(dx=dx, dy=dy, yaw=yaw):
                pose, actual = Pose(goal.x + dx, goal.y + dy, yaw), Actuation.stopped(MODEL)
                for _ in range(60 * 35):
                    demand, complete = fine_command(MODEL, pose, goal, actual.twist)
                    if complete:
                        break
                    self.assertLessEqual(abs(demand.v), 0.05)
                    pose, actual, _ = motion_step(MODEL, pose, actual, demand, DT)
                self.assertTrue(complete)
                got, wanted = MODEL.center(pose), MODEL.center(goal)
                self.assertLessEqual(math.hypot(got.x - wanted.x, got.y - wanted.y), 0.003)
                self.assertLessEqual(abs(wrap(got.yaw - wanted.yaw)), math.pi / 60)


class PrecisionTarget(unittest.TestCase):
    def test_zero_target_with_periodic_command_updates(self):
        goal = Pose(0., 0., 0.)
        for model in (*MODELS.values(), navigation_model()):
            for period in (1, 3, 6):
                for start in ((.12, .08, 2.94), (.0004, 0., .004), (-.04, -.15, -2.7),
                              (.001, .001, .02), (0., 0., .004)):
                    with self.subTest(model=model.name, period=period, start=start):
                        pose, state = Pose(*start), Actuation.stopped(model)
                        for tick in range(int(39/DT)):
                            if tick % period == 0:
                                demand, done = fine_command(model, pose, goal, state.twist)
                                if done:
                                    break
                            pose, state, _ = motion_step(model, pose, state, demand, DT)
                        self.assertTrue(done)
                        self.assertEqual(state.twist, STOP)
                        center, target = model.center(pose), model.center(goal)
                        self.assertLess(math.hypot(center.x-target.x, center.y-target.y), .0001)
                        self.assertLessEqual(abs(math.degrees(wrap(center.yaw-target.yaw))), .01)

    def test_final_braking_requires_actual_center_yaw_and_stop(self):
        goal = Pose(0., 0., 0.)
        near = Pose(.002, 0., 0.)
        self.assertFalse(fine_command(MODEL, near, goal, STOP)[1])
        self.assertFalse(fine_command(MODEL, near, goal, Twist(.001), finishing=True)[1])
        self.assertFalse(fine_command(MODEL, near, goal, STOP, finishing=True)[1])
        self.assertEqual(fine_command(MODEL, goal, goal, STOP, finishing=True), (STOP, True))
        # Although the axle is at the target, this yaw moves the offset centre beyond 3 mm.
        self.assertFalse(fine_command(MODEL, Pose(0., 0., .04), goal, STOP, finishing=True)[1])
        rotated = MODEL.base(Pose(MODEL.center_x, MODEL.center_y, .06))
        self.assertFalse(fine_command(MODEL, rotated, goal, STOP, finishing=True)[1])


class CommandOwnership(unittest.TestCase):
    def setUp(self):
        self.control = Ownership('case')
        self.wall, self.stamp = 2.0, NANO
        self.advance(0)
        self.deliver('hello', case_sha256='case')
        self.assertTrue(self.deliver('reset'))
        self.deliver('phase', phase='nav')

    def advance(self, dt=0.02):
        self.wall += dt
        self.stamp += round(dt * NANO)
        self.control.check_clock(self.stamp, self.wall)

    def deliver(self, kind, **fields):
        return self.control.receive(dict(fields, kind=kind, seq=self.control.seq + 1, ack_ns=self.stamp), self.wall, STOP)

    def test_drive_then_phase_clears_owner_and_demand(self):
        self.advance()
        self.deliver('drive', phase='nav', source_ns=self.stamp, twist=Twist(0.8, 0).components())
        self.assertEqual(self.control.target(self.wall), Twist(0.8, 0))
        self.deliver('phase', phase='nav_stop')
        self.assertEqual(self.control.target(self.wall), STOP)
        self.deliver('phase', phase='fine')
        self.deliver('drive', phase='nav', source_ns=self.stamp, twist=Twist(0.8, 0).components())
        self.assertIn('illegal', self.control.fault)
        self.assertEqual(self.control.target(self.wall), STOP)

    def test_target_failure_locks_and_cannot_override_watchdog(self):
        self.deliver('target_failed',code='navigation_timeout')
        self.assertEqual(self.control.target_failure,'navigation_timeout')
        self.assertEqual(self.control.phase,'fault')
        self.assertFalse(self.deliver('reset'))
        self.assertEqual(self.control.target(self.wall),STOP)

    def test_expired_feedback_cannot_be_marked_as_a_target_failure(self):
        self.advance(1.)
        self.deliver('target_failed',code='navigation_timeout')
        self.assertIsNone(self.control.target_failure)
        self.assertEqual(self.control.phase,'fault')

    def test_expired_command_and_latch(self):
        self.deliver('drive', phase='nav', source_ns=self.stamp, twist=Twist(0.8, 0).components())
        for _ in range(26):
            self.advance()
            self.deliver('heartbeat')
        self.assertEqual(self.control.target(self.wall), STOP)
        self.assertIn('expired', self.control.fault)
        self.assertFalse(self.deliver('reset'))
        self.assertEqual(self.control.phase, 'fault')

    def test_clock_rollback_and_stall(self):
        self.control.check_clock(self.stamp - 1, self.wall)
        self.assertIn('backwards', self.control.fault)
        fresh = Ownership('case')
        fresh.check_clock(self.stamp, self.wall)
        fresh.check_clock(self.stamp, self.wall + 1)
        self.assertIn('stalled', fresh.fault)

    def test_no_fresh_feedback_ack_locks(self):
        for _ in range(39):
            self.advance()
        self.assertEqual(self.control.target(self.wall), STOP)
        self.assertIn('acknowledgement lost', self.control.fault)

    def test_source_before_phase_rejected(self):
        self.deliver('drive', phase='nav', source_ns=self.stamp - 1, twist=Twist(0.1, 0).components())
        self.assertIn('replayed', self.control.fault)

    def test_socket_buffers_partial_json(self):
        peer, consumer = socket.socketpair()
        with peer, consumer:
            wire = Wire(consumer)
            peer.sendall(b'{"seq":')
            self.assertEqual(wire.poll(), [])
            peer.sendall(b'1}\n{"seq":2}\n')
            self.assertEqual(wire.poll(), [{'seq': 1}, {'seq': 2}])
            peer.shutdown(socket.SHUT_WR)
            self.assertEqual(wire.poll(), [])
            self.assertTrue(wire.closed)


class OfflineAcceptance(Files):
    def write_observations(self, error_m=0.0, model_name='differential', bay=False, adaptive=False, patrol=False, correct_after_nav=False):
        offset = {} if model_name == 'differential' else {'center_x': 0.07, 'center_y': -0.04}
        self.settings['vehicle'] = {'model': model_name, 'overrides': offset}
        self.settings['start_center_map'] = [0.2, 0.2, 0.0]
        if patrol:
            visits = [dict(goal_center_map=goal, comparison=dict(variant=self.settings['robot'],repeat=1,
                       target=dict(id=label,goal_center_map=goal))) for label,goal in
                      [('A',self.settings['goal_center_map']), ('B',[-.25,.20,-3.141])]]
            self.settings.update(fleet=dict(patrol=visits),comparison=visits[0]['comparison'])
        if bay:
            self.settings.update(map_from_world=[0,0,0],goal_center_map=[.885,.2,0.])
            self.settings['coverage']['machine_roots'] = ['/World/Wall']
            self.settings['comparison'] = dict(entry_distance_m=.3,adaptive_entry=adaptive,target=dict(id='P1',
                machine_root='/World/Wall',side='front',gap_mm=100,station_map=[1.405,.2,0.]))
        write_json(self.course, self.settings)
        prepare(self.course, self.run_dir)
        case = verify_run(self.run_dir)
        manifest = read_json(self.run_dir / 'manifest.json')
        case_hash = manifest['case_sha256']
        world_from_map = case.map_from_world.inverse()
        model = case.model
        pose = model.base(case.start)
        end = model.base(Pose(case.goal.x + error_m, case.goal.y, case.goal.yaw - math.tau))
        if bay:
            end = model.base(case.nav_goal)
        state = Actuation.stopped(model)
        spins = [0.] * len(model.wheels)
        samples, events = [], []
        step_ns = 16_666_667
        dt = step_ns / NANO

        def sample(phase, demand=STOP, reset=False):
            nonlocal pose, state, spins
            sequence = len(samples) + 1
            timestamp = NANO + (sequence - 1) * step_ns
            before, old = pose, state
            pose, state, _ = motion_step(model, pose, state, demand, dt)
            rates = state.rates if model.steering else [(a + b) / 2 for a, b in zip(old.rates, state.rates, strict=True)]
            spins = [pos + dt * rate for pos, rate in zip(spins, rates, strict=True)]
            point = world_from_map.compose(pose)
            phase_stamp = samples[-1]['phase_stamp_ns'] if samples and samples[-1]['phase'] == phase else timestamp
            samples.append({'seq': sequence, 'stamp_ns': timestamp, 'phase_stamp_ns': phase_stamp, 'kind': 'sample',
                            'xyz': [point.x, point.y, 0.0], 'xyzw': [0., 0., math.sin(point.yaw / 2), math.cos(point.yaw / 2)],
                            'phase': phase, 'reset': reset, 'model': model.name, 'actuation': state.mode,
                            'drive_vxyw': state.twist.vector, 'measured_vxyw': measured_twist(before, pose, dt).vector,
                            'demand_vxyw': demand.vector, 'wheel_position_rad': spins, 'wheel_rad_s': state.rates,
                            'steer_rad': state.steers, 'steer_rad_s': [(b - a) / dt for a, b in zip(old.steers, state.steers, strict=True)],
                            'collision_count': 0, 'coverage_ok': True, 'fault': None,
                            'source_ns': timestamp if phase in ('fine','nav','insert','exit','turn','depart') else None, 'current_hits': [], 'sweep_hits': []})
            if 'entry_options' in case.settings.get('comparison',{}):
                samples[-1]['gate_index'] = 0
            return sequence

        def move(phase, target):
            sample(phase)
            event(phase)
            for _ in range(1900):
                demand, complete = fine_command(model, pose, target, state.twist)
                if complete:
                    return
                sample(phase, demand)
            self.fail(f'{model.name} synthetic {phase} did not converge')

        def event(name):
            events.append({'seq': samples[-1]['seq'], 'stamp_ns': samples[-1]['stamp_ns'], 'kind': name})

        sample('idle')
        event('ros_preflight')
        event('goals_cleared')
        reset_seq = sample('ready', reset=True)
        event('reset_confirmed')
        event('goal_sent')
        move('nav', Pose(end.x - 0.08, end.y, end.yaw) if bay or correct_after_nav else end)
        sample('nav_stop')
        event('nav_stop')
        event('nav_stopped')
        move('fine', end)
        def traverse(phase,target):
            from vehicle_core.slot import straight, rotate
            for _ in range(1800):
                demand = (rotate(model,pose,model.base(target),case.turn) if phase=='turn' else
                          straight(model,model.center(pose),target,phase,
                                   0. if phase=='depart' else case.entry_slope))
                sample(phase,demand)
                if demand==STOP and state.twist==STOP:
                    return
            self.fail('bay did not converge')
        if bay:
            sample('insert')
            event('insert')
            traverse('insert',case.goal)
        sample('settle')
        event('settle')
        settle_ns = samples[-1]['stamp_ns']
        for _ in range(30):
            stop_seq = sample('settle')
        sample('exit' if bay else 'done')
        event('exit' if bay else 'done')
        arrival = capture(case.settings, model, samples[-1], {'/World/Wall': ['/World/Wall']},
                          lambda xyz, half, yaw: ['/World/Wall'] if bay and xyz[0]+half[0]>=1.405 else [])
        write_json(self.run_dir / 'arrival.json', arrival)
        samples[-1]['arrival_sha256'] = digest(self.run_dir / 'arrival.json')
        if bay:
            traverse('exit',case.nav_goal)
            if case.turn:
                from vehicle_core.slot import departure
                for phase,target in zip(('turn','depart'),departure(model,case.nav_goal,case.turn), strict=True):
                    sample(phase)
                    event(phase)
                    traverse(phase,target)
            sample('done')
            event('done')
        if patrol:
            (self.run_dir/'arrival.json').rename(self.run_dir/'arrival-000.json')
            proofs = [dict(index=0, target='A', goal_uuid='a', nav_status=4, nav_error_code=0,
                           settled_seq=stop_seq,settle_phase_ns=settle_ns)]
            boundary = len(samples)
            sample('ready')
            event('ready')
            cleared = samples[-1]['stamp_ns']
            sample('ready')
            scanned = samples[-1]['stamp_ns']
            event('goal_sent')
            end = model.base(Pose(*visits[1]['goal_center_map']))
            move('nav', end)
            sample('nav_stop')
            event('nav_stop')
            event('nav_stopped')
            move('fine',end)
            sample('settle')
            event('settle')
            second = samples[-1]['stamp_ns']
            for _ in range(30):
                stopped = sample('settle')
            sample('done')
            event('done')
            for i,row in enumerate(samples):
                row.update(visit=int(i>=boundary),visit_count=2,dispatched=row['phase']!='idle')
            proof = capture(case.settings,model,samples[-1],{'/World/Wall':['/World/Wall']},lambda *args:[])
            write_json(self.run_dir/'arrival-001.json',proof)
            samples[-1]['arrival_sha256'] = digest(self.run_dir/'arrival-001.json')
            proofs.append(dict(index=1,target='B',goal_uuid='b',nav_status=4,nav_error_code=0,
                               settled_seq=stopped,settle_phase_ns=second,
                               costmaps_cleared_ns=cleared,post_clear_scan_ns=scanned))
        (self.run_dir / 'raw_gt.jsonl').write_text(''.join(json.dumps(row) + '\n' for row in samples))
        write_json(self.run_dir / 'isaac_result.json', {'status': 'done', 'collision_count': 0, 'last_seq': len(samples),
                                                       'case_sha256': case_hash})
        write_json(self.run_dir / 'ros_trial.json', {'status': 'finished', 'events': events, 'nav_status': 4,
                                                     'nav_error_code': 0, 'reset_seq': reset_seq, 'settled_seq': stop_seq,
                                                     'settle_phase_ns': settle_ns, 'case_sha256': case_hash,
                                                     'map_data_sha256': manifest['map_data_sha256']})
        probes = [{'probe': name, 'hits': hits} for name, hits in (
            ('overlap', []), ('overlap', ['/World/Wall']), ('start', []), ('goal', []),
            ('floor_start', ['/World/Floor']), ('floor_goal', ['/World/Floor']))]
        if patrol:
            trial_path = self.run_dir/'ros_trial.json'
            write_json(trial_path,dict(read_json(trial_path),visits=proofs))
            probes.extend([dict(probe='visit1',hits=[]),dict(probe='floor_visit1',hits=['/World/Floor'])])
        if case.turn:
            for i,_ in enumerate(case.settings['comparison']['entry_options']):
                for label in ('gate','pivot','departure'):
                    name = label+str(i or '')
                    probes.extend([dict(probe=name,hits=[]),dict(probe='floor_'+name,hits=['/World/Floor'])])
        probes.append({'probe': 'ray', 'distance_m': 1.75, 'hit': '/World/Wall'})
        anchors = []
        for anchor in case.settings['registration_anchors']:
            world = world_from_map.compose(Pose(*anchor['map_xy'], 0.0))
            anchors.append({'prim': anchor['prim'], 'world_xyz': [world.x, world.y, 0.0]})
        write_json(self.run_dir / 'isaac_preflight.json', {
            'coverage_ok': True, 'query_backend': 'omni.physx', 'physics_scene': case.settings['physics_scene_prim'],
            'floor_clearance_m': case.settings['floor_clearance_m'],
            'case_sha256': case_hash, 'dependencies_sha256': {str(case.assets['usd']): manifest['inputs_sha256']['usd']},
            'colliders': {'floors': ['/World/Floor'], 'floor_tops_m': {'/World/Floor': case.settings['floor_z_m']},
                          'obstacles': {'/World/Wall': ['/World/Wall']}},
            'probes': probes, 'anchors': anchors})

    def test_patrol_evidence_and_no_reset_between_targets(self):
        self.write_observations(patrol=True)
        result = evaluate(self.run_dir)
        self.assertEqual(result['status'],'passed',result)
        self.assertEqual([row['target'] for row in result['visits']],['A','B'])
        self.assertLess(result['visits'][0]['stop_ns'],result['visits'][1]['stop_ns'])
        first = self.run_dir/'arrival-000.json'
        write_json(first,{})
        self.assertEqual(evaluate(self.run_dir)['status'],'invalid')

    def test_adaptive_exit_requires_completed_turn_and_departure(self):
        self.write_observations(bay=True,adaptive=True)
        result = evaluate(self.run_dir)
        self.assertEqual(result['status'],'passed',result)
        self.assertTrue(result['bay']['turn_passed'] and result['bay']['depart_passed'])
        pre = self.run_dir/'isaac_preflight.json'
        proof = read_json(pre)
        write_json(pre,dict(proof,probes=[p for p in proof['probes'] if p['probe']!='floor_gate1']))
        self.assertEqual(evaluate(self.run_dir)['status'],'invalid')
        write_json(pre,proof)
        raw = self.run_dir/'raw_gt.jsonl'
        rows = [json.loads(line) for line in raw.read_text().splitlines()]
        next(r for r in rows if r['phase']=='turn')['demand_vxyw'][0] = .02
        raw.write_text(''.join(json.dumps(r)+'\n' for r in rows))
        self.assertEqual(evaluate(self.run_dir)['status'],'invalid')

    def test_bay_stop_and_exit_verified_independently(self):
        self.write_observations(bay=True)
        result = evaluate(self.run_dir)
        self.assertEqual(result['status'],'passed',result)
        self.assertTrue(result['bay']['dock_passed'] and result['bay']['exit_passed'])
        self.assertAlmostEqual(result['final_center_map'][0],.885,places=3)
        self.assertLess(result['bay']['exit_error_mm'],.1)
        raw = self.run_dir/'raw_gt.jsonl'
        rows = [json.loads(line) for line in raw.read_text().splitlines()]
        self.assertAlmostEqual(rows[-1]['xyz'][0]+MODEL.center_x,.585,places=3)
        next(r for r in rows if r['phase']=='exit')['demand_vxyw'][0] = .02
        raw.write_text(''.join(json.dumps(r)+'\n' for r in rows))
        self.assertEqual(evaluate(self.run_dir)['status'],'invalid')

    def test_floor_height_evidence_and_batch_metrics(self):
        from vehicle_core.batch import metrics
        self.write_observations()
        data = metrics(self.run_dir, read_json(self.run_dir/'case.json'))
        self.assertGreater(data['path_m'], 0.)
        self.assertGreater(data['sim_s'], 0.)
        path = self.run_dir/'isaac_preflight.json'
        proof = read_json(path)
        for delta, status in ((.01, 'passed'), (.011, 'invalid')):
            proof['colliders']['floor_tops_m']['/World/Floor'] = self.settings['floor_z_m'] + delta
            write_json(path, proof)
            self.assertEqual(evaluate(self.run_dir)['status'], status)

    def test_point_goal_cannot_be_rescued_by_post_action_correction(self):
        self.write_observations(correct_after_nav=True)
        result = evaluate(self.run_dir)
        self.assertEqual(result['status'], 'invalid', result)
        self.assertIn('unexpected correction', result['reason'])

    def test_recomputes_world_registration_center_and_shortest_yaw(self):
        self.write_observations(0.001)
        result = evaluate(self.run_dir)
        self.assertEqual(result['status'], 'failed', result)
        self.assertEqual(result['position_limit_m'], 1e-5)
        self.assertAlmostEqual(result['yaw_limit_deg'], .01)
        self.assertGreater(result['position_error_m'], result['position_limit_m'])
        self.assertLess(result['position_error_m'], 0.003)
        self.assertAlmostEqual(result['position_error_mm'], 1000 * result['position_error_m'])
        self.assertLess(result['shortest_yaw_error_deg'], 0.5)
        self.assertAlmostEqual(errors((0, 0, math.pi), (0, 0, -math.pi))[1], 0)

    def test_each_added_vehicle_recomputes_raw_gt_with_configured_offsets(self):
        for index, name in enumerate(('mecanum', 'orthogonal_omni', 'dual_steer')):
            with self.subTest(vehicle=name):
                self.run_dir = self.work / str(index)
                # Synthetic navigation here deliberately translates sideways.
                self.settings['nav_tuning'] = {'travel_mode': 1}
                self.write_observations(model_name=name)
                result = evaluate(self.run_dir)
                self.assertEqual(result['status'], 'passed', result)
                self.assertEqual(result['vehicle'], name)
                self.assertLessEqual(result['position_error_m'], 1e-5)

    def test_no_strafe_policy_rejects_synthetic_sideways_navigation(self):
        self.settings['nav_tuning'] = {'travel_mode': 2}
        self.write_observations(model_name='mecanum')
        result = evaluate(self.run_dir)
        self.assertEqual(result['status'], 'invalid')
        self.assertIn('lateral motion outside', result['reason'])

    def test_swerve_evidence_rejects_lateral_motion_while_aligning(self):
        self.settings['nav_tuning'] = {'travel_mode': 1}
        self.write_observations(model_name='dual_steer')
        path = self.run_dir / 'raw_gt.jsonl'
        samples = [json.loads(line) for line in path.read_text().splitlines()]
        aligning = next(row for row in samples if row['actuation'] == 'aligning')
        aligning['drive_vxyw'][1] = .02
        path.write_text(''.join(json.dumps(row) + '\n' for row in samples))
        result = evaluate(self.run_dir)
        self.assertEqual(result['status'], 'invalid', result)
        self.assertIn('without executable wheel alignment', result['reason'])

    def test_action_success_is_insufficient_for_accuracy(self):
        self.write_observations(0.004)
        result = evaluate(self.run_dir)
        self.assertEqual(result['status'], 'failed', result)
        self.assertGreater(result['position_error_m'], 0.003)

    def test_acceptance_replay_compares_saved_verdict_and_raw_evidence(self):
        from evaluation.acceptance import replay
        self.write_observations()
        saved=evaluate(self.run_dir)
        path=self.run_dir/'evaluation.json'
        write_json(path,saved)
        self.assertEqual(replay(self.run_dir)['status'],'passed')
        write_json(path,dict(saved,position_error_mm=999))
        with self.assertRaisesRegex(ValueError,'不一致'):
            replay(self.run_dir)
        write_json(path,saved)
        (self.run_dir/'raw_gt.jsonl').write_text('')
        with self.assertRaises(ValueError):
            replay(self.run_dir)

    def test_missing_or_edited_arrival_is_invalid(self):
        self.write_observations()
        path = self.run_dir / 'arrival.json'
        self.assertIsNone(evaluate(self.run_dir)['arrival']['faces']['front']['gap_mm'])
        write_json(path, {})
        self.assertEqual(evaluate(self.run_dir)['status'], 'invalid')
        path.unlink()
        self.assertEqual(evaluate(self.run_dir)['status'], 'invalid')

    def test_missing_coverage_is_invalid(self):
        self.write_observations()
        (self.run_dir / 'isaac_preflight.json').unlink()
        self.assertEqual(evaluate(self.run_dir)['status'], 'invalid')

    def test_unwitnessed_collider_is_invalid(self):
        self.write_observations()
        path = self.run_dir / 'isaac_preflight.json'
        preflight = read_json(path)
        preflight['colliders']['obstacles']['/World/Wall'].append('/World/Wall/UnseenCollider')
        write_json(path, preflight)
        self.assertEqual(evaluate(self.run_dir)['status'], 'invalid')

    def test_raw_teleport_is_invalid(self):
        self.write_observations()
        path = self.run_dir / 'raw_gt.jsonl'
        samples = [json.loads(line) for line in path.read_text().splitlines()]
        samples[3]['xyz'][0] += 0.10
        path.write_text(''.join(json.dumps(row) + '\n' for row in samples))
        self.assertIn('pose jump', evaluate(self.run_dir)['reason'])

    def test_collision_lock_is_failed(self):
        self.write_observations()
        path = self.run_dir / 'isaac_result.json'
        status = read_json(path)
        write_json(path, dict(status, status='failed', collision_count=1, fault='blocked movement'))
        self.assertEqual(evaluate(self.run_dir)['collision_count'], 1)
        self.assertEqual(evaluate(self.run_dir)['status'], 'failed')

    def test_a_gap_invalidates_the_raw_window(self):
        self.write_observations()
        path = self.run_dir / 'raw_gt.jsonl'
        lines = path.read_text().splitlines()
        del lines[-3]
        path.write_text('\n'.join(lines) + '\n')
        self.assertEqual(evaluate(self.run_dir)['status'], 'invalid')


class StaticSources(unittest.TestCase):
    def test_all_python_sources_compile(self):
        # 跳过 colcon 生成目录：build/install 里的符号链接指向容器内绝对路径，
        # 在宿主机上是悬空的（read_text 抛 FileNotFoundError，与源码无关）
        for path in ROOT.rglob('*.py'):
            relative = str(path.relative_to(ROOT))
            if relative.startswith(('ros2_ws/build', 'ros2_ws/install', 'ros2_ws/log')):
                continue
            with self.subTest(path=path.relative_to(ROOT)):
                compile(path.read_text(), str(path), 'exec')

    def test_launch_is_shared_map_plus_public_navigation_and_one_trial(self):
        package = ROOT / 'ros2_ws/src/mrp_bringup'
        dependencies = {node.text for node in ET.parse(package / 'package.xml').findall('exec_depend')}
        tree = ast.parse((package / 'launch/single_course.launch.py').read_text())
        literals = {node.value for node in ast.walk(tree) if isinstance(node, ast.Constant) and isinstance(node.value, str)}
        self.assertTrue({'navigation_launch.py', '/map', 'nav2_map_server', 'nav2_lifecycle_manager', 'single_trial',
                         '/tf', 'tf', '/tf_static', 'tf_static'}.issubset(literals))
        self.assertTrue({'nav2_bringup', 'nav2_map_server', 'nav2_msgs', 'tf2_ros'}.issubset(dependencies))
        self.assertFalse({'bringup_launch.py', 'localization_launch.py', 'slam_launch.py', 'carter_navigation'} & literals)
        self.assertNotIn('carter_navigation', dependencies)
        self.assertTrue((package / 'resource/mrp_bringup').is_file())


if __name__ == '__main__':
    unittest.main()
