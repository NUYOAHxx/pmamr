"""CPU-only tour tests. Synthetic navigation, real freezing, precision steps and fleet verifier."""
from copy import deepcopy
from dataclasses import replace
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock

from studio import fleet_tour as ft
from studio.projects import Projects, SITE
from tools.planar_field import MOTION_FIELDS, precision_steps
from tools.planar_project import ProjectField
from tools.planar_routes import RouteCoordinator
from vehicle_core.drive import Actuation
from vehicle_core.model import Pose, load_model
from vehicle_core.nav_config import nav_parameters, parameter_groups
from vehicle_core.supply import A, B


# Two adjacent vertices from the refused site route. Rounding or simplifying
# this short edge changes the corridor's separating-axis test.
DETOUR = [[7.12, 7.15], [8.180407933226343, 6.904103287743078],
          [8.1920442859388, 6.899536332108619], [10.12, 7.15]]


def sample(t, base, speed=0.):
    return [t, *base, speed, 0., *([0.]*12)]


def synthetic_member(project, m):
    """A trapezoidal straight run, stopping 4 µm off nominal so a reset is detectable."""
    name = m['robot']
    ns = 'test_'+name
    model = load_model(m['vehicle'])
    field = ProjectField(project | m, model)
    params = nav_parameters(SimpleNamespace(model=model, settings=m['settings'], project=project,
                                           frame=lambda k: ns+'/'+k))
    observed = {node+'.'+k: v for node, values in parameter_groups(params).items()
                if node not in ('bt_navigator', 'behavior_server', 'smoother_server') for k, v in values.items()}
    audit = dict(status='matched', checked=len(observed), generated_keys=list(observed), observed=observed)
    start = m['base']
    cols = 'seconds x y yaw v w nav_v nav_w smooth_v smooth_w nav_age_s smooth_age_s output_age_s vy output_v output_w center_error_m output_vy'
    trace = dict(robot=name, namespace=ns, scene='project', model=model.name, execution='parked',
                 **m['settings']['navigation'], navigation_identity=m['navigation_identity'], navigation_readback=audit,
                 motion={k: getattr(model, k) for k in MOTION_FIELDS}, static_clearance_m=field.margin,
                 checker=params['controller_server']['ros__parameters']['goal_checker'], low_rtf=False,
                 tuning=m['settings']['nav_tuning'], project_key=ft.project_key(project), station=False, entry=None,
                 disturbance=None, start_base=start, start_steers=m['start_steers'], final_steers=m['start_steers'],
                 destination=m['target'], reservation=project['reservations'][name], plan=[], traffic=[], routes=[],
                 columns=cols.split(), peer_beams=1, peer_brakes=0, navigation_passed=False, failures=[],
                 navigation_guard=dict(version=2, checks=200, limited=0, brakes=0), fleet_precision_samples=[])
    if not m['visit']:
        return trace
    goal = list(field.goal)
    end = [goal[0]-4e-6, *goal[1:]]
    # Integral of the speed profile over the common 100 ms ticks.
    shape = [0.]*3 + [min(1., i/10, (100-i)/10) for i in range(101)] + [0.]*7
    scale = (end[0]-start[0])/(sum(shape)*.1)
    samples, x, old = [], start[0], 0.
    for i, v in enumerate(shape, 1):
        speed = v*scale
        x += .1*(speed if model.steering else (speed+old)/2)
        samples.append(sample(i/10, [x, *start[1:]], speed))
        old = speed
    end = samples[-1][1:4]
    stopped = Actuation.stopped(model)
    if model.steering:
        stopped = replace(stopped, steers=(.21, -.12))
    steps = precision_steps(field, model, Pose(*end), initial=stopped)
    frames = trace['fleet_precision_samples']
    try:
        while True:
            pose, state, _, _ = next(steps)
            frames.append(sample(samples[-1][0]+(len(frames)+1)/60, ft._xyz(pose)))
    except StopIteration as done:
        fine = done.value
    plan = [start[:2], goal[:2]]
    release = frames[-1][0]+.001
    trace.update(execution='planner_controller', navigation_passed=True, samples=samples, goal=goal,
                 navigation_outcome=dict(center_error_m=4e-6, yaw_error_rad=0.),
                 final_error_m=4e-6, yaw_error_rad=0., hold_s=.5, elapsed_s=10.5, settle_s=.1,
                 at_success=dict(x=end[0], y=end[1], yaw=end[2]), arrival_contract='independent-v1',
                 commands=dict(cmd_vel=1, cmd_vel_nav=1, cmd_vel_smoothed=1), precision=fine,
                 final_steers=fine['final_steers'], plan=plan, nav2_action_succeeded=True,
                 traffic=[dict(event='start', seconds=.25), dict(event='arrived', seconds=release)],
                 routes=[dict(kind='goal', requested_s=.2, granted_s=.25, released_s=release,
                              blockers=[], points=2, path=plan)])
    return trace


def simulated_worker(folder, project, domain):
    members = [synthetic_member(project, m) for m in project['members']]
    ticks = ft.fleet_samples(next(t for t in members if t['navigation_passed']))
    for t in members:
        if t['execution'] == 'parked':
            t['samples'] = [sample(s[0], t['start_base']) for s in ticks]
    ft._write(folder/'fleet.json', dict(project_key=ft.project_key(project), clock_topic='/test/clock',
              vehicle_margin_m=project['settings']['clearance_m']['vehicle'], members=members, failures=[]))
    (folder/'exit.txt').write_text('0')


def interlocked_worker(folder, project, domain):
    if project['fleet_tour'].get('supply_stage') != 'resume':
        return simulated_worker(folder, project, domain)
    book = RouteCoordinator(project)
    book.initial.discard(B)
    book.request(A, 'goal', DETOUR, .02)
    try:
        book.grant(A, {}, .04)
    except ValueError as exc:
        reason = str(exc)
    else:
        raise AssertionError('Expected the original standby spot to block A')
    members = [synthetic_member(project, m | dict(visit=None)) for m in project['members']]
    for t in members:
        t['samples'] = [sample(i/10, t['start_base']) for i in range(1, 8)]
    members[0].update(execution='planner_controller', failures=[reason], goal=[10.12, 7.15, 0.],
                      plan=DETOUR, routes=book.records[A], denied_s=.04, tracking_requested=False,
                      commands=dict(cmd_vel=0, cmd_vel_nav=0, cmd_vel_smoothed=0))
    ft._write(folder/'fleet.json', dict(project_key=ft.project_key(project), clock_topic='/test/clock',
              vehicle_margin_m=project['settings']['clearance_m']['vehicle'], members=members,
              failures=[f'{A}: {reason}']))
    (folder/'exit.txt').write_text('1')


class FleetTour(TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        home = Path(temp.name)
        self.root = home/'evidence'
        self.store = Projects(home, home/'runs', [SITE])

    def tour(self, scenario='patrol'):
        return ft.Tour(self.store, ft.example(self.store, scenario))

    def events(self):
        return [json.loads(line) for line in (self.root/'events.jsonl').read_text().splitlines()]

    def test_three_and_four_run_every_named_stop_and_replay(self):
        for n in (3, 4):
            with self.subTest(robots=n):
                self.root = self.root.parent/f'patrol{n}'
                tour = self.tour(f'patrol{n}')
                self.assertEqual(tour.gaps['static'], .1)
                self.assertEqual(len(ft.preview(tour)), 3)
                result = ft.run_tour(tour, self.root, 79, worker=simulated_worker)
                self.assertEqual(result, ft.verify_tour(self.store, self.root))
                self.assertEqual([e['leg'] for e in self.events() if e['kind']=='handoff'], [2, 3])
                verified = [e for e in self.events() if e['kind']=='verified']
                self.assertEqual(len(verified), 3)
                for i, event in enumerate(verified, 1):
                    cars = event['vehicles']
                    self.assertEqual([v['visit']['id'] for v in cars], [k+str(i) for k in 'ABCD'[:n]])
                    for v in cars:
                        self.assertLessEqual(v['precision']['center_error_m'], .00001)
                        self.assertLessEqual(abs(v['precision']['yaw_error_rad']), ft.math.radians(.01))
                        self.assertGreaterEqual(v['precision']['hold_s'], .5)
                        self.assertEqual(v['routes'][-1]['released_s'], v['traffic'][-1]['seconds'])

    def test_site_and_static_clearance_are_mandatory(self):
        from unittest.mock import patch
        draft = ft.example(self.store, 'patrol3')
        for margin in (.099, .101):
            with self.assertRaisesRegex(ValueError, '100 mm'):
                ft.Tour(self.store, draft.model_copy(update=dict(static_clearance_m=margin)))
        path, raw = self.store.source(draft.source)
        with patch.object(self.store, 'source', return_value=(path, raw | dict(map_pgm='unrelated.pgm'))):
            with self.assertRaisesRegex(ValueError, 'fab_map_true'):
                ft.Tour(self.store, draft)

    def test_adapter_and_ui_observer_are_detached_from_live_evidence(self):
        requests, observed = [], []
        def respond(request):
            requests.append(deepcopy(request))
            action = ft.supply.SimulatedReceipts(alternate=True)(request)
            if request['previous']:
                request['previous'].clear()
            request['source'] = 'operator'
            return action
        def observer(event):
            self.assertEqual(self.events()[-1], event)
            observed.append(deepcopy(event))
            event.clear()
        result = ft.run_tour(self.tour('supply'), self.root, 79, worker=simulated_worker,
                             receipt_adapter=respond, on_event=observer)
        self.assertEqual(self.events(), observed)
        self.assertEqual([r['completed'] for r in requests], [0, 1, 2, 2, 3, 3, 3])
        self.assertEqual([r['action'] for r in requests], [k for k, _, _ in ft.supply.STEPS[:-1]])
        self.assertEqual(requests[-1]['choices'], ['reserve', 'alternate'])
        self.assertEqual(requests[-1]['standby'], 'spare')
        self.assertIsNone(requests[0]['previous'])
        for r in requests[1:]:
            self.assertEqual(r['previous']['leg'], r['completed'])
            self.assertEqual(r['previous']['trace_sha256'],
                             ft.digest(self.root/f"leg{r['completed']:04d}"/'fleet.json'))
        self.assertEqual(result['supply'][-2]['action'], 'alternate')
        self.assertEqual([r['source'] for r in result['supply']], ['simulated']*7+['measured'])
        self.assertEqual(ft.verify_tour(self.store, self.root), result)
        self.assertEqual(len(requests), 7)

    def test_adapter_rejects_forged_clearance_and_stops_on_absent_signal(self):
        tour = self.tour('supply')
        for i, bad in enumerate((None, 'clear', 'pickup', dict(action='request', source='operator'))):
            def reject(request):
                request['choices'].append(bad)
                return bad
            root = self.root.parent/f'bad{i}'
            worker = Mock()
            with self.assertRaisesRegex(ValueError, '模拟回执'):
                ft.run_tour(tour, root, 79, worker=worker, receipt_adapter=reject)
            worker.assert_not_called()
            self.assertEqual(len(ft.read_json(root/'summary.json')['not_executed']), 5)
        def disconnect(request):
            if request['action']=='pickup':
                raise TimeoutError('模拟适配器断开')
            return request['action']
        with self.assertRaisesRegex(TimeoutError, '适配器断开'):
            ft.run_tour(tour, self.root, 79, worker=simulated_worker, receipt_adapter=disconnect)
        summary = ft.read_json(self.root/'summary.json')
        self.assertEqual(summary['receipt_source'], 'simulated')
        self.assertEqual(summary['verified'], [1])
        self.assertEqual([e['leg'] for e in summary['not_executed']], [2, 3, 4, 5])
        self.assertFalse((self.root/'leg0002').exists())
        with self.assertRaises(ValueError):
            ft.supply.receipt_request(7, 4)
        with self.assertRaises(ValueError):
            ft.supply.receipt_request(2, 1)
        with self.assertRaises(ValueError):
            ft.run_tour(self.tour(), self.root.parent/'wrong', 79, receipt_adapter=ft.supply.SimulatedReceipts())

    def test_actual_stops_steering_and_roster_are_handed_over(self):
        tour = self.tour()
        result = ft.run_tour(tour, self.root, 61, worker=simulated_worker)
        self.assertEqual(ft.verify_tour(self.store, self.root), result)
        self.assertEqual(len([e for e in self.events() if e['kind'] == 'handoff']), 2)
        for index in (1, 2):
            last = ft.read_json(self.root/f'leg{index:04d}'/'fleet.json')
            following = ft.read_json(self.root/f'leg{index+1:04d}'/'project.json')
            for m, t in zip(following['members'], last['members'], strict=True):
                self.assertEqual(m['robot'], t['robot'])
                self.assertNotEqual(m['start'], t['destination'])
                self.assertEqual(m['base'], t['precision']['final_base'])
                self.assertEqual(m['start_steers'], t['precision']['final_steers'])
            self.assertEqual(following['members'][1]['start_steers'], [.21, -.12])
        with self.assertRaises(FileExistsError):
            ft.run_tour(tour, self.root, 61, worker=simulated_worker)

    def test_injected_legacy_receipts_are_simulated_and_clearance_is_measured(self):
        tour = self.tour('supply')
        for alternate in (False, True):
            with self.subTest(alternate=alternate):
                self.root = self.root.parent/str(alternate)
                def confirm(key, _):
                    return 'alternate' if alternate and key == 'reserve' else key
                result = ft.run_tour(tour, self.root, 61, worker=simulated_worker, operator=confirm)
                self.assertEqual(result['receipt_source'], 'simulated')
                self.assertEqual(result, ft.verify_tour(self.store, self.root))
                self.assertEqual([e['action'] for e in result['supply']], ['request', 'pickup', 'ready', 'admit',
                    'deliver', 'receive', 'alternate' if alternate else 'reserve', 'clear'])
                self.assertEqual(result['supply'][-1]['source'], 'measured')
                self.assertEqual([r['active'] for r in self.events() if r['kind']=='dispatch'], [[B]]*4+[[A]])
                self.assertAlmostEqual(result['final'][B]['base'][0], (11 if alternate else 9)+.12, places=5)

    def test_simulated_receipts_cannot_sign_as_operator(self):
        tour = self.tour('supply')
        operator = Mock(side_effect=AssertionError('must not call operator'))
        result = ft.run_tour(tour, self.root, 79, worker=simulated_worker, operator=operator, simulated=True)
        self.assertEqual(ft.verify_tour(self.store, self.root), result)
        self.assertEqual(result['receipt_source'], 'simulated')
        self.assertEqual([e['source'] for e in result['supply']], ['simulated']*7+['measured'])
        events = self.events()
        dispatch = [e['stamp_ns'] for e in events if e['kind'] == 'dispatch']
        frames = dict(first=events[0]['stamp_ns'], dispatch=dispatch[:4], resume=dispatch[4],
                      arrival=[e['stamp_ns'] for e in events if e['kind'] == 'verified'][:4],
                      parked=tour.models[B].envelope_pose(Pose(*result['final'][B]['base'])))
        ft.supply.verify(result['supply'], frames, tour.settings, tour.models, simulated=True)
        with self.assertRaisesRegex(ValueError, '回执'):
            ft.supply.verify(result['supply'], frames, tour.settings, tour.models)
        self.assertEqual(next(e['stamp_ns'] for e in self.events() if e['kind']=='clear'),
                         result['supply'][-1]['stamp_ns'])
        next(e for e in events if e['kind']=='confirmation')['source'] = 'operator'
        journal = self.root/'events.jsonl'
        journal.write_text(''.join(json.dumps(e)+'\n' for e in events))
        result['events_sha256'] = ft.digest(journal)
        (self.root/'summary.json').write_text(json.dumps(result))
        with self.assertRaisesRegex(ValueError, '事件不符'):
            ft.verify_tour(self.store, self.root)

    def test_replay_rejects_changed_draft_handoff_and_raw_bytes(self):
        ft.run_tour(self.tour(), self.root, 79, worker=simulated_worker)
        for file in ('draft.json', 'leg0002/project.json', 'leg0001/fleet.json'):
            with self.subTest(file=file):
                path = self.root/file
                original = path.read_bytes()
                edited = json.loads(original)
                if file == 'draft.json':
                    edited['name'] += ' changed'
                elif file.endswith('project.json'):
                    edited['fleet_tour']['previous']['trace_sha256'] = '0'*64
                else:
                    # Even a semantically equivalent JSON replacement breaks the original hash.
                    path.write_bytes(original+b'\n')
                if not file.endswith('fleet.json'):
                    path.write_text(json.dumps(edited))
                with self.assertRaises(ValueError):
                    ft.verify_tour(self.store, self.root)
                path.write_bytes(original)

    def test_actual_detour_can_block_resume_despite_clear_nominal_line(self):
        tour = self.tour('supply')
        states = deepcopy(tour.initial)
        model = tour.models[B]
        states[B]['base'] = ft._xyz(model.base(Pose(*tour.spare['center'])))
        project = tour.leg(4, states, None)
        def grant():
            book = RouteCoordinator(project)
            book.initial.discard(B)
            book.request(A, 'goal', DETOUR, .01)
            return book.grant(A, {}, .02)
        self.assertTrue(grant())
        states[B]['base'] = ft._xyz(model.base(Pose(9., 6., 0.)))
        project = tour.leg(4, states, None)
        with self.assertRaisesRegex(ValueError, '互锁'):
            grant()

    def test_measured_interlock_invokes_one_retreat_then_fresh_resume(self):
        tour = self.tour('supply')
        result = ft.run_tour(tour, self.root, 79, worker=interlocked_worker, simulated=True)
        self.assertEqual(ft.verify_tour(self.store, self.root), result)
        self.assertEqual((result['attempts'], result['legs'], result['retreat']['id']), (7, 6, 'spare'))
        self.assertEqual([e['active'] for e in self.events() if e['kind']=='dispatch'], [[B]]*4+[[A],[B],[A]])
        events = [e['kind'] for e in self.events()]
        self.assertLess(events.index('blocked'), events.index('select_spare'))
        self.assertLess(events.index('recheck_clear'), len(events)-1-events[::-1].index('dispatch'))
        self.assertEqual(result['supply'][-2]['action'], 'reserve')
        self.assertEqual(len(result['supply']), 8)
        self.assertEqual(ft.read_json(self.root/'draft.json'), tour.draft)
        self.assertAlmostEqual(result['final'][B]['base'][0], 11.12, places=5)
        folder = self.root/'leg0005'
        frozen = ft.read_json(folder/'project.json')
        path = folder/'fleet.json'
        original = ft.read_json(path)
        for change in ('ticks', 'command', 'grant', 'blocker', 'no_block', 'timing', 'other_failure'):
            with self.subTest(change=change):
                packet = deepcopy(original)
                a, b = packet['members']
                if change == 'ticks':
                    a['samples'] = a['samples'][:2]
                    b['samples'] = b['samples'][:2]
                elif change == 'command':
                    a['commands']['cmd_vel_nav'] = 1
                elif change == 'grant':
                    a['routes'][0]['granted_s'] = .03
                elif change == 'blocker':
                    a['routes'][0]['blockers'] = []
                elif change == 'no_block':
                    a['routes'][0].update(points=2, path=DETOUR[::3])
                    a['plan'] = DETOUR[::3]
                elif change == 'timing':
                    a['denied_s'] = .5
                else:
                    packet['failures'].append('heartbeat')
                path.write_text(json.dumps(packet))
                with self.assertRaises(ValueError):
                    ft.review_leg(folder, frozen)

    def test_missing_or_unsafe_spare_stops_after_confirmed_block(self):
        for missing, reason in ((True, '未配置备用待命位'), (False, '仍侵入 A 的实际通道')):
            with self.subTest(missing=missing):
                self.root = self.root.parent/f'missing-{missing}'
                draft = ft.example(self.store, 'supply')
                if missing:
                    draft.fleet_plan.standby = None
                else:
                    draft.stops[-1].goal_center_map = (8.3, 7.15, 0.)
                tour = ft.Tour(self.store, draft)
                with self.assertRaisesRegex(ValueError, reason):
                    ft.run_tour(tour, self.root, 79, worker=interlocked_worker, simulated=True)
                self.assertEqual([e['kind'] for e in self.events()][-2:], ['blocked', 'failed'])
                self.assertIn(reason, ft.read_json(self.root/'summary.json')['reason'])
                self.assertFalse((self.root/'leg0006').exists())

    def test_retreat_worker_failure_does_not_retry_resume(self):
        def fail(folder, project, domain):
            if project['fleet_tour'].get('supply_stage') == 'retreat':
                (folder/'exit.txt').write_text('1')
                ft._write(folder/'fleet.json', dict(failures=['B path unavailable']))
            else:
                interlocked_worker(folder, project, domain)
        with self.assertRaisesRegex(ValueError, 'B path unavailable'):
            ft.run_tour(self.tour('supply'), self.root, 79, worker=fail, simulated=True)
        self.assertNotIn('recheck_clear', [e['kind'] for e in self.events()])
        self.assertFalse((self.root/'leg0007').exists())

    def test_worker_keeps_parked_vehicle_in_world_without_sending_action(self):
        import sys
        import time
        from unittest.mock import MagicMock, patch
        from tools.nav2_planar import participant
        tour = self.tour('supply')
        project = tour.leg(0, tour.initial, None)
        m = project['members'][0]
        book = RouteCoordinator(project)
        case = SimpleNamespace(project=ft.project_leg(project, ft.project_key(project), 0) | m,
            scene='project', hold=.5, model=tour.models[A],
            settings=m['settings'], output=None, precision=True, frame=lambda n: 'test_robot01/'+n, robot=A,
            reservation=book.rules[A], routes=book, peer_brakes=0, released={}, parked=True, peer_beams=0,
            navigation_readback={}, navigation_identity=m['navigation_identity'])
        mods = {n: MagicMock() for n in ('action_msgs.msg', 'geometry_msgs.msg', 'lifecycle_msgs.msg',
            'lifecycle_msgs.srv', 'nav_msgs.msg', 'nav2_msgs.action', 'rclpy.action', 'rclpy.qos',
            'sensor_msgs.msg', 'tf2_msgs.msg', 'std_msgs.msg', 'nav2_msgs.msg')}
        mods['geometry_msgs.msg'].Twist.return_value = SimpleNamespace(
            linear=SimpleNamespace(x=0., y=0.), angular=SimpleNamespace(z=0.))
        with patch.dict(sys.modules, mods):
            task = participant(Mock(), case, Mock())
            advance, _, _ = next(task)
            case.begin = time.monotonic()
            next(task)
            self.assertEqual(book.initial, {B})
            book.request(B, 'goal', [[1.62, 6.], [3.12, 6.]], .01)
            self.assertTrue(book.grant(B, {}, .02))
            advance(case.begin+.03).commit()
            next(task)
            case.released[B+':arrived'] = .04
            with self.assertRaises(StopIteration):
                next(task)
            mods['rclpy.action'].ActionClient.assert_not_called()
            trace = case.fleet_trace
            self.assertEqual(len(trace['samples']), 1)
            ft.verify_parked(trace, m, [trace])

    def test_wrong_or_missing_receipt_stops_without_dispatch(self):
        tour = self.tour('supply')
        for i, action in enumerate(('deliver', 'alternate', '', 'clear')):
            worker = Mock()
            root = self.root.parent/f'rejected{i}'
            with self.assertRaisesRegex(ValueError, '回执'):
                ft.run_tour(tour, root, 61, worker=worker, operator=lambda *_: action)
            worker.assert_not_called()
            self.assertNotIn('confirmation', (root/'events.jsonl').read_text())
            self.assertEqual(ft.read_json(root/'summary.json')['status'], 'failed')
        gate = ft.SupplyGate(tour)
        gate.frames['first'] = 1
        gate.confirm('request', 2)
        with self.assertRaises(ValueError):
            gate.confirm('request', 3)
        gate.dispatch(0, 4)
        with self.assertRaises(ValueError):
            gate.confirm('pickup', 5)
        with self.assertRaises(ValueError):
            gate.dispatch(1, 6)

    def test_clearance_requires_departure_not_operator_confirmation(self):
        tour = self.tour('supply')
        gate = ft.SupplyGate(tour)
        gate.frames['first'] = 1
        for i in range(4):
            while gate.action:
                gate.confirm(gate.action, 10*i+2+len(gate.events))
            gate.dispatch(i, 10*i+9)
            if i < 3:
                arrived = deepcopy(tour.initial)
                arrived[B]['base'] = ft._xyz(tour.models[B].base(Pose(*tour.paths[B][i]['center'])))
                gate.finish(arrived, 10*i+10)
        stuck = deepcopy(tour.initial)
        stuck[B]['base'] = ft._xyz(tour.models[B].base(Pose(*tour.paths[B][2]['center'])))
        with self.assertRaisesRegex(ValueError, '退出'):
            gate.finish(stuck, 40)
        self.assertNotIn('clear', [e['action'] for e in gate.events])
        with self.assertRaises(ValueError):
            gate.dispatch(4, 41)

    def test_bad_second_leg_never_starts_third(self):
        def fail(folder, project, domain):
            if project['fleet_tour']['leg'] == 2:
                (folder/'exit.txt').write_text('124')
            else:
                simulated_worker(folder, project, domain)
        with self.assertRaisesRegex(ValueError, '124'):
            ft.run_tour(self.tour(), self.root, 61, worker=fail)
        self.assertEqual([e['kind'] for e in self.events()], ['begin', 'dispatch', 'verified', 'dispatch', 'failed'])
        summary = ft.read_json(self.root/'summary.json')
        self.assertEqual(summary['dispatched'], [1, 2])
        self.assertEqual(summary['verified'], [1])
        self.assertEqual(summary['not_executed'][0]['visits'][B]['id'], 'B3')
        self.assertTrue((self.root/'leg0001/fleet.json').is_file())
        self.assertFalse((self.root/'leg0003').exists())
        with self.assertRaisesRegex(ValueError, '未完成'):
            ft.verify_tour(self.store, self.root)

    def test_tampered_route_stop_readback_or_identity_blocks_handoff(self):
        tour = self.tour()
        project = tour.leg(0, tour.initial, None)
        self.root.mkdir()
        ft._write(self.root/'project.json', project)
        simulated_worker(self.root, project, 61)
        path = self.root/'fleet.json'
        raw = ft.read_json(path)
        for change in ('route', 'precision', 'id', 'steer', 'base', 'goal', 'params', 'error', 'clock'):
            with self.subTest(change=change):
                packet = deepcopy(raw)
                t = packet['members'][1]
                if change == 'route':
                    t['routes'][0]['granted_s'] += .02
                elif change == 'precision':
                    t['precision']['hold_samples'][-1][4] = .01
                elif change == 'id':
                    t['robot'] = A
                elif change == 'steer':
                    t['start_steers'][0] = .3
                elif change == 'base':
                    t['start_base'][0] += .01
                elif change == 'goal':
                    t['goal'][0] += .01
                elif change == 'params':
                    t['navigation_readback']['observed'].pop('controller_server.failure_tolerance')
                elif change == 'error':
                    t['failures'].append('FollowPath aborted')
                else:
                    t['samples'][1][0] += .01
                path.write_text(json.dumps(packet))
                with self.assertRaises(ValueError):
                    ft.review_leg(self.root, project)

    def test_shorter_route_remains_parked_and_cycles_expand(self):
        draft = ft.example(self.store, 'patrol')
        first, second = draft.fleet_plan.routes
        first.ids = ['A1']
        second.cycles = 2
        second.return_home = True
        tour = ft.Tour(self.store, draft)
        plan = ft.preview(tour)
        self.assertEqual(len(plan), 8)
        self.assertTrue(plan[1]['reservations'][A]['hold'])
        self.assertIsNone(plan[-1]['vehicles'][0]['visit'])
        self.assertEqual(plan[-1]['vehicles'][1]['visit']['cycle'], 2)
        project = tour.leg(0, tour.initial, None)
        states = deepcopy(tour.initial)
        states[A]['robot'] = B
        with self.assertRaisesRegex(ValueError, '身份'):
            tour.leg(1, states, {'key': ft.project_key(project)})

    def test_no_silent_loss_of_traffic_precision_or_unknown_stations(self):
        for field, value in [('auto', True), ('precision_stop', False), ('dispatch', 'async'), ('zones', [{}])]:
            draft = ft.example(self.store, 'patrol')
            setattr(draft.fleet_plan, field, value)
            with self.assertRaises(ValueError):
                ft.Tour(self.store, draft)
        draft = ft.example(self.store, 'supply')
        draft.fleet_plan.routes[1].ids[2] = 'unknown'
        with self.assertRaisesRegex(ValueError, '工位不存在'):
            ft.Tour(self.store, draft)

    def test_parked_movement_or_missing_tail_is_rejected(self):
        tour = self.tour('supply')
        project = tour.leg(0, tour.initial, None)
        self.root.mkdir()
        ft._write(self.root/'project.json', project)
        simulated_worker(self.root, project, 61)
        path = self.root/'fleet.json'
        raw = ft.read_json(path)
        for change in ('motion', 'tail', 'claim', 'route'):
            with self.subTest(change=change):
                packet = deepcopy(raw)
                parked, moving = packet['members']
                if change == 'motion':
                    parked['samples'][-1][4] = .01
                elif change == 'tail':
                    parked['samples'].pop()
                elif change == 'claim':
                    parked['navigation_passed'] = True
                else:
                    moving['routes'][0]['path'][0] = moving['plan'][0] = parked['start_base'][:2]
                path.write_text(json.dumps(packet))
                with self.assertRaises(ValueError):
                    ft.review_leg(self.root, project)
