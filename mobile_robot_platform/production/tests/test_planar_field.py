import math
import unittest

from tools.planar_field import FIELDS
from vehicle_core.drive import FINE_XY_M
from vehicle_core.model import MODELS


class TestPlanarField(unittest.TestCase):
    def test_point_checker_is_on_axle_and_final_contract_is_on_centre(self):
        from tools.planar_matrix import settled_failures
        from vehicle_core.nav_config import POINT_ARRIVAL
        checker = dict(xy_goal_tolerance=.000005, yaw_goal_tolerance=.00001)
        outcome = dict(center_error_m=.000005663, yaw_error_rad=.00000915)
        def check(base=.000003263, *, pose=outcome, limits=checker, options=None,
                  profile=POINT_ARRIVAL, final=True, controller='graceful'):
            return settled_failures(base, pose['yaw_error_rad'], pose, controller, limits,
                                    options or {}, profile=profile, final=final)
        self.assertEqual(check(), [])
        self.assertEqual(settled_failures(.000003263, outcome['yaw_error_rad'], outcome, 'graceful',
                                          checker, {}, handoff=True), [])
        self.assertIn('settled pose outside tolerance', settled_failures(
            .0000051, outcome['yaw_error_rad'], outcome, 'graceful', checker, {}, handoff=True))
        self.assertIn('settled pose outside tolerance', check(.0000051))
        self.assertIn('settled pose outside tolerance', check(pose=dict(outcome, yaw_error_rad=.000011)))
        for overrides in [dict(profile=None), dict(final=False), dict(controller='nmpc'),
                          dict(controller='rpp', options=dict(rpp_center_budget=1)),
                          dict(options=dict(terminal_range_m=.3))]:
            self.assertIn('Centre outside requested navigation tolerance', check(**overrides))
        wide = dict(xy_goal_tolerance=.1, yaw_goal_tolerance=.15)
        self.assertEqual(check(.002, limits=wide, pose=dict(center_error_m=.001, yaw_error_rad=math.radians(1))), [])
        for pose in [dict(outcome, center_error_m=.001001), dict(outcome, yaw_error_rad=math.radians(1.01))]:
            self.assertIn('outside 1 mm', check(limits=wide, pose=pose)[0])
        self.assertTrue(check(float('nan')))
        self.assertTrue(check(pose=dict(outcome, center_error_m=float('nan'))))

    def test_differential_point_stop_from_both_sides(self):
        from tools.planar_field import precision_trial
        from vehicle_core.model import Pose
        from types import SimpleNamespace
        field = SimpleNamespace(goal=(0., 0., 0.), station=False, collision=lambda *args: False)
        for x, y in ((.08, .04), (-.08, -.04), (.0, .095), (-.02, .001), (.04, 0.)):
            with self.subTest(x=x, y=y):
                q = precision_trial(field, MODELS['differential'], Pose(x, y, .12))
                self.assertTrue(q['passed'], q.get('failure'))
                self.assertLess(q['elapsed_s'], 13)
                self.assertLessEqual(q['center_error_m'], 1e-5)
                self.assertLessEqual(abs(q['yaw_error_rad']), math.radians(.01))
                self.assertGreaterEqual(q['hold_s'], .5)

    def test_point_stop_checks_the_turn_before_committing(self):
        from tools.planar_field import precision_trial
        from vehicle_core.model import Pose
        from types import SimpleNamespace
        model = MODELS['differential']
        start = Pose(.0015, .0407, -.0028)
        # At this offset the shortest setup turns left into the obstacle.
        def free(p):
            return p.yaw < .35
        field = SimpleNamespace(goal=(0., 0., 0.), station=False, pose_free=free,
                                collision=lambda footprint, *p: not free(Pose(*p)))
        result = precision_trial(field, model, start)
        self.assertTrue(result['passed'], result.get('failure'))
        self.assertGreaterEqual(result['hold_s'], .5)
        self.assertLessEqual(result['center_error_m'], FINE_XY_M)
        field.pose_free = lambda p: False
        blocked = precision_trial(field, model, start)
        self.assertEqual(blocked['failure'], 'precision no clear approach')
        self.assertFalse(blocked['corrected'])
        self.assertEqual(blocked['final_base'], [start.x, start.y, start.yaw])

    def test_point_stop_can_move_a_pivot_away_from_a_wall(self):
        from types import SimpleNamespace
        from tools.planar_field import precision_trial
        from vehicle_core.course import Grid
        from vehicle_core.model import Pose
        model = MODELS['differential']
        # Two 125 mm walls in a 3 m square. Keep the full 100 mm margin.
        cells = bytes(600) + (bytes(5) + bytes([1])*115)*115
        grid = Grid(120, 120, .025, [0., 0., 0.], cells)

        def free(pose):
            return grid.footprint_free(model.center(pose), model, .1)

        for start, goal, first in (
            (Pose(1.294, .748, -2.343), (1.281, .652, -2.472), 'cross'),
            (Pose(.541, 1.634, 1.692), (.580, 1.629, 1.832), 'offset'),
        ):
            with self.subTest(first=first):
                field = SimpleNamespace(goal=goal, station=False, pose_free=free,
                                        collision=lambda footprint, *p: not free(Pose(*p)))
                result = precision_trial(field, model, start)
                self.assertTrue(result['passed'], result.get('failure'))
                self.assertEqual(result['samples'][0][3], first)
                self.assertTrue(all(free(Pose(*s[:3])) for s in result['samples']))
                self.assertLessEqual(result['center_error_m'], FINE_XY_M)
                self.assertLessEqual(abs(result['yaw_error_rad']), math.radians(.01))
                self.assertGreaterEqual(result['hold_s'], .5)
                self.assertLess(result['elapsed_s'], 40.)

    def test_differential_station_keeps_clear_route_or_reverses_diagonally(self):
        from types import SimpleNamespace
        from tools.planar_field import precision_trial
        from vehicle_core.course import Grid
        from vehicle_core.model import Pose
        model = MODELS['differential']
        grid = Grid(100, 100, .025, [0., 0., 0.], bytes([1])*10000)
        goal = Pose(.705, 1.25, math.radians(65))

        def free(pose):
            return grid.footprint_free(model.center(pose), model, .1)

        field = SimpleNamespace(goal=(goal.x, goal.y, goal.yaw), station=True,
                                destination=model.center(goal.compose(Pose(.25, 0., 0.))),
                                entry=dict(back_m=.25, lateral_m=0.),
                                collision=lambda footprint, *p: not free(Pose(*p)))
        clear = goal.compose(Pose(-.00039, .00696, .00471))
        original = precision_trial(field, model, clear)
        self.assertTrue(original['passed'])
        self.assertEqual(original['samples'][0][3], 'back')
        field.pose_free = free
        self.assertEqual(precision_trial(field, model, clear), original)
        for rel in (Pose(-.0132, .0174, .00063), Pose(.00066, .02754, .03441)):
            with self.subTest(rel=rel):
                start = goal.compose(rel)
                field.pose_free = None
                original = precision_trial(field, model, start)
                self.assertEqual(original['failure'], 'precision footprint contact')
                self.assertEqual(original['samples'][0][3], 'back')
                self.assertTrue(grid.footprint_free(model.center(Pose(*original['final_base'])), model))
                field.pose_free = free
                steps = []

                def record(stage, phase, pose, twist, target):
                    steps.append((phase, twist.v))

                result = precision_trial(field, model, start, on_step=record)
                self.assertTrue(result['passed'], result['failure'])
                self.assertEqual(list(dict.fromkeys(phase for phase, _ in steps)), ['cross', 'straight', 'insert'])
                self.assertTrue(any(phase == 'cross' and speed < 0. for phase, speed in steps))
                self.assertLessEqual(result['gate_error_m'], FINE_XY_M)
                self.assertLessEqual(result['center_error_m'], FINE_XY_M)
                self.assertLessEqual(abs(result['yaw_error_rad']), math.radians(.01))
                self.assertGreaterEqual(result['hold_s'], .5)

    def test_differential_station_rejects_blocked_turns_before_moving(self):
        from types import SimpleNamespace
        from tools.planar_field import precision_trial
        from vehicle_core.model import Pose
        start = Pose(-.01, .02, 0.)

        def free(pose):
            return not .04 < abs(pose.yaw) < .1

        field = SimpleNamespace(goal=(0., 0., 0.), station=True, pose_free=free,
                                collision=lambda footprint, *p: not free(Pose(*p)))
        result = precision_trial(field, MODELS['differential'], start)
        self.assertEqual(result['failure'], 'precision no clear approach')
        self.assertFalse(result['corrected'])
        self.assertEqual(result['final_base'], result['start_base'])

    def test_display_storage_stall_does_not_block_motion_or_mix_revisions(self):
        import json
        from pathlib import Path
        import tempfile
        from threading import Event
        from tools.planar_worker import LiveWriter, live_update
        entered, release = Event(), Event()

        class Stalled(LiveWriter):
            def _write(self, suffix, *chunks):
                if suffix == '.global.grid':
                    entered.set()
                    if not release.wait(3):
                        raise TimeoutError('frame producer waited for disk')
                super()._write(suffix, *chunks)

        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'trace.json'
            with Stalled(path) as display:
                display.submit('global', (b'g', b'1'))
                try:
                    self.assertTrue(entered.wait(2))
                    for i in range(1, 201):
                        display.submit('live', (dict(plan_revision=i), [[i, 0]]))
                        display.submit('local', (b'l', str(i).encode()))
                    self.assertEqual(len(display.pending), 2)
                finally:
                    release.set()
            self.assertEqual(path.with_suffix('.global.grid').read_bytes(), b'g1')
            self.assertEqual(path.with_suffix('.local.grid').read_bytes(), b'l200')
            payload, rev = live_update(path.with_suffix('.live.json').read_text(),
                                       path.with_suffix('.plan.json'), None)
            self.assertEqual((rev, json.loads(payload)['plan']), (200, [[200, 0]]))

    def test_live_write_error_propagates_at_close(self):
        import tempfile
        from pathlib import Path
        from tools.planar_worker import LiveWriter
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaisesRegex(RuntimeError, 'Live display failed'):
                with LiveWriter(Path(folder)/'missing'/'trace.json') as display:
                    display.submit('live', (dict(x=1), None))

    def test_costmap_poll_skips_disk_reads_until_atomic_replacement(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from unittest.mock import patch
        from tools.planar_worker import changed_grid
        with TemporaryDirectory() as folder:
            cache = {}
            path = Path(folder)/'preview.global.grid'
            self.assertIsNone(changed_grid(path, cache))
            for header, expected in [(b'A', b'A123'), (b'A', None), (b'B', b'B123')]:
                tmp = path.with_suffix('.tmp')
                tmp.write_bytes(header+b'123')
                tmp.replace(path)
                self.assertEqual(changed_grid(path, cache), expected)
                with patch.object(Path, 'read_bytes', side_effect=AssertionError('reread same map')):
                    self.assertIsNone(changed_grid(path, cache))

    def test_costmap_preserves_cells_and_lower_left_origin(self):
        import base64
        import struct
        import zlib
        from tools.planar_worker import grid_image
        raw = struct.pack('!IIdddd', 3, 2, .05, -2., 3., .2) + bytes([0, 99, 100, 255, 1, 98])
        grid = grid_image(raw)
        self.assertEqual(grid['origin'], [-2., 3., .2])
        self.assertEqual(grid['cells'], [3, 2])
        self.assertEqual(grid['resolution'], .05)
        self.assertAlmostEqual(grid['width'], .15)
        self.assertAlmostEqual(grid['height'], .1)
        png = base64.b64decode(grid['image'].split(',')[1])
        # First PNG row is the top ROS row. Each row starts with a PNG filter byte.
        self.assertEqual(zlib.decompress(png.split(b'IDAT', 1)[1]), bytes([0,255,1,98, 0,0,99,100]))

    def test_graceful_sampling_preserves_the_endpoint_and_last_segment(self):
        from types import SimpleNamespace as NS
        from tools.nav2_planar import sample_final_segment
        def point(x, y):
            return NS(pose=NS(position=NS(x=x, y=y), heading=1.5))
        start, target = point(1., 2.), point(4., 6.)
        poses = [start, target]
        self.assertTrue(sample_final_segment(poses, 5e-6))
        self.assertEqual(len(poses), 3)
        self.assertIs(poses[0], start)
        self.assertIs(poses[-1], target)
        self.assertEqual(target, point(4., 6.))
        mid = poses[1].pose.position
        self.assertAlmostEqual((4.-mid.x)*4, (6.-mid.y)*3)
        gap = math.hypot(4.-mid.x, 6.-mid.y)
        self.assertGreater(gap, 5e-6)
        self.assertLess(gap/2, 5e-6)
        self.assertFalse(sample_final_segment([target, target], 5e-6))
        self.assertFalse(sample_final_segment([point(4., 6.-1e-6), target], 5e-6))
        corner = point(4., 6.-1e-7)
        poses = [point(3., 6.-1e-7), corner, target, target]
        self.assertTrue(sample_final_segment(poses, 1e-5))
        self.assertEqual(poses[-3:], [corner, target, target])
        self.assertAlmostEqual(poses[1].pose.position.x, 4.-1.19e-5)
        self.assertEqual(poses[1].pose.position.y, corner.pose.position.y)
        self.assertFalse(sample_final_segment(poses, 1e-5))

    def test_terminal_observation_uses_center_and_cannot_hide_reversal(self):
        from tools.planar_field import navigation_outcome, precision_trial
        from vehicle_core.model import Pose
        model = MODELS['differential']
        goal = Pose(2.,0.,0.)
        trace = [(0.,1.9,0.,0.,.1),(.1,2.001,0.,0.,.1),(.2,2.,0.,0.,-.01)]
        result = navigation_outcome(model,goal,trace,0.)
        self.assertEqual(result['center_error_m'],0.)
        self.assertAlmostEqual(result['overshoot_m'],.001)
        self.assertAlmostEqual(result['reverse_m'],.001)
        result = navigation_outcome(model,goal,[(0.,2.,0.,.1,0.)])
        self.assertFalse(result['terminal_active'])
        self.assertGreater(result['center_error_m'],.01)
        at = Pose(2.-FINE_XY_M/2,0.,0.)
        hold = precision_trial(FIELDS['straight'],model,at)
        self.assertTrue(hold['passed'])
        self.assertEqual(hold['elapsed_s'],.5)
        self.assertFalse(hold['corrected'])
        self.assertTrue(precision_trial(FIELDS['straight'],model,Pose(1.99,0.,0.))['corrected'])
        self.assertEqual(hold['final_base'],[at.x,at.y,at.yaw])

    def test_strict_target_never_uses_corrections_or_action_success_alone(self):
        from vehicle_core.nav_config import native_arrival, NATIVE_TARGET, NATIVE_RPP_STRAIGHT, tuning
        options = tuning({'nav_tuning': NATIVE_RPP_STRAIGHT})
        evidence = dict(center_error_m=.00001, yaw_error_rad=NATIVE_TARGET['goal_yaw_rad'], terminal_active=False)
        self.assertTrue(native_arrival(evidence, True, options))
        self.assertFalse(native_arrival(evidence, False, options))
        self.assertFalse(native_arrival(evidence, True, dict(options, terminal_range_m=.85)))
        for patch in [dict(center_error_m=.00001001),dict(yaw_error_rad=-.000175), dict(terminal_active=True)]:
            self.assertFalse(native_arrival(dict(evidence, **patch), True, options))

    def test_same_tick_peer_visibility_and_fail_closed_sweeps(self):
        from tools.planar_fleet import world_step, Proposal
        from vehicle_core.model import STOP
        from types import SimpleNamespace
        from vehicle_core.model import Pose
        events = []
        commits = []
        def robot(name, x):
            def advance(now):
                events.append((name,now))
                return Proposal(Pose(x,0,0), Pose(x+.01,0,0), .01, STOP, lambda: commits.append(name))
            def publish(stamp,peers):
                self.assertEqual(commits, ['a','b'])
                events.append((name,stamp,peers[0][0].x))
            return SimpleNamespace(case=SimpleNamespace(model=MODELS['differential']),advance=advance,publish=publish)
        world_step({'a':robot('a',1.), 'b':robot('b',4.)}, 10., 123, .05)
        self.assertEqual(events[:2], [('a',10.), ('b',10.)])
        self.assertEqual([e[1] for e in events[2:]], [123,123])
        self.assertAlmostEqual(events[2][2]-events[3][2],3.)
        self.assertAlmostEqual(events[2][2],MODELS['differential'].envelope_pose(Pose(4.01,0,0))[0].x)
        events.clear()
        commits.clear()
        with self.assertRaisesRegex(ValueError,'blocked relative sweep'):
            world_step({'a':robot('a',1.), 'b':robot('b',1.4)}, 11., 124, .05)
        self.assertEqual(len(events),2)
        self.assertFalse(commits)

    def test_static_clearance_excludes_contact(self):
        from dataclasses import replace
        from types import SimpleNamespace
        from vehicle_core.course import Grid, Pose
        model = SimpleNamespace(base=lambda pose: pose, envelope_pose=lambda pose: (pose, .2, .2))
        grid = Grid(20, 20, .1, [0., 0.], bytes([1]*210 + [101] + [1]*189))
        field = replace(FIELDS['corridor'], boxes=((1., 1., 1.1, 1.1),), margin=.1)
        body = [(u, v) for u in (-.2, .2) for v in (-.2, .2)]
        for gap, safe in ((.099999, False), (.1, False), (.100001, True), (.2, True)):
            pose = Pose(.8-gap, 1.05, 0.)
            self.assertEqual(grid.footprint_free(pose, model, .1), safe)
            self.assertEqual(field.collision(body, pose.x, pose.y, 0.), not safe)

    def test_geometry_consistent(self):
        footprint = MODELS['differential'].footprint
        for name, field in FIELDS.items():
            with self.subTest(scene=name):
                self.assertFalse(field.collision(footprint, 0, 0, 0))
                self.assertFalse(field.collision(footprint, *field.goal))
                self.assertEqual(len(field.grid()), 40000)
                self.assertEqual(field.grid().count(100), sum(round((r-l)*(t-b)*400) for l,b,r,t in field.boxes))
        corridor = FIELDS['corridor']
        self.assertEqual(corridor.ranges(0,0,0)[270], .55)
        self.assertEqual(corridor.ranges(0,0,math.pi/2)[180], .55)
        self.assertEqual(corridor.ranges(0,0,0)[180], math.inf)
        self.assertFalse(corridor.collision(footprint, 0, .28, 0))
        self.assertTrue(corridor.collision(footprint, 0, .30, 0))
        self.assertTrue(corridor.collision(footprint, 0, -.02, math.pi/2))

    def test_standard_clearance_does_not_expand_scan_obstacles(self):
        from dataclasses import replace
        from tools.planar_field import STANDARD_CLEARANCE_M
        raw = FIELDS['corridor']
        safe = replace(raw, margin=STANDARD_CLEARANCE_M)
        self.assertEqual(safe.grid(),raw.grid())
        self.assertEqual(safe.ranges(0,0,0),raw.ranges(0,0,0))
        footprint = MODELS['differential'].footprint
        self.assertFalse(raw.collision(footprint,0,.22,0))
        self.assertTrue(safe.collision(footprint,0,.22,0))
        self.assertFalse(safe.collision(footprint,0,0,0))

    def test_detour_and_turn(self):
        field = FIELDS['detour']
        self.assertEqual(field.ranges(0,0,0)[180], 1.5)
        self.assertTrue(field.collision(MODELS['differential'].footprint, 1.21, 0., 0.))
        distance, heading = FIELDS['corner'].errors(2., 2., -3*math.pi/2)
        self.assertAlmostEqual(distance, 0.)
        self.assertAlmostEqual(heading, 0.)


class TestPlanarMatrix(unittest.TestCase):
    def test_matrix_uses_the_same_base_checker_and_point_acceptance_as_worker(self):
        import json
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from tools.planar_matrix import result
        from vehicle_core.nav_config import POINT_ARRIVAL
        opts = dict(goal_xy_m=5e-6, goal_yaw_rad=1e-5)
        observed = {'controller_server.FollowPath.plugin': 'nav2_graceful_controller::GracefulController',
                    'planner_server.GridBased.plugin': 'nav2_navfn_planner::NavfnPlanner'}
        row = dict(model='differential', scene='project', planner='navfn', controller='graceful',
                   arrival_profile=POINT_ARRIVAL, tuning=opts, failures=[], hold_s=.5,
                   goal=[0., 0., 0.], samples=[[i/60, 0., -3.263e-6, 9.15e-6, 0., 0.] for i in range(31)],
                   checker=dict(xy_goal_tolerance=5e-6, yaw_goal_tolerance=1e-5),
                   navigation_passed=True, final_error_m=5.663e-6, yaw_error_rad=9.15e-6,
                   navigation_outcome=dict(center_error_m=5.663e-6, yaw_error_rad=9.15e-6),
                   navigation_readback=dict(status='matched', observed=observed))
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / 'point.json'
            def check(**updates):
                path.write_text(json.dumps(dict(row, **updates)))
                return result(path, 0, 'project', 'navfn', 'graceful', opts, model='differential')
            self.assertTrue(check()['passed'])
            self.assertFalse(check(samples=[[1., 0., -5.01e-6, 0., 0., 0.]])['passed'])
            self.assertFalse(check(navigation_outcome=dict(center_error_m=.003001, yaw_error_rad=0.))['passed'])
            self.assertFalse(check(hold_s=.49)['passed'])
            self.assertFalse(check(arrival_profile=None)['passed'])
            self.assertFalse(check(failures=['Centre outside requested navigation tolerance'])['passed'])

    def test_matrix_never_counts_missing_mismatched_or_failed_records(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory
        import json
        from tools.planar_matrix import candidate, result
        tuning = candidate('navfn', 'dwb', tolerance=.1)
        with TemporaryDirectory() as d:
            path = Path(d)/'run.json'
            def check(code=0):
                return result(path, code, 'detour', 'navfn', 'dwb', tuning)['passed']
            self.assertFalse(check())
            record = dict(scene='detour', planner='navfn', controller='dwb', tuning=tuning,
                          samples=[[1]], navigation_passed=True, hold_s=.5, final_error_m=.09, yaw_error_rad=.1, failures=[])
            path.write_text(json.dumps(record))
            self.assertTrue(check())
            self.assertFalse(check(1))
            for patch in [dict(takeover_m=.199), dict(navigation_passed=False), dict(precision={}), dict(scene='straight'), dict(tuning={}), dict(hold_s=.2), dict(final_error_m=.101),
                          dict(yaw_error_rad=-.13), dict(samples=[]), dict(failures=['failed'], samples=[])]:
                path.write_text(json.dumps(dict(record, **patch)))
                self.assertFalse(check())

            tuning['terminal_range_m'] = .85
            path.write_text(json.dumps(record))
            self.assertFalse(check())
            evidence = dict(terminal_active=True, center_error_m=.001, yaw_error_rad=.001,
                            overshoot_m=0., reverse_m=0.)
            for patch in ({}, {'reverse_m':.001}, {'overshoot_m':.001}, {'terminal_active':False}):
                record['navigation_outcome'] = dict(evidence, **patch)
                path.write_text(json.dumps(record))
                self.assertEqual(check(),not patch)

    def test_progress_interval_clips_monitor_and_wraps_heading(self):
        from tools.planar_matrix import progress_evidence
        prefix = 'controller_server.progress_checker.'
        trace = dict(failures=['105'], columns=['seconds', 'x', 'y', 'yaw', 'v'],
                     samples=[[0,0,0,0,0], [2,0,0,3.14,0], [3,.002,0,-3.14,0]],
                     monitor_events=[dict(seconds=1,action=3),dict(seconds=2.25,action=0)],
                     navigation_readback=dict(observed={prefix+'plugin':'nav2_controller::SimpleProgressChecker',
                         prefix+'movement_time_allowance':1, prefix+'required_movement_radius':.01}))
        result = progress_evidence(trace)
        self.assertEqual(result['intervention_s'], .25)
        self.assertEqual(result['displacement_m'], .002)
        self.assertLess(result['rotation_deg'], 1.)
        self.assertIsNone(result['peaks'][2])

    def test_distinguish_downstream_timeout_from_controller_zero(self):
        from tools.planar_matrix import diagnose
        trace = dict(failures=['105'], columns=['output_age_s','nav_age_s','smooth_age_s','nav_v','nav_w'],
                     samples=[[11., .02, .01, .1, .02]])
        self.assertEqual(diagnose(trace), 'output stale or missing')
        trace['samples'] = [[.01, .02, .01, 0., 0.]]
        self.assertEqual(diagnose(trace), 'controller near zero at last sample')


class PrecisionTests(unittest.TestCase):
    def test_dock_at_center_and_hold_on_all_models(self):
        from tools.planar_field import precision_trial
        from vehicle_core.model import Pose
        from vehicle_core.carter import navigation_model
        for m in [*MODELS.values(), navigation_model()]:
            r = precision_trial(FIELDS['straight'],m,Pose(1.96,.02,.05))
            self.assertTrue(r['passed'], (m.name,r['failure']))
            self.assertLessEqual(r['center_error_m'],1e-5)
            self.assertLessEqual(abs(r['yaw_error_rad']),math.radians(.01))
            self.assertGreaterEqual(r['hold_s'],.5)
            contact = precision_trial(FIELDS['detour'],m,Pose(1.55,0,0))
            self.assertEqual(contact['failure'],'precision footprint contact')


class ProjectDockTests(unittest.TestCase):
    def test_project_margin_is_not_body_contact(self):
        from tools.planar_project import ProjectField
        from vehicle_core.course import Grid
        field = ProjectField.__new__(ProjectField)
        field.direction = None
        field.model = m = MODELS['differential']
        field.margin = .10
        field.clearance_failure = None
        field.map = Grid(100,100,.02,[-1,-1,0],bytes([1])*10000)
        self.assertFalse(field.collision(m.footprint,0,0,0))
        self.assertTrue(field.collision(m.footprint,.65,0,0))
        self.assertEqual(field.clearance_failure['required_m'],.10)
        field.clearance_failure = None
        self.assertTrue(field.collision(m.footprint,.8,0,0))
        self.assertIsNone(field.clearance_failure)

    def test_insert_after_capture_and_reject_contact(self):
        from types import SimpleNamespace
        from tools.planar_field import precision_trial
        from vehicle_core.model import Pose
        m = MODELS['differential']
        gate = m.base(Pose(1,0,0))
        field = SimpleNamespace(goal=(gate.x,gate.y,gate.yaw), destination=Pose(1.16,0,0),
                                entry=dict(back_m=.16,lateral_m=0),collision=lambda *args:False)
        r = precision_trial(field,m,gate)
        self.assertTrue(r['passed'],r['failure'])
        self.assertLess(r['center_error_m'],.003)
        self.assertIn('insert',[row[3] for row in r['samples']])
        field.collision = lambda footprint,x,y,yaw:x > gate.x+.04
        self.assertEqual(precision_trial(field,m,gate)['failure'],'insert footprint contact')

    def test_live_stall_preserves_failed_motion(self):
        from types import SimpleNamespace
        from tools.planar_field import ManeuverHeartbeat, precision_trial, departure_trial
        from vehicle_core.model import Pose
        def stall(*args):
            raise ManeuverHeartbeat('Simulator missed heartbeat: 327 ms')
        m = MODELS['differential']
        gate = m.base(Pose(1., 0., 0.))
        field = SimpleNamespace(goal=(gate.x,gate.y,gate.yaw), destination=Pose(1.25,0.,0.),
            entry=dict(strategy='normal',back_m=.25,lateral_m=0.,gate=[1.,0.,0.],turn_rad=1.57079632679),
            collision=lambda *args:False)
        fine = precision_trial(field, m, gate)
        for attempt in [precision_trial(field, m, m.base(Pose(.98,0.,0.)), on_step=stall),
                        precision_trial(field, m, m.base(Pose(1.03,0.,0.)), on_step=stall),
                        departure_trial(field, m, fine, on_step=stall)]:
            self.assertFalse(attempt['passed'])
            self.assertIn('327 ms', attempt['failure'])
            self.assertEqual(attempt['samples'][-1][:3], attempt['final_base'])

    def test_aligned_inside_checked_stroke_does_not_backtrack(self):
        from types import SimpleNamespace
        from tools.planar_field import precision_trial, aligned_insertion
        from vehicle_core.model import Pose
        for name, m in MODELS.items():
            if name == 'carter':
                continue
            gate = m.base(Pose(1., 0., 0.))
            field = SimpleNamespace(goal=(gate.x,gate.y,gate.yaw), destination=Pose(1.25,0.,0.),
                entry=dict(strategy='normal',back_m=.25,lateral_m=0.),collision=lambda *args:False)
            pose = m.base(Pose(1.03,0.,0.))
            result = precision_trial(field, m, pose)
            self.assertTrue(result['passed'] and result['joined_insertion'], name)
            self.assertTrue(all(p[0] >= pose.x and p[3] == 'insert' for p in result['samples']))
            self.assertGreaterEqual(result['hold_s'], .5)
            for bad in (Pose(.99,0.,0.), Pose(1.03,.001,0.), Pose(1.03,0.,.001)):
                self.assertFalse(aligned_insertion(field, m, m.base(bad)))

    def test_differential_point_closes_on_body_centre_during_turn(self):
        import base64
        import zlib
        from tools.planar_field import precision_trial
        from tools.planar_project import ProjectField
        from vehicle_core.model import Pose, STOP
        model = MODELS['differential']
        packet = dict(target=[2., 2., .8], start=[1., 1., 0.], station=False,
                      settings=dict(clearance_m=dict(static=.1)), width=160, height=160,
                      resolution=.025, origin=[0.,0.,0.], cells=base64.b64encode(zlib.compress(bytes([1])*160**2)))
        field = ProjectField(packet, model)
        for delta in (Pose(-.039308, -.008471, -.022784), Pose(.047603, -.012780, -.02667)):
            start = Pose(*field.goal).compose(delta)
            velocities = [STOP]
            def observe(stage, phase, base, velocity, destination):
                self.assertEqual(stage, 'precision')
                self.assertAlmostEqual(destination.x, field.destination.x)
                self.assertEqual(phase, 'curve')
                self.assertLessEqual(velocity.speed, model.fine_speed)
                self.assertLessEqual(abs(velocity.v - velocities[-1].v)*60, model.linear_accel + 1e-9)
                self.assertLessEqual(abs(velocity.w - velocities[-1].w)*60, model.angular_accel + 1e-9)
                self.assertLessEqual(velocity.v * delta.x, 0.)
                velocities.append(velocity)
            fine = precision_trial(field, model, start, on_step=observe)
            self.assertTrue(fine['passed'] and fine['smooth_approach'])
            self.assertLessEqual(fine['peak_distance_m']-fine['start_distance_m'], FINE_XY_M)
            self.assertLessEqual(fine['center_error_m'], FINE_XY_M)
            self.assertEqual(velocities[-31:], [STOP]*31)
        # The centre is already in band even when the offset axle is outside it.
        close = model.base(field.destination.compose(Pose(0., 0., .00015)))
        fine = precision_trial(field, model, close)
        self.assertTrue(fine['passed'] and not fine['corrected'])
        self.assertEqual(fine['start_base'], fine['final_base'])
        from tools.planar_field import ManeuverHeartbeat
        def stalled(*args):
            raise ManeuverHeartbeat('missed heartbeat')
        failed = precision_trial(field, model, start, on_step=stalled)
        self.assertTrue(failed['corrected'])
        self.assertFalse(failed['passed'])
        self.assertEqual(len(failed['curve_steps']), 1)
        self.assertIsNone(failed['insertion_start'])
        self.assertEqual(failed['samples'][-1][:3], failed['final_base'])

        # Large cross-track errors can be corrected with one change of
        # direction while the offset centre continues closing on the goal.
        skewed = Pose(*field.goal).compose(Pose(-.067007, .073527, -.13184))
        result = precision_trial(field, model, skewed)
        self.assertTrue(result['smooth_approach'] and result['passed'])
        self.assertGreater(result['reverse_m'], 0.)
        self.assertLessEqual(result['peak_distance_m']-result['start_distance_m'], FINE_XY_M)
        self.assertTrue(all(abs(row[1]) <= .35 for row in result['curve_steps']))

    def test_delayed_scan_preserves_timestamp_and_invalid_ranges(self):
        from tools.planar_project import ScanChannel
        from types import SimpleNamespace
        q = ScanChannel(dict(seed=42,sigma_mm=10,delay_ms=100,loss_pct=0))
        def msg(t):
            return SimpleNamespace(stamp=t,ranges=[1.,float('inf')],range_min=.03,range_max=12.)
        out=[]
        q.push(0,msg(0),out.append)
        self.assertFalse(out)
        q.push(.101,msg(.101),out.append)
        self.assertEqual(out[0].stamp,0)
        self.assertNotEqual(out[0].ranges[0],1.)
        self.assertEqual(out[0].ranges[1],float('inf'))
        q.profile['loss_pct']=100
        q.push(.3,msg(.3),out.append)
        self.assertEqual(q.stats,dict(input=3,dropped=1,published=2))
