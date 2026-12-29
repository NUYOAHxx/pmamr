"""Free-stop route compilation, swept geometry and measured exit handoff, without ROS."""
import base64
from copy import copy
from dataclasses import replace
import math
from pathlib import Path
import tempfile
import unittest
import zlib

from studio.planar import advance_route, project_leg
from studio.planar_evidence import verify_project_trace
from studio.projects import Draft, FAB, Projects
from studio.rehearsal import compile_project
from tools.planar_field import MOTION_FIELDS, departure_trial, precision_trial
from tools.planar_project import ProjectField
from vehicle_core.course import FINE_CAPTURE_M, Grid
from vehicle_core.model import MODELS, Pose
from vehicle_core.slot import departure, entry, search_free, turn_clear
from vehicle_core.workbench import target_center


def grid_with(*walls):
    cells = bytearray([1]) * 400**2
    for left, bottom, right, top in walls:
        for j in range(round(200+40*bottom), round(200+40*top)):
            for i in range(round(200+40*left), round(200+40*right)):
                cells[400*j+i] = 101
    return Grid(400, 400, .025, [-5., -5., 0.], bytes(cells))


class FreeSweep(unittest.TestCase):
    model = MODELS['differential']
    goal = Pose(0., 0., 0.)
    walls = ((-.55, .4, .7, .5), (-.55, -.5, .7, -.4))

    def search(self, grid, *, mm=250, start=Pose(-4., 0., 0.), depart=True, parked=()):
        return search_free(grid, self.model, self.goal, mm, .1, start, FINE_CAPTURE_M,
                           automatic=False, depart=depart, parked=parked)

    def test_gate_uses_body_centre_once_and_keeps_navigation_leg(self):
        grid = grid_with((-.75, -.1, -.7, .1))
        # A second axle offset would reject this safe 170 mm stroke.
        gate = entry(self.goal, .17)
        self.assertTrue(grid.footprint_free(gate, self.model, .104))
        self.assertFalse(grid.footprint_free(self.model.center(gate), self.model, .104))
        plan = self.search(grid, depart=False)
        self.assertEqual(plan['back_m'], .17)
        self.assertEqual(plan['gate'], [-.17, 0., 0.])
        short = self.search(grid_with(), start=Pose(-.315, 0., 0.), depart=False)
        self.assertEqual(short['back_m'], .11)
        with self.assertRaisesRegex(ValueError, '导航距离'):
            self.search(grid_with(), start=Pose(-.26, 0., 0.))

    def test_blocked_middle_of_insertion_even_with_clear_endpoints(self):
        small = replace(self.model, length=.2, center_x=0., wheels=())
        grid = grid_with((-.325, -.05, -.3, .05))
        for pose in (self.goal, entry(self.goal, .6)):
            self.assertTrue(grid.footprint_free(pose, small, .104))
        plan = search_free(grid, small, self.goal, 600, .1, Pose(-2., 0., 0.), FINE_CAPTURE_M,
                           automatic=False, depart=False)
        self.assertLess(plan['back_m'], .1)
        self.assertTrue(grid.footprint_free(entry(self.goal, plan['back_m']/2), small,
                                            .103, longitudinal=plan['back_m']/2))

    def test_cannot_jump_over_wall_or_parked_vehicle_to_reach_pivot(self):
        blocked = grid_with(*self.walls, (-1., -.4, -.95, .4))
        self.assertTrue(turn_clear(blocked, self.model, entry(self.goal, 2.), math.pi/2, .104))
        with self.assertRaisesRegex(ValueError, '退站'):
            self.search(blocked)
        parked = [(Pose(-1., 0., 0.), .05, .05)]
        with self.assertRaisesRegex(ValueError, '退站'):
            self.search(grid_with(*self.walls), parked=parked)
        with self.assertRaisesRegex(ValueError, '进站'):
            self.search(grid_with(), parked=[(Pose(-.5, 0., 0.), .05, .05)], depart=False)
        last = self.search(blocked, depart=False)
        self.assertEqual(last['back_m'], .25)
        self.assertNotIn('exit_gate', last)
        self.assertNotIn('turn_rad', last)

    def test_long_reverse_reaches_checked_pivot_and_still_stops_on_contact(self):
        grid = grid_with((-2.7, .4, .7, .5), (-2.7, -.5, .7, -.4))
        plan = self.search(grid)
        self.assertGreater(-plan['exit_gate'][0], 3.)
        packet = dict(entry=plan, start=[-4., 0., 0.], target=[0., 0., 0.], station=False,
                      settings=dict(clearance_m=dict(static=.1)), width=grid.width, height=grid.height,
                      resolution=grid.resolution, origin=grid.origin, cells=base64.b64encode(zlib.compress(grid.data)))
        field = ProjectField(packet, self.model)
        fine = precision_trial(field, self.model, self.model.base(Pose(-.03, 0., 0.)))
        self.assertTrue(fine['passed'] and fine['joined_insertion'])
        self.assertEqual(fine['reverse_m'], 0.)
        result = departure_trial(field, self.model, fine)
        self.assertTrue(result['passed'], result['failure'])
        self.assertGreater(result['elapsed_s'], 60.)
        pivot = self.model.base(Pose(*plan['exit_gate']))
        turning = [row for row in result['samples'] if row[3] == 'turn']
        self.assertTrue(turning)
        self.assertTrue(all(math.dist(row[:2], (pivot.x, pivot.y)) < .002 for row in turning))
        field.map = grid_with((-1., -.4, -.95, .4))
        self.assertIn('exit: static clearance', departure_trial(field, self.model, fine)['failure'])


class FreeRoute(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        self.store = Projects(root, root/'runs', [FAB])
        self.stops = [dict(id=label, gap_mm=120, goal_center_map=[x, 1.6, 0.])
                      for label, x in [('A', 5.), ('B', 8.)]]

    def draft(self, **changes):
        defaults = dict(name='free', source=next(iter(self.store.sources)), model='differential',
                        size=[840., 510., 612.], speed=1.2, planner='navfn', controller='mppi',
                        static_clearance_m=.1, start=[3., 1.6, 0.], goal=[10., 1.6, 0.],
                        stops=self.stops, route=dict(ids=['A', 'B']), precision_stop=True)
        return Draft.model_validate(defaults | changes)

    def test_automatic_short_gate_custom_distance_and_final_stop(self):
        draft = self.draft()
        view, data, model = compile_project(self.store, draft)
        self.assertFalse(any(data['station_flags']))
        self.assertEqual(data['entries'][0]['back_m'], .08)
        self.assertEqual(data['entries'][0]['gate'], [4.92, 1.6, 0.])
        self.assertEqual(data['stops'][0][1], [5., 1.6, 0.])
        self.assertEqual(view['goal_mm'], 1000*self.store.navigation_preview(draft)['goal']['xy_goal_tolerance'])
        changed, custom, _ = compile_project(self.store, self.draft(entry_mm=310))
        self.assertNotEqual(changed['key'], view['key'])
        self.assertEqual([p['back_m'] for p in custom['entries']], [.31, .31])
        last = project_leg(data, view['key'], 1)
        self.assertFalse(last['depart'])
        self.assertNotIn('exit_gate', last['entry'])
        field = ProjectField(last, model)
        fine = precision_trial(field, model, Pose(*field.goal))
        self.assertTrue(fine['passed'], fine['failure'])
        with self.assertRaises(ValueError):
            departure_trial(field, model, fine)

    def test_point_reset_and_disabled_precision_do_not_inherit_free_gates(self):
        for changes in (dict(single_goal=True, route=None, entry_mm=400),
                        dict(stops=[], route=None, entry_mm=400),
                        dict(route=None, station_repeats=2), dict(route=dict(ids=['A'])),
                        dict(precision_stop=False), dict(precision_stop=None)):
            with self.subTest(changes=changes):
                draft = self.draft(**changes)
                before = draft.model_dump()
                _, data, _ = compile_project(self.store, draft)
                self.assertEqual(data['entries'], [])
                self.assertEqual(draft.model_dump(), before)
        view, _, _ = compile_project(self.store, self.draft(precision_stop=False, entry_mm=200))
        self.assertTrue(any(c['status'] == 'error' for c in view['preflight']))
        for mm in (70, 85, 610):
            with self.assertRaises(ValueError):
                self.draft(entry_mm=mm)

    def test_explicit_reset_matches_project_check_and_never_departs(self):
        draft = self.draft(route=None, station_repeats=2, entry_mm=310)
        check = self.store.check(draft)
        view, data, _ = compile_project(self.store, draft)
        expected = [s['gate'] for s in check['stations'] for _ in range(2)]
        self.assertEqual([p['gate'] for p in data['entries']], expected)
        self.assertEqual(data['station_flags'], [False]*4)
        self.assertTrue(all('turn_rad' not in e and 'exit_gate' not in e for e in data['entries']))
        for i in range(4):
            self.assertFalse(project_leg(data, view['key'], i)['depart'])

    def test_measured_free_handoff_does_not_force_equipment_backoff(self):
        for mm in (None, 250):
            view, data, model = compile_project(self.store, self.draft(entry_mm=mm))
            field = ProjectField(project_leg(data, view['key'], 0), model)
            settled = model.base(field.destination.compose(Pose(.000001, 0., .00002)))
            fine = precision_trial(field, model, settled)
            self.assertTrue(fine['passed'] and not fine['corrected'])
            self.assertEqual(fine['hold_s'], .5)
            self.assertEqual(fine['reverse_m'], 0.)
            self.assertAlmostEqual(fine['gate_error_m'], field.entry['back_m']+.000001)
            offset = Pose(*field.goal).compose(Pose(0., .015, .032))
            fine = precision_trial(field, model, offset)
            self.assertTrue(fine['passed'], fine['failure'])
            self.assertLess(fine['reverse_m'], .1)
            self.assertLessEqual(fine['center_error_m'], .00001)

    def test_differential_free_stroke_never_increases_distance_or_moves_target(self):
        from studio.planar_evidence import verify_smooth_approach
        from tools.planar_handoff import preview
        from vehicle_core.drive import Actuation
        view, data, model = compile_project(self.store, self.draft())
        packet = project_leg(data, view['key'], 0)
        field = ProjectField(packet, model)
        field.join_free_stroke = True
        for sign in (-1, 1):
            pose = model.base(field.destination).compose(Pose(-.106, -.048*sign, .985*sign))
            actuation = Actuation.stopped(model)
            trial = preview(field, pose, actuation, False)
            with self.assertRaises(StopIteration) as done:
                while True:
                    next(trial)
            fine = done.exception.value
            self.assertTrue(fine['passed'] and fine['smooth_approach'])
            self.assertEqual(fine['reverse_m'], 0.)
            self.assertLessEqual(fine['peak_distance_m'], fine['start_distance_m']+1e-5)
            self.assertLessEqual(fine['center_error_m'], .00001)
            verify_smooth_approach(fine, packet, model)
            with self.assertRaises(ValueError):
                verify_smooth_approach(dict(fine, insert_from=1), packet, model)

    def test_omni_joins_remaining_automatic_stroke_without_backing_up(self):
        from tools.planar_field import insertion_goal
        for name in ('mecanum', 'orthogonal_omni', 'dual_steer'):
            with self.subTest(model=name):
                view, data, model = compile_project(self.store, self.draft(model=name))
                field = ProjectField(project_leg(data, view['key'], 0), model)
                self.assertTrue(field.entry['automatic'])
                start = model.base(field.destination.compose(Pose(-.068, .008, .217)))
                original = Pose(*field.goal)
                self.assertEqual(insertion_goal(field, model, start, False), original)
                fine = precision_trial(field, model, start)
                self.assertTrue(fine['passed'], fine['failure'])
                self.assertLessEqual(fine['peak_distance_m'], fine['start_distance_m']+1.e-5)
                self.assertAlmostEqual(fine['gate_error_m'], .012, delta=1.e-5)
                self.assertEqual(Pose(*field.goal), original)
                self.assertTrue(departure_trial(field, model, fine)['passed'])
                view, data, model = compile_project(self.store, self.draft(model=name, entry_mm=80))
                explicit = ProjectField(project_leg(data, view['key'], 0), model)
                self.assertEqual(insertion_goal(explicit, model, start, True), original)

    def test_home_is_direct_every_cycle_even_with_a_namesake(self):
        stop = dict(self.stops[0], id='返回起点')
        draft = self.draft(stops=[stop], route=dict(ids=['返回起点'], cycles=2, return_home=True),
                           hybrid_approach='turn', align_before_goal=True, straighten_pivot=True, link_grid_goal=True)
        view, data, _ = compile_project(self.store, draft)
        self.assertEqual(list(map(bool, data['entries'])), [True, False, True, False])
        self.assertNotIn('point_alignment', data)
        self.assertTrue(draft.link_grid_goal)
        for i in (0, 2):
            leg = project_leg(data, view['key'], i)
            self.assertEqual(leg['next_stop']['center'], data['start'])
            home = project_leg(data, view['key'], i+1)
            self.assertNotIn('entry', home)
            self.assertFalse(home.get('depart'))

    def test_mixed_stations_keep_separate_target_contracts(self):
        stops = [self.stops[0], dict(id='B', face='P01A', gap_mm=150)]
        for route in (None, dict(ids=['A', 'B'])):
            with self.subTest(route=route):
                draft = self.draft(stops=stops, route=route, static_clearance_m=.01)
                _, data, model = compile_project(self.store, draft)
                self.assertEqual(data['station_flags'], [False, True])
                self.assertEqual(bool(data['entries'][0]), bool(route))
                self.assertIn('attempts', data['entries'][1])
        for extra in (dict(side='front'), dict(gap_mm=120), dict(machine_root='/Machine')):
            with self.assertRaises(ValueError):
                target_center(model, dict(id='A', goal_center_map=[1., 2., 0.], **extra))

    def test_preplan_binds_measured_base_steers_and_next_centre(self):
        for name in ('differential', 'dual_steer'):
            with self.subTest(model=name):
                stops = [self.stops[0], dict(self.stops[1], goal_center_map=[8., 1.6, math.pi/2])]
                view, data, model = compile_project(self.store, self.draft(model=name, stops=stops))
                leg = project_leg(data, view['key'], 0)
                field = ProjectField(leg, model)
                fine = precision_trial(field, model, Pose(*field.goal))
                self.assertTrue(fine['passed'], fine['failure'])
                predicted = departure_trial(copy(field), model, fine)
                actual = departure_trial(field, model, fine, on_step=lambda *args: None)
                self.assertTrue(actual['passed'], actual['failure'])
                self.assertEqual(actual, predicted)
                _, expected = departure(model, Pose(*leg['entry']['exit_gate']), leg['entry']['turn_rad'])
                end = model.center(Pose(*actual['final_base']))
                self.assertLess(math.hypot(end.x-expected.x, end.y-expected.y), .002)
                following = leg['next_stop']
                self.assertEqual(following['center'], data['entries'][1]['gate'])
                target = model.base(Pose(*following['center']))
                start, goal = predicted['final_base'], [target.x, target.y, target.yaw]
                plan = dict(key=leg['key'], next=following, start=start, steers=predicted['final_steers'],
                            goal=goal, planner='navfn',
                            path=[[*p[:2], math.sin(p[2]/2), math.cos(p[2]/2)] for p in (start, goal)])
                trace = dict(project_key=leg['key'], navigation_identity=leg['navigation_identity'],
                             station=False, entry=leg['entry'], destination=leg['target'],
                             static_clearance_m=.1, disturbance=None, motion={k:getattr(model,k) for k in MOTION_FIELDS},
                             start_base=[field.start.x, field.start.y, field.start.yaw], precision=fine,
                             departure=actual, departure_plan=plan, at_success={'speed': 0.}, elapsed_s=0., settle_s=0.,
                             columns=['seconds','x','y','yaw','v','w','vy'],
                             samples=[[i/60., *field.goal, 0., 0., 0.] for i in range(31)])
                verify_project_trace(trace, leg, True)
                with self.assertRaisesRegex(ValueError, '扫掠证据'):
                    verify_project_trace(dict(trace, departure_sweep_version=1), leg, True)
                for bad in (dict(start=fine['final_base']), dict(steers=[99.]), dict(goal=data['stops'][1][1])):
                    with self.assertRaises(ValueError):
                        advance_route(data, leg, dict(trace, departure_plan=plan | bad), True)
                    self.assertNotIn('base', data)
                advance_route(data, leg, trace, True)
                second = project_leg(data, view['key'], 1)
                self.assertEqual(second['incoming_plan'], plan)
                self.assertEqual(second['base'], actual['final_base'])
                self.assertEqual(second['start_steers'], actual['final_steers'])
                self.assertEqual(list(ProjectField(second, model).goal), goal)
