from dataclasses import replace
from math import degrees, hypot, pi
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import shapely as geo

from studio.projects import Draft, FAB, Projects, SITE
from studio.rehearsal import compile_project
from studio.site_clearance import machine_gaps, machine_v_contacts, machines
from studio.site_stations import _bases, _regions, site_stations
from vehicle_core.course import Grid, turn_space
from vehicle_core.model import MODELS, Pose, load_model
from vehicle_core.nav_config import station_strategies
from vehicle_core.slot import departure, entry, turn_clear
from vehicle_core.workspace_plan import masked_cells


class SiteStations(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.store = Projects(Path(tmp.name), Path(tmp.name)/'runs', [SITE, FAB])
        self.draft = self.store.template(next(iter(self.store.sources)))['draft']

    def test_marked_positions_compile_with_real_footprints(self):
        centers = {}
        for name in ('differential', 'mecanum', 'orthogonal_omni', 'dual_steer'):
            with self.subTest(name=name):
                strategy = next(s for s in station_strategies(MODELS[name]) if s['default'])
                draft = Draft.model_validate(dict(self.draft.model_dump(), model=name, precision_stop=True,
                    planner=strategy['planner'], controller=strategy['controller']))
                before = draft.model_dump()
                rows = site_stations(self.store, draft)['rows']
                self.assertEqual(draft.model_dump(), before)
                self.assertEqual([r['group'] for r in rows], list('AAABBCCC'))
                self.assertTrue(all(r['status'] == 'ok' and r['margin_mm'] > 100 for r in rows))
                centers[name] = [r['center'] for r in rows]
                stops = [dict(id=r['id'], goal_center_map=r['center'], gap_mm=120) for r in rows]
                tour = Draft.model_validate(dict(before, single_goal=False, stops=stops,
                                                route=dict(ids=[r['id'] for r in rows])))
                preview, data, model = compile_project(self.store, tour)
                self.assertTrue(all(c['status'] == 'ok' for c in preview['preflight']))
                self.assertEqual([list(p) for _, p in data['stops']], centers[name])
                self.assertEqual(len(data['entries']), 8)
                self.assertTrue(all(e['turn_rad'] for e in data['entries'][:-1]))
                grid, _ = self.store.grid(draft.source, image=False)
                radius = max(hypot(abs(x)+.104, abs(y)+.104) for x, y in model.footprint)
                if model.holonomic:
                    for entry in data['entries']:
                        self.assertTrue(turn_space(grid, model.base(Pose(*entry['gate'])), radius))
                else:
                    for entry in data['entries'][:-1]:
                        _, exit_pose = departure(model, Pose(*entry['exit_gate']), entry['turn_rad'])
                        self.assertTrue(turn_space(grid, model.base(exit_pose), radius))
                for row in rows:
                    self.assertTrue(grid.footprint_free(Pose(*row['center']), model, .1))
        self.assertNotEqual(centers['differential'], centers['dual_steer'])

    def test_keepouts_clearance_and_unsupported_sources(self):
        initial = site_stations(self.store, self.draft)
        restricted = self.draft.model_copy(update={'keepouts': [(1., 11., 4., 13.)], 'static_clearance_m': .15})
        review = site_stations(self.store, restricted)
        self.assertEqual(review['clearance_mm'], 150)
        blocked = [r for r in review['rows'] if r['status'] == 'blocked']
        self.assertEqual([r['id'] for r in blocked], ['A3'])
        self.assertIsNone(blocked[0]['margin_mm'])
        self.assertTrue(any(r['status'] == 'ok' for r in review['rows']))
        self.assertEqual(site_stations(self.store, self.draft), initial)
        for change in (dict(missing_start=True), dict(mode='fleet'),
                       dict(source=next(k for k, (p, _) in self.store.sources.items() if p == FAB)),
                       dict(keepouts=[(1., 5., 2., 7.)])):
            with self.assertRaises(ValueError):
                site_stations(self.store, self.draft.model_copy(update=change))

    def test_euclidean_distance_uses_closed_cell_edges_and_body_center(self):
        # Occupied cell [2,3] x [8,9]. Distances to its upper right corner
        # are 300 and 400 mm on the two axes, so the Euclidean gap is 500.
        data = bytearray([1] * 120)
        data[82] = 101
        grid = Grid(10, 12, 1., [0., 0., 0.], bytes(data))
        machine, = machines(grid, [2.5])
        model = MODELS['differential']
        pose = Pose(3.72, 9.655, 0.)
        self.assertAlmostEqual(machine_gaps(machine, model, [[pose.x, pose.y, pose.yaw]])[0], .5)
        self.assertAlmostEqual(grid.available_margin(pose, model, 1.), .4, places=4)
        # The vehicle centre is offset from its axle. A rear overhang also
        # shifts the envelope centre from the vehicle centre.
        loaded = replace(model, payload=(1., .6, .1, -.2, 0.))
        self.assertAlmostEqual(machine_gaps(machine, loaded, [[2.5, 10., pi/2]])[0], .3)
        self.assertEqual(machine_gaps(machine, loaded, [[2.5, 8.5, pi/2]])[0], 0.)

    def test_equipment_components_and_default_targets(self):
        grid, _ = self.store.grid(self.draft.source, image=False)
        equipment = machines(grid, _bases(grid))
        for machine, count in zip(equipment, [11263, 12140, 11263], strict=True):
            self.assertAlmostEqual(machine.area, count * grid.resolution**2)
        self.assertTrue(all(a.disjoint(b) for a, b in zip(equipment, equipment[1:])))
        result = site_stations(self.store, self.draft)
        self.assertFalse(result['closest'])
        self.assertEqual(result, site_stations(self.store, self.draft, closest=False))
        refs = list(_regions(_bases(grid)))
        self.assertEqual([g+str(i) for g, i, _, _ in refs], ['A1','A2','A3','B1','B3','C1','C2','C3'])
        for group, i, label, pose in refs:
            name, x, y, yaw = [('右侧', 4.247856, 8.516418, 90.),
                               ('右上', 4.481057, 10.502114, 156.35817),
                               ('上方', 2.904106, 11.647107, -148.62708)][i-1]
            self.assertEqual(label, name)
            self.assertAlmostEqual(pose.x, x+5*'ABC'.index(group))
            self.assertEqual(pose.y, y)
            self.assertAlmostEqual(degrees(pose.yaw), yaw)
        self.assertEqual(result['rows'][0]['machine_gap_mm'], 242.86)
        self.assertTrue(all(r['turn_space_ok'] and r['passage_ok'] for r in result['rows']))
        self.assertEqual(site_stations(self.store, self.draft.model_copy(
            update=dict(static_clearance_m=.02)))['clearance_mm'], 100)

    def test_front_and_flank_exclude_rear_edge(self):
        machine = geo.box(-2, -.1, -1, .1)
        front, side = machine_v_contacts(machine, MODELS['differential'], [(0,0,0), (0,0,pi)]).T
        self.assertAlmostEqual(front[0], 1.42)
        self.assertAlmostEqual(front[1], .58)
        for gap in side:
            self.assertAlmostEqual(gap, hypot(.58, .155))

    def test_closest_tours_preserve_saved_stops_and_pass_full_sweeps(self):
        grid, _ = self.store.grid(self.draft.source, image=False)
        equipment = dict(zip('ABC', machines(grid, _bases(grid)), strict=True))
        for name in ('differential', 'mecanum', 'orthogonal_omni', 'dual_steer'):
            with self.subTest(name=name):
                strategy = next(s for s in station_strategies(MODELS[name]) if s['default'])
                draft = Draft.model_validate(dict(self.draft.model_dump(), model=name, precision_stop=True,
                    planner=strategy['planner'], controller=strategy['controller']))
                original = site_stations(self.store, draft)['rows']
                def tour(rows):
                    stops = [dict(id=r['id'], goal_center_map=r['center'], gap_mm=120) for r in rows]
                    return Draft.model_validate(dict(draft.model_dump(), single_goal=False, stops=stops,
                                                     route=dict(ids=[r['id'] for r in rows])))
                saved = tour(original)
                before = saved.model_dump()
                result = site_stations(self.store, saved, closest=True)
                self.assertEqual(saved.model_dump(), before)
                self.assertTrue(result['closest'])
                rows = result['rows']
                self.assertEqual([r['id'] for r in rows], saved.route.ids)
                self.assertTrue(all(r['status'] == 'ok' and r['turn_space_ok'] and r['passage_ok'] for r in rows))
                preview, data, model = compile_project(self.store, tour(rows))
                self.assertTrue(all(r['status'] == 'ok' for r in preview['preflight']))
                self.assertEqual([list(p) for _, p in data['stops']], [r['center'] for r in rows])
                self.assertNotIn('turn_rad', data['entries'][-1])
                self.assertEqual(result['turn_check'], 'gate+departure' if model.holonomic else 'departure')
                radius = max(hypot(abs(x)+.104, abs(y)+.104) for x, y in model.footprint)
                for old, row, plan in zip(original, rows, data['entries'], strict=True):
                    ref = next(p for g, i, _, p in _regions(_bases(grid)) if g+str(i) == row['id'])
                    self.assertAlmostEqual(row['center'][2], ref.yaw)
                    self.assertLessEqual(hypot(row['center'][0]-ref.x, row['center'][1]-ref.y),
                                         hypot(old['center'][0]-ref.x, old['center'][1]-ref.y))
                    goal = Pose(*row['center'])
                    box, a, b = model.envelope_pose(model.base(goal))
                    corners = [box.compose(Pose(x, y, 0.)) for x, y in ((a,b), (-a,b), (-a,-b), (a,-b))]
                    polygon = geo.Polygon([(p.x, p.y) for p in corners])
                    gap = polygon.distance(equipment[row['group']])
                    self.assertEqual(row['machine_gap_mm'], round(gap*1000, 2))
                    self.assertAlmostEqual(row['margin_mm'], grid.available_margin(goal, model, 2.)*1000, delta=.036)
                    self.assertTrue(grid.footprint_free(goal, model, .104))
                    self.assertEqual(row['entry_mm'], round(plan['back_m']*1000))
                    gate = Pose(*plan['gate'])
                    self.assertTrue(grid.footprint_free(gate, model, .104))
                    if model.holonomic:
                        self.assertTrue(turn_space(grid, model.base(gate), radius))
                    half = row['exit_mm']/2000
                    self.assertTrue(grid.footprint_free(entry(goal, half), model, .103, longitudinal=half))
                    swivel = entry(goal, half*2)
                    angle = row['turn_deg']*pi/180
                    self.assertTrue(turn_clear(grid, model, swivel, angle, .104))
                    _, end = departure(model, swivel, angle)
                    self.assertTrue(turn_space(grid, model.base(end), radius))

    def test_closest_uses_actual_dimensions_and_stricter_floor(self):
        small = self.draft.model_copy(update=dict(model='dual_steer', size=(740, 460, 612),
                                                  static_clearance_m=.02, entry_mm=180))
        result = site_stations(self.store, small, closest=True)
        self.assertEqual(result['clearance_mm'], 100)
        self.assertGreater(result['envelope_mm'][1], small.size[1])
        self.assertTrue(all(r['margin_mm'] >= 104 and r['entry_mm'] == 180 for r in result['rows']))
        large = small.model_copy(update=dict(size=(950, 600, 612)))
        resized = site_stations(self.store, large, closest=True)
        self.assertGreater(resized['envelope_mm'][1], result['envelope_mm'][1])
        self.assertNotEqual(resized['rows'][0]['center'], result['rows'][0]['center'])
        restricted = self.draft.model_copy(update=dict(keepouts=[(1., 11., 4., 13.)], static_clearance_m=.15))
        review = site_stations(self.store, restricted, closest=True)
        self.assertEqual(review['clearance_mm'], 150)
        blocked = [r for r in review['rows'] if r['status'] == 'blocked']
        self.assertEqual([r['id'] for r in blocked], ['A3'])
        for row in blocked:
            for key in ('machine_gap_mm', 'margin_mm', 'entry_mm', 'exit_mm', 'turn_deg'):
                self.assertIsNone(row[key])
        grid, _ = self.store.grid(restricted.source, image=False)
        grid = replace(grid, data=bytes(masked_cells(grid, restricted.keepouts)))
        for row in review['rows']:
            if row['status'] != 'ok':
                continue
            self.assertGreaterEqual(row['margin_mm'], 154)
            self.assertTrue(grid.footprint_free(Pose(*row['center']), MODELS['differential'], .154))

    def test_closest_rejects_disconnected_regions(self):
        # A wall across the full map separates all annotations from the start.
        blocked = self.draft.model_copy(update=dict(keepouts=[(-6., 6.85, 31., 7.1)]))
        report = site_stations(self.store, blocked, closest=True)
        self.assertTrue(all(r['status'] == 'blocked' for r in report['rows']))

    def test_robust_only_replaces_closest_gates_failing_individual_offsets(self):
        grid, _ = self.store.grid(self.draft.source, image=False)
        self.assertEqual(site_stations(self.store, self.draft, robust=True),
                         site_stations(self.store, self.draft))
        for size, replaced in (((840, 510, 612), {'B3'}),
                               ((950, 600, 612), {'A1', 'A3', 'B1', 'C1', 'C3'})):
            with self.subTest(size=size):
                draft = self.draft.model_copy(update=dict(size=size, static_clearance_m=.02))
                model = load_model(self.store.vehicle_inputs(draft)[0])
                extreme = site_stations(self.store, draft, closest=True)
                self.assertFalse(extreme['robust'])
                before = draft.model_dump()
                report = site_stations(self.store, draft, closest=True, robust=True)
                self.assertEqual(before, draft.model_dump())
                self.assertTrue(report['closest'] and report['robust'])
                self.assertEqual(report['clearance_mm'], 100)
                changed = set()
                for old, row in zip(extreme['rows'], report['rows'], strict=True):
                    self.assertEqual(row['id'], old['id'])
                    self.assertEqual(row['status'], 'ok')
                    self.assertIsNone(old['gate_min_margin_mm'])
                    self.assertTrue(row['passage_ok'] and row['turn_space_ok'])
                    if old['center'] != row['center']:
                        changed.add(row['id'])
                    for candidate in (old, row):
                        gate = entry(Pose(*candidate['center']), candidate['entry_mm']/1000)
                        poses = [gate.compose(Pose(x/1000, y/1000, a*pi/180)) for x, y, a in
                                 [(0, 0, 0), (10, 0, 0), (-10, 0, 0), (0, 10, 0),
                                  (0, -10, 0), (0, 0, 2), (0, 0, -2)]]
                        valid = all(grid.footprint_free(p, model, .1) for p in poses)
                        self.assertEqual(valid, candidate is row or row['id'] not in replaced)
                    minimum = min(grid.available_margin(p, model, 2.) for p in poses)
                    self.assertAlmostEqual(row['gate_min_margin_mm'], minimum*1000, delta=.036)
                self.assertEqual(changed, replaced)
                self.assertEqual(extreme, site_stations(self.store, draft, closest=True, robust=False))

    def test_optional_reserve_one_cell_only_for_tight_nominal_gates(self):
        grid, _ = self.store.grid(self.draft.source, image=False)
        model = load_model(self.store.vehicle_inputs(self.draft)[0])
        before = self.draft.model_dump()
        raw = site_stations(self.store, self.draft, closest=True, robust=True)['rows']
        rows = site_stations(self.store, self.draft, closest=True, robust=True, reserve_gate=True)['rows']
        self.assertEqual(self.draft.model_dump(), before)
        self.assertEqual([r['id'] for r in rows if r['gate_reserve_mm']], ['A2', 'B3'])
        for a, b in zip(raw, rows, strict=True):
            gate = entry(Pose(*a['center']), a['entry_mm']/1000)
            if grid.footprint_free(gate, model, .1+grid.resolution):
                self.assertEqual(a, b)
            else:
                self.assertEqual(b['gate_reserve_mm'], 25.)
                self.assertGreater(b['machine_gap_mm'], a['machine_gap_mm'])
            self.assertEqual(b['status'], 'ok')
            self.assertTrue(grid.footprint_free(entry(Pose(*b['center']), b['entry_mm']/1000),
                                                model, .1+grid.resolution))
        ids = [r['id'] for r in rows]
        tour = Draft.model_validate(dict(before, single_goal=False, precision_stop=True, route=dict(ids=ids),
            stops=[dict(id=r['id'], goal_center_map=r['center'], gap_mm=150) for r in rows]))
        _, packet, _ = compile_project(self.store, tour)
        self.assertEqual(packet['settings']['clearance_m']['static'], .1)
        for row, plan in zip(rows[:-1], packet['entries'][:-1], strict=True):
            self.assertEqual(row['entry_mm'], round(plan['back_m']*1000))
            self.assertEqual(row['turn_deg'], round(degrees(plan['turn_rad'])))

    def test_robust_gate_uses_selected_stroke_and_masked_map(self):
        draft = self.draft.model_copy(update=dict(model='dual_steer', entry_mm=180,
            static_clearance_m=.15, keepouts=[(1., 11., 4., 13.)]))
        result = site_stations(self.store, draft, closest=True, robust=True)
        self.assertEqual(result['clearance_mm'], 150)
        blocked = [r for r in result['rows'] if r['status'] == 'blocked']
        self.assertEqual([r['id'] for r in blocked], ['A3'])
        for row in blocked:
            self.assertIsNone(row['gate_min_margin_mm'])
        model = load_model(self.store.vehicle_inputs(draft)[0])
        grid, _ = self.store.grid(draft.source, image=False)
        grid = replace(grid, data=bytes(masked_cells(grid, draft.keepouts)))
        usable = [row for row in result['rows'] if row['status'] == 'ok']
        self.assertTrue(usable)
        for row in usable:
            self.assertEqual(row['entry_mm'], 180)
            self.assertGreaterEqual(row['gate_min_margin_mm'], 150)
            gate = entry(Pose(*row['center']), .18)
            for angle in (-pi/90, pi/90):
                self.assertTrue(grid.footprint_free(gate.compose(Pose(0, 0, angle)), model, .15))
