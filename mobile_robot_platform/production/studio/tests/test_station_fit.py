import tempfile
from pathlib import Path
import unittest

from studio.passage import Passage
from studio.projects import FAB, Projects
from studio.rehearsal import compile_project, preflight_grid
from studio.station_fit import review_stations
from studio.station_matrix import station_draft, station_names
from vehicle_core.course import Grid
from vehicle_core.model import MODELS, Pose
from vehicle_core.nav_config import station_strategies


class StationFitTests(unittest.TestCase):
    def setUp(self):
        home = tempfile.TemporaryDirectory()
        self.addCleanup(home.cleanup)
        self.store = Projects(Path(home.name), Path(home.name)/'runs', [FAB])

    def draft(self, name):
        strategy = next(s for s in station_strategies(MODELS[name]) if s['default'])
        return station_draft(self.store, name, strategy, route=True, opening=60,
                             gap=120, options={}, names=station_names('fab'))

    def test_only_suggest_plans_that_compile_against_the_unchanged_limits(self):
        for name in ('differential', 'mecanum', 'orthogonal_omni', 'dual_steer'):
            with self.subTest(name=name):
                draft = self.draft(name)
                original = draft.model_dump()
                review = review_stations(self.store, draft)
                self.assertEqual(original, draft.model_dump())
                self.assertEqual([r['status'] for r in review['rows']], ['clearance']*6)
                self.assertTrue(all(85 < r['margin_mm'] < 89 for r in review['rows']))
                self.assertEqual('variant' in review, name == 'differential')
                proposal = review.get('variant', review)
                if name == 'dual_steer':
                    self.assertGreater(review['envelope_mm'][1], draft.size[1])
                for stop, row in zip(draft.stops, proposal['rows'], strict=True):
                    self.assertEqual(stop.id, row['id'])
                    self.assertEqual(row['suggestion']['gap_mm'], 140)
                    stop.gap_mm = 140
                if 'layout' in proposal:
                    draft.layout.opening_deg = proposal['layout']['opening_deg']
                view, packet, _ = compile_project(self.store, draft)
                self.assertEqual(view['static_clearance_m'], .1)
                self.assertEqual(len(packet['entries']), 6)
                for entry, row in zip(packet['entries'], proposal['rows'], strict=True):
                    for key in ('back_m', 'lateral_m', 'turn_rad'):
                        self.assertEqual(entry[key], row['suggestion']['entry'][key])

    def test_resize_reanchors_the_center_and_distinguishes_contact_from_search_failure(self):
        draft = self.draft('mecanum')
        old = review_stations(self.store, draft)['rows'][0]
        draft.size = (1040, 510, 612)
        longer = review_stations(self.store, draft)
        from math import dist
        self.assertAlmostEqual(dist(old['center'], longer['rows'][0]['center']), .1)
        self.assertEqual(longer['variant']['layout']['opening_deg'], 65)
        draft.size = (1800, 1650, 612)
        wide = review_stations(self.store, draft)
        self.assertNotIn('variant', wide)
        for row in wide['rows']:
            self.assertEqual(row['status'], 'contact')
            self.assertIn('NXP', row['reason'])
            self.assertNotIn('suggestion', row)
        draft = self.draft('differential')
        draft.stops[0].gap_mm = 145
        self.assertEqual(review_stations(self.store, draft)['rows'][0]['status'], 'maneuver')

    def test_never_move_a_calibrated_face(self):
        draft = self.draft('mecanum')
        from studio.scenes import Interface
        draft.stops[0].interface = Interface(source='test', offset_x_mm=0, offset_y_mm=0,
                                            normal_mm=2, tangent_mm=2, yaw_deg=.1, gap_error_mm=1)
        result = review_stations(self.store, draft)
        self.assertTrue(result['rows'][0]['locked'])
        self.assertNotIn('suggestion', result['rows'][0])
        self.assertNotIn('variant', result)

    def test_all_studio_fields_have_audited_ros_destinations(self):
        from tools.check_studio_nav import compare_writes, generated, probes
        from vehicle_core.nav_config import NAV_FIELDS
        from ros2_ws.src.mrp_bringup.mrp_bringup.nav_audit import targets
        seen = set()
        for _, model, strategy in probes():
            _, params, audit = generated(model, strategy, 'configured')
            observed = {node+'.'+field: value for node, group in targets(params).items()
                        for field, value in group.items()}
            for row in compare_writes(audit['writes'], observed):
                self.assertTrue(row['matched'], row)
                seen.add(row['key'])
            self.assertFalse(any(row['matched'] for row in compare_writes(audit['writes'], {})))
        self.assertEqual(seen, NAV_FIELDS.keys())

    def test_passage_is_a_necessary_condition_only(self):
        # Separating wall with a slot. Start and goal themselves fit either way.
        model = MODELS['mecanum']
        start, goal = Pose(1., 2., 0.), Pose(5., 2., 0.)
        for half, blocked in ((4, True), (12, False)):
            cells = bytearray([1])*(120*80)
            for y in range(80):
                if y < 40-half or y >= 40+half:
                    cells[120*y+60] = 101
            grid = Grid(120, 80, .05, [0, 0, 0], bytes(cells))
            self.assertTrue(all(grid.footprint_free(p, model, .1) for p in (start, goal)))
            initial = Passage(grid, model, start, .1)
            self.assertEqual(initial.blocked(goal), blocked)
            again = Passage(grid, model, start, .1)
            self.assertIs(again.component, initial.component)
            self.assertFalse(again.component.flags.writeable)
            self.assertFalse(Passage(grid, model, goal, .1).blocked(goal))
            self.assertFalse(Passage(grid, model, start, .1).blocked(start))
            if not blocked:
                self.assertTrue(Passage(grid, model, start, .4).blocked(goal))
            checks = preflight_grid(grid, model, [1, 2, 0], [('终点', [5, 2, 0])], .1)
            self.assertEqual(checks[-1]['status'], 'error' if blocked else 'ok')
            if blocked:
                self.assertIn('内切圆', checks[-1]['message'])
