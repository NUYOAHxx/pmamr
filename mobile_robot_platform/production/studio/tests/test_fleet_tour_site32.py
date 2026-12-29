"""Site 32: automatic rounds must retain every member and every business goal."""
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from studio import fleet_tour as ft
from studio.fleet_tour_api import prepare
from studio.tests.test_fleet_tour import simulated_worker


class FiveRounds(TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.store = ft.Projects(self.root, self.root/'runs', [ft.SITE])

    def test_short_routes_keep_business_stops_and_replay(self):
        draft = ft.example(self.store, 'unequal5')
        original = draft.model_dump()
        paths, _ = ft._visits(draft)
        tour, preview = prepare(self.store, draft)
        self.assertEqual(draft.model_dump(), original)
        self.assertEqual(list(map(len, paths.values())), [1, 3, 2, 3, 1])
        for name, visits in tour.paths.items():
            self.assertEqual(len(visits), 3)
            self.assertEqual([v for v in visits if 'stage' not in v], paths[name])
            self.assertEqual(visits[-1], paths[name][-1])
        self.assertEqual(len(preview['legs']), 3)
        result = ft.run_tour(tour, self.root/'run', 78, worker=simulated_worker)
        self.assertEqual(result, ft.verify_tour(self.store, self.root/'run'))
        self.assertTrue(all(c['platform_passed'] is True for r in result['rounds'] for c in r['cars']))

    def test_supply_five_replays_with_three_parked_peers(self):
        draft = ft.example(self.store, 'supply5')
        tour, plan = prepare(self.store, draft)
        self.assertEqual([len(tour.jobs(i)) for i in range(5)], [4, 1, 1, 1, 1])
        self.assertTrue(plan['simulated'])
        result = ft.run_tour(tour, self.root/'supply5', 78, worker=simulated_worker, simulated=True)
        self.assertEqual(result, ft.verify_tour(self.store, self.root/'supply5'))

    def test_five_park_finished(self):
        draft = ft.example(self.store, 'unequal5')
        self.assertNotIn('park_finished', draft.fleet_plan.model_dump())
        draft.fleet_plan.park_finished = True
        tour, plan = prepare(self.store, draft)
        self.assertEqual([len(tour.jobs(i)) for i in range(3)], [5, 3, 2])
        self.assertEqual([sum(bool(r.get('hold')) for r in leg['reservations'].values())
                          for leg in plan['legs']], [0, 2, 3])
        result = ft.run_tour(tour, self.root/'park', 78, worker=simulated_worker)
        self.assertEqual(result, ft.verify_tour(self.store, self.root/'park'))

    def test_exchange_is_frozen_and_rechecked_without_native_exchange(self):
        draft = ft.example(self.store, 'exchange5')
        tour, preview = prepare(self.store, draft)
        first, last = preview['legs']
        self.assertEqual([v['visit']['stage'] for v in first['vehicles']].count('pullout'), 1)
        for v in first['vehicles']:
            if v['visit']['stage'] == 'pullout':
                self.assertIn(v['target'], [list(b) for b in draft.fleet_plan.bays])
        self.assertTrue(all('stage' not in v['visit'] for v in last['vehicles']))
        self.assertTrue(all(not r.get('hold') and not r['bay']
                            for leg in preview['legs'] for r in leg['reservations'].values()))
        self.assertTrue(last['auto_channel']['intent_conflicts'])
        with self.assertRaisesRegex(ValueError, '预约失败'):
            tour.leg(1, tour.initial, None)
        draft.fleet_plan.bays.clear()
        with self.assertRaisesRegex(ValueError, '预约失败'):
            prepare(self.store, draft)

    def test_no_room_for_sync_rejects_instead_of_parking(self):
        draft = ft.example(self.store, 'unequal5')
        x, y, a = draft.fleet_plan.jobs[0][:3]
        next(s for s in draft.stops if s.id == 'A3').goal_center_map = (x+.35, y, a)
        with self.assertRaisesRegex(ValueError, '相距超过'):
            prepare(self.store, draft)

    def test_intermediate_heading_takes_short_arc(self):
        v = ft._intermediate([0, 0, 3.1], ft._visit('goal', [1, 0, -3.1], 2))
        self.assertAlmostEqual(abs(v['center'][2]), 3.141592653589793)
        self.assertEqual(v['cycle'], 2)
