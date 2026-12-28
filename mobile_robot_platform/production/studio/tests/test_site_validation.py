"""Compile site acceptance inputs only. The parse-only USD has no simulation geometry."""
from pathlib import Path
import shutil
import tempfile
import unittest
from unittest.mock import patch

from studio import projects, validation
from studio.acceptance import SCENARIOS
from studio.preflight import inspect_run
from vehicle_core import batch, course, fleet, mission
from vehicle_core.physics import DEFAULTS


class SiteValidation(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(dir='/tmp')  # Frozen runs have a Unix socket path limit.
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name).resolve()
        source = projects.SITE.parents[1]
        for folder in ('configs', 'maps'):
            shutil.copytree(source / folder, root / folder)
        self.site = root / 'configs' / projects.SITE.name
        self.raw = course.read_json(self.site)
        self.usd = (self.site.parent / self.raw['usd']).resolve()
        self.assertEqual(self.usd.parent, root / 'assets')
        self.fixture = source / 'tests/fixtures/parse-only.usda'
        self.maps = root / 'maps'
        for module in (course, projects, validation):
            self.enterContext(patch.object(module, 'SITE', self.site))
        self.store = projects.Projects(root / 'home', root / 'runs', [self.site, projects.FAB])
        self.assertEqual(validation.validation_map(self.store), self.site)

    def test_missing_usd_rejects_all_seven_before_writing_runs(self):
        self.assertFalse(self.usd.exists())
        self.assertEqual(set(SCENARIOS), {'chassis', 'physical', 'docking', 'patrol', 'async', 'shared', 'traffic'})
        for scenario in SCENARIOS:
            with self.subTest(scenario=scenario), self.assertRaisesRegex(ValueError, '现场 USD'):
                validation.prepare(self.store, scenario)
        # Saved acceptance rounds explicitly bind the site even when a
        # synthetic template was registered first.
        self.store.sources = dict(reversed(self.store.sources.items()))
        self.assertEqual(validation.validation_map(self.store), projects.FAB)
        with self.assertRaisesRegex(ValueError, '现场 USD'):
            validation.prepare(self.store, 'chassis', scene=self.site)
        self.assertEqual(list(self.store.runs.iterdir()), [])

    def test_map_only_case_cannot_be_frozen(self):
        with self.assertRaises((FileNotFoundError, ValueError)):
            course.load_case(self.site)
        preview = course.load_case(self.site, planar=True)
        self.assertNotIn('usd', preview.assets)
        self.assertEqual(preview.assets['map_pgm'], self.maps / 'fab_map_true.pgm')
        target = self.store.runs / 'invalid'
        with self.assertRaisesRegex(ValueError, '现场 USD'):
            course.freeze(preview, target)
        self.assertFalse(target.exists())

    def prepare(self, scenario, count):
        # Use only the disposable asset path. Leave formal load, freeze and
        # preflight checks intact and never launch a worker or create evidence.
        self.usd.parent.mkdir()
        shutil.copyfile(self.fixture, self.usd)
        name = validation.prepare(self.store, scenario)
        root = self.store.runs / name
        report = inspect_run(self.store.runs, name)
        self.assertEqual(report['count'], count)
        self.assertIn('nav2_collision_monitor', report['packages'])
        self.assertEqual(self.store.list(), [])
        self.assertFalse(any(root.rglob('ros.request')))
        self.assertFalse(any(root.rglob('evaluation.json')))
        return root

    def check_site(self, case):
        self.assertEqual(case.assets['usd'], self.usd)
        self.assertEqual(case.assets['map_yaml'], self.maps / 'fab_map_true.yaml')
        self.assertEqual(case.assets['map_pgm'], self.maps / 'fab_map_true.pgm')
        self.assertEqual(case.grid.resolution, .025)
        self.assertEqual(case.settings['clearance_m'], {'static': .1, 'vehicle': .05})
        self.assertEqual(case.settings['registration_anchors'], self.raw['registration_anchors'])

    def check_matrix(self, scenario, repeats=1):
        root = self.prepare(scenario, 4 * repeats)
        rows = batch.roster(root)
        models = ('differential', 'mecanum', 'orthogonal_omni', 'dual_steer')
        self.assertCountEqual([(r['model'], r['repeat']) for r in rows],
                              [(model, i) for model in models for i in range(1, repeats+1)])
        grids = {}
        for row in rows:
            with self.subTest(run=row['run']):
                self.assertNotIn('rejected', row)
                case = course.verify_run(root / row['run'], grids=grids)
                self.check_site(case)
                self.assertEqual(case.model.name, row['model'])
                self.assertEqual(case.settings['start_center_map'], self.raw['start_center_map'])
                self.assertEqual(case.settings['goal_center_map'], self.raw['goal_center_map'])
                self.assertEqual(case.settings['vehicle'].get('physics'), DEFAULTS if scenario == 'physical' else None)
                comp = case.settings['comparison']
                self.assertEqual(comp['repeat'], row['repeat'])
                self.assertEqual(comp['target'], dict(id='P01', goal_center_map=self.raw['goal_center_map']))
                if scenario == 'docking':
                    self.assertTrue(comp['adaptive_entry'])
                    self.assertEqual(comp['entry_distance_m'], .2)
                    self.assertTrue(0 < case.entry_distance <= .2)
                    self.assertEqual(comp['entry_plan'], comp['entry_options'][0])
                    self.assertNotEqual(case.turn, 0.)
                    self.assertEqual(row['gate_map'], [case.nav_goal.x, case.nav_goal.y, case.nav_goal.yaw])
                else:
                    self.assertNotIn('entry_plan', comp)
                    self.assertEqual(case.nav_goal, case.goal)

    def test_chassis(self):
        self.check_matrix('chassis')

    def test_physical(self):
        self.check_matrix('physical')

    def test_docking(self):
        self.check_matrix('docking', repeats=3)

    def test_patrol(self):
        root = self.prepare('patrol', 1)
        state = course.read_json(root / 'mission.json')
        self.assertEqual(state['done'], [])
        self.assertEqual(len(state['rounds']), 1)
        first = course.verify_run(mission.verify_leg(root, state))
        self.check_site(first)
        self.assertEqual(first.model.name, 'dual_steer')
        self.assertEqual(first.settings['start_center_map'], [3., 6.5, 0.])
        tasks = state['tasks']
        self.assertEqual([(t['comparison']['target']['id'], t['comparison']['repeat'], t['goal_center_map'])
                          for t in tasks],
                         [(label, cycle, [x, 6.5, 0.]) for cycle in (1, 2)
                          for label, x in [('A', 5.), ('B', 7.), ('返回起点', 3.)]])
        for i, task in enumerate(tasks):
            self.assertEqual(task['after'], [tasks[i-1]['id']] if i else [])

    def prepare_fleet(self, scenario):
        cases = fleet.load_fleet(self.prepare(scenario, 2))
        self.assertEqual(set(cases), {'robot01', 'robot02'})
        for name, model, x in [('robot01', 'differential', 3.), ('robot02', 'mecanum', 9.)]:
            case = cases[name]
            self.check_site(case)
            self.assertEqual(case.model.name, model)
            self.assertEqual(case.settings['start_center_map'], [x, 6.5, 0.])
        return [cases[name].settings['fleet'] for name in ('robot01', 'robot02')]

    def check_routes(self, scenario, second):
        groups = self.prepare_fleet(scenario)
        for group, visits in zip(groups, [[('A', 1), ('B', 1), ('A', 2), ('B', 2)], second], strict=True):
            self.assertEqual(group['zones'], {})
            self.assertEqual([(v['comparison']['target']['id'], v['comparison']['repeat'])
                              for v in group['patrol']], visits)
        one, two = [g['patrol'] for g in groups]
        self.assertEqual(one[0]['goal_center_map'] == two[0]['goal_center_map'], scenario == 'shared')
        self.assertNotEqual(one[-1]['goal_center_map'], two[-1]['goal_center_map'])

    def test_async(self):
        self.check_routes('async', [('C', 1), ('D', 1)])

    def test_shared(self):
        self.check_routes('shared', [('A', 1), ('C', 1)])

    def test_traffic(self):
        groups = self.prepare_fleet('traffic')
        for group, x in zip(groups, [10., 2.], strict=True):
            self.assertEqual([v['goal_center_map'] for v in group['patrol']], [[x, 6.5, 0.]])
            self.assertEqual(group['zones'], {'Z0': dict(kind='lane_x', bounds=[4., 6.05, 8., 6.95])})
            self.assertEqual(group['pullouts'], {name: [[5.5, 4., 0.], [5.5, 8., 0.]]
                                                 for name in ('robot01', 'robot02')})
