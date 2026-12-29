"""Frozen site measurements must never turn missing evidence into a win."""
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase

from studio.projects import Projects, SITE
from studio.site_matrix import STATIONS, audit, freeze, options, pose_error, prepare, stage, tasks
from vehicle_core.model import Pose


class SiteMatrix(TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        cls.store = Projects(Path(tmp.name), Path(tmp.name)/'runs', [SITE])
        cls.positions = freeze(cls.store)
        cls.label, cls.model, cls.strategy = next(x for x in options() if x[2]['default'])

    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)

    def setup_audit(self, mode):
        prepared = prepare(self.store, self.positions, self.model, self.strategy, mode)
        draft, key, data, _ = prepared
        (self.folder/f'{self.label}-draft.json').write_text(draft.model_dump_json())
        for station, _ in data['stops']:
            path = self.folder/f'{self.label}-{station}.result'
            path.write_text(json.dumps(dict(key=key, test=self.label, name=station, passed=False,
                failures=['No project trace (exit 1)'], exit_code=1)))
            if mode != 'reset':
                break
        return prepared

    def test_matrix_uses_registered_pairs_and_same_stops(self):
        self.assertEqual(len(set(label for label, *_ in options())), 49)
        self.assertEqual(len(list(tasks(['reset', 'fwd', 'rev']))), 49+4+4)
        self.assertEqual(len(self.positions), 4)
        for stops in self.positions.values():
            self.assertEqual(tuple(s['id'] for s in stops), STATIONS)
        draft, _, packet, _ = self.setup_audit('fwd')
        rev, _, backward, _ = prepare(self.store, self.positions, self.model, self.strategy, 'rev')
        self.assertEqual(rev.stops[::-1], draft.stops)
        self.assertEqual(backward['stops'][::-1], packet['stops'])
        bad = {self.model: [self.positions[self.model][0]]*8}
        with self.assertRaisesRegex(ValueError, '标注顺序'):
            prepare(self.store, bad, self.model, self.strategy, 'reset')

    def test_rebuild_frozen_route_without_substituting_preset_or_goal(self):
        from studio.site_matrix import frozen_tour
        draft, key, packet, _ = prepare(self.store, self.positions, self.model, self.strategy, 'rev')
        values = draft.model_dump(mode='json', include={'model', 'planner', 'controller',
                                                       'route', 'stops', 'nav_tuning'})
        self.assertEqual(frozen_tour(self.store, {key: values}, key)[2], packet)
        values['stops'][0]['goal_center_map'][0] += .001
        with self.assertRaises(ValueError):
            frozen_tour(self.store, {key: values}, key)

    def test_reset_failures_are_independent(self):
        prepared = self.setup_audit('reset')
        rows = list(audit(self.folder, *prepared))
        self.assertEqual([r['stage'] for r in rows], ['缺轨迹']*8)
        self.assertTrue(all('center_mm' not in r for r in rows))
        next(self.folder.glob('*.result')).unlink()
        with self.assertRaises(FileNotFoundError):
            list(audit(self.folder, *prepared))

    def test_explicit_pair_replays_a_non_default_tour_without_substitutions(self):
        pair = 'dual_steer-smac-dwb'
        trials = list(tasks(['reset', 'fwd', 'rev'], pair))
        self.assertEqual([sub for sub, *_ in trials], ['matrix', 'dual_steer-fwd', 'dual_steer-rev'])
        for _, model, preset, _ in trials:
            self.assertEqual((model, preset['planner'], preset['controller']), ('dual_steer', 'smac', 'dwb'))
        self.assertEqual(list(tasks(['rev'], 'mecanum-navfn-rpp')), [])

    def test_breaks_and_evidence_swaps(self):
        prepared = self.setup_audit('rev')
        rows = list(audit(self.folder, *prepared))
        self.assertEqual([r['outcome'] for r in rows], ['失败']+['未执行']*7)
        path = next(self.folder.glob('*.result'))
        data = json.loads(path.read_text())
        for change in [dict(passed=True), dict(key='other'), dict(name='A1'), dict(passed=1)]:
            path.write_text(json.dumps(data | change))
            with self.assertRaises(ValueError):
                list(audit(self.folder, *prepared))
        path.write_text(json.dumps(data))
        (self.folder/f'{self.label}-A1.json').write_text('{}')
        with self.assertRaisesRegex(ValueError, '不连续'):
            list(audit(self.folder, *prepared))

    def test_measure_body_centre_and_wrap(self):
        _, _, packet, model = self.setup_audit('reset')
        target = packet['stops'][0][1]
        base = model.base(Pose(*target))
        distance, angle = pose_error(model, [base.x+.001, base.y, base.yaw+math.tau], target)
        self.assertAlmostEqual(distance, 1.)
        self.assertAlmostEqual(angle, 0.)
        self.assertEqual(pose_error(model, None, target), (None, None))
        self.assertEqual(stage('Simulator missed heartbeat: 301 ms'), '心跳')
        self.assertEqual(stage('follow_path: 105'), '跟踪')

    def test_detour_only_considers_measured_mid_route_constrictions(self):
        from studio.site_detour import bottleneck
        from vehicle_core.course import Grid
        cells = bytearray([1]*10000)
        cells[50*100+54] = 101
        grid = Grid(100, 100, .1, [-5.,-5.,0.], bytes(cells))
        plan = [[0.,-2.], [0.,0.], [0.,2.]]
        observed = bottleneck(grid, .7, plan, [0., .1])
        self.assertAlmostEqual(observed['disk_lower_m'], .4, places=2)
        self.assertEqual(observed['avoid'], [-.2,-.2,.2,.2])
        self.assertIsNone(bottleneck(grid, .7, plan, [0.,1.9]))
        self.assertIsNone(bottleneck(grid, .7, plan, [-2.,0.]))
        self.assertIsNone(bottleneck(grid, .3, plan, [0.,0.]))

    def test_nearby_free_goal_does_not_require_a_machine_exit_on_reset(self):
        from studio.projects import Draft
        from studio.site_stations import site_stations
        template = self.store.template(next(iter(self.store.sources)))['draft']
        station = site_stations(self.store, template, closest=True)['rows'][0]
        draft = Draft.model_validate(dict(template.model_dump(), single_goal=False, entry_mm=80,
            precision_stop=True, stops=[dict(id='A1', goal_center_map=station['center'], gap_mm=150)]))
        from studio.rehearsal import compile_project
        _, data, _ = compile_project(self.store, draft)
        self.assertEqual(data['stops'][0][1], station['center'])
        self.assertNotIn('turn_rad', data['entries'][0])
        self.assertEqual(data['entries'][0]['gate'], self.store.check(draft)['stations'][0]['gate'])
