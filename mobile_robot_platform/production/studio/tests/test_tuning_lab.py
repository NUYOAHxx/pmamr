import io
import json
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from fastapi import FastAPI, HTTPException
from fastapi.testclient import TestClient

from studio.navigation_tuning import better_candidate, decision, site_regressions
from studio.planar import Lab, Trial
from studio.projects import FAB, SITE
from studio.tuning_lab import Screening, TuningLab


class TuningTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.home = Path(tmp.name)
        self.planar = Lab(self.home)
        self.app = FastAPI()
        self.lab = self.planar.tuning_lab = TuningLab(self.app, self.planar)
        self.addCleanup(self.planar.close)
        self.profile = dict(model='mecanum', controller='mppi', planner='navfn',
                            speed=1.2, size=[840, 510, 612])
        self.fields = ['mppi_goal_weight', 'mppi_goal_angle_weight']
        self.request = Screening(profile=self.profile, fields=self.fields)

    def test_owned_fields_only_and_no_project_overrides(self):
        self.request.inputs()
        for fields in [[], ['goal_xy_m'], ['travel_mode'], ['mppi_axis_weight', *self.fields],
                       [*self.fields, self.fields[0]], ['minimum_turning_radius'], ['dwb_path_dist_scale']]:
            with self.subTest(fields=fields), self.assertRaises(ValueError):
                Screening(profile=self.profile, fields=fields).inputs()
        for change in [{'nav_tuning': {'goal_xy_m': .1}}, {'vehicle_source': 'supplier'},
                       {'design_physics': {'mass': 200}}, {'size': [0, 500, 612]}]:
            with self.subTest(change=change), self.assertRaises(ValueError):
                Screening(profile={**self.profile, **change}, fields=self.fields).inputs()
        with TestClient(self.app) as api:
            self.assertEqual(api.post('/api/navigation-tuning', json={
                'profile': self.profile, 'fields': self.fields, 'scene': 'arbitrary'}).status_code, 422)
            self.assertEqual(api.post('/api/navigation-tuning', json={**self.request.model_dump(mode='json'),
                                                                     'domain': 17}).status_code, 422)
            self.assertEqual(api.get('/api/navigation-tuning').json()['state'], 'idle')
        self.assertFalse(self.lab.root.exists())

    def test_request_selects_isolated_store_and_persists_actual_scene(self):
        with TestClient(self.app) as api, patch('studio.tuning_lab.run', return_value={
                'error': 'no readback', 'selected': None}) as run:
            for options, scene, path in [({}, 'site', SITE), ({'scene': 'fab'}, 'fab', FAB)]:
                result = api.post('/api/navigation-tuning', json={
                    'profile': self.profile, 'fields': self.fields, **options})
                self.assertEqual(result.status_code, 200)
                self.planar.thread.join(4)
                args, _, _, store = run.call_args.args
                self.assertEqual(args.scene, scene)
                self.assertEqual([p for p, _ in store.sources.values()], [path])
                saved = json.loads((self.lab.root/'latest.json').read_text())
                self.assertEqual(saved['request']['scene'], scene)

    def test_paired_screen_adds_only_cartesian_neighbors_and_keeps_original(self):
        from studio.navigation_tuning import variations
        from vehicle_core.model import MODELS
        request = Screening(profile=self.profile, fields=self.fields, joint=True, robust=True)
        base, _ = request.inputs()
        original = dict(base['nav_tuning'])
        baseline = dict(zip(self.fields, (35., 7.), strict=True))
        variants = list(variations(base, MODELS['mecanum'], self.fields, baseline, joint=True))
        self.assertEqual(len(variants), 8)
        self.assertEqual({tuple(v.values()) for s, v in variants if len(v) == 2},
                         {(28.,5.6),(28.,8.4),(42.,5.6),(42.,8.4)})
        for strategy, changes in variants:
            self.assertEqual(strategy['nav_tuning'], original | changes)
            self.assertEqual(strategy['precision_stop'], base['precision_stop'])
        self.assertEqual(base['nav_tuning'], original)
        for fields in (self.fields[:1], [*self.fields, 'mppi_temperature']):
            with self.assertRaises(ValueError):
                Screening(profile=self.profile, fields=fields, joint=True).inputs()

    def test_cancel_closes_worker_and_excludes_planar_previews(self):
        ready = threading.Event()
        resume = threading.Event()
        stream = io.StringIO()

        def fake(args, base, vehicle, store, *, progress, on_worker):
            progress(dict(stage='screen', site='open', changes={}, repeat=1))
            on_worker(SimpleNamespace(stdin=stream, poll=lambda: None))
            ready.set()
            resume.wait(4)
            progress(dict(eligible=True))
            raise AssertionError('cancelled trial must not finish')

        with patch('studio.tuning_lab.run', side_effect=fake):
            with TestClient(self.app) as api:
                try:
                    request = self.request.model_dump(mode='json')
                    self.assertEqual(api.post('/api/navigation-tuning', json=request).json()['state'], 'running')
                    self.assertTrue(ready.wait(3))
                    self.assertEqual(api.post('/api/navigation-tuning', json=request).status_code, 409)
                    with self.assertRaises(HTTPException) as busy:
                        self.planar.start(Trial(model='mecanum', planner='navfn', controller='mppi', scene='straight'))
                    self.assertEqual(busy.exception.status_code, 409)
                    self.assertEqual(api.post('/api/navigation-tuning/stop').json()['state'], 'stopping')
                    self.assertTrue(stream.closed)
                finally:
                    resume.set()
                    self.planar.thread.join(3)
        self.assertEqual(self.lab.get()['state'], 'cancelled')
        self.assertEqual(self.lab.get()['rows'], [])
        self.assertFalse(self.planar.root.exists())

    def test_restore_only_a_finished_report_without_resuming_work(self):
        def fake(args, base, vehicle, store, *, progress, on_worker):
            progress(dict(stage='screen', eligible=False, site='open', failures=['no readback']))
            return dict(error='no baseline readback', selected=None)

        with patch('studio.tuning_lab.run', side_effect=fake) as run:
            self.lab.start(self.request)
            self.planar.thread.join(4)
            self.assertEqual(run.call_args.args[0].fields, self.fields)
            self.assertEqual(self.lab.get()['summary']['decision'], 'incomplete')
            restored = TuningLab(FastAPI(), Lab(self.home))
            self.assertEqual(restored.get(), self.lab.get())
            self.assertIsNone(restored.lab.thread)
            latest = self.lab.root / 'latest.json'
            legacy = json.loads(latest.read_text())
            legacy['request'].pop('scene')
            latest.write_text(json.dumps(legacy))
            self.assertEqual(TuningLab(FastAPI(), Lab(self.home)).get()['request']['scene'], 'fab')
            for invalid in ['{', '[]', json.dumps(dict(self.lab.get(), state='running'))]:
                (self.lab.root / 'latest.json').write_text(invalid)
                self.assertEqual(TuningLab(FastAPI(), Lab(self.home)).get()['state'], 'idle')
            self.assertEqual(run.call_count, 1)

    def test_group_improvement_cannot_mask_regression_on_an_easier_goal(self):
        def report(index, near, open_point):
            return dict(index=index, metrics={'center_mm': max(near, open_point)},
                        by_site={'near': {'center_mm': near}, 'open': {'center_mm': open_point}})

        old = report(0, 100, 10)
        candidate = report(1, 80, 15)
        candidate['site_regressions'] = site_regressions(old['by_site'], candidate['by_site'])
        self.assertEqual(candidate['site_regressions'], {'open': ['center_mm']})
        self.assertFalse(better_candidate(old, candidate))
        better = report(1, 80, 10)
        self.assertTrue(better_candidate(old, better))
        self.assertFalse(better_candidate(old, dict(better, by_site={'near': {'center_mm': 80}})))
        self.assertFalse(better_candidate(old, dict(better, by_site=dict(better['by_site'], open=None))))
        summary = dict(selected=1, candidates=[old, better], checks=[old, candidate],
                       validation_passed=True, recommended=None)
        self.assertEqual(decision(summary), ('tradeoff', ['center_mm']))

    def test_no_recommendation_for_failed_baseline_or_regressions(self):
        before = dict(index=0, metrics={'yaw_deg': 1., 'center_mm': 3.})
        after = dict(index=1, metrics={'yaw_deg': .5, 'center_mm': 4.})
        incomplete = dict(index=0, metrics=None)
        report = dict(selected=1, candidates=[before, after], checks=[before, after],
                      recommended=None, validation_passed=True)
        self.assertEqual(decision(report), ('tradeoff', ['center_mm']))
        self.assertEqual(decision(dict(report, candidates=[incomplete, after]))[0], 'baseline_failed')
        self.assertEqual(decision(dict(report, validation_passed=False, checks=[incomplete, after]))[0], 'baseline_failed')
        self.assertEqual(decision(dict(report, validation_passed=False, checks=[before, incomplete]))[0], 'validation_failed')
        self.assertEqual(decision(dict(report, selected=0))[0], 'baseline')
        self.assertEqual(decision(dict(report, selected=None))[0], 'screen_failed')
