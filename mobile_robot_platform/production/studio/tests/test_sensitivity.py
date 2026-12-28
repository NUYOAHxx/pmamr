from asyncio import to_thread
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import httpx

from studio.sensitivity import analyze
from studio.server import create_app
from studio.projects import FAB
from vehicle_core.course import digest, write_json


def load(path):
    return json.loads(path.read_text())


def finish(root, row, *, passed=True, seconds=1, clearance=120, reference=None):
    folder = root / row['run']
    samples = [dict(phase='nav', xyz=[x, 0, 0], xyzw=[0, 0, 0, 1], stamp_ns=i * seconds * 10**9,
                    measured_vxyw=[v, 0, 0]) for i, (x, v) in enumerate([(0, 0), (1, 1), (.5, -.5)])]
    raw = folder / 'raw_gt.jsonl'
    raw.write_text(''.join(json.dumps(sample) + '\n' for sample in samples))
    status = 'passed' if passed else 'failed'
    diagnostics = dict(min_clearance_mm=clearance, plan_messages=99)
    if reference is not None:
        diagnostics['reference_path'] = reference
    write_json(folder / 'evaluation.json', dict(status=status, case_sha256=digest(folder / 'case.json'),
               raw_sha256=digest(raw), arrival={'faces': {}}, position_error_mm=100, diagnostics=diagnostics))
    write_json(folder / 'evaluated.json', dict(manifest=row['manifest'], status=status,
               evaluation=digest(folder / 'evaluation.json')))


class SensitivityTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name).resolve()
        self.rows = []
        for variant, value in [('A', .1), ('B', .2)]:
            for repeat in [1, 2]:
                self.add(variant, value, repeat)

    def add(self, variant, value, repeat, *, model='differential', start=0, **extra):
        run = f'r{len(self.rows)+1:05d}'
        folder = self.root / run
        folder.mkdir()
        nav = dict(planner='navfn', controller='dwb')
        options = dict(tolerance=value, **extra)
        row = dict(run=run, variant=variant, model=model, load_profile='empty', repeat=repeat,
                   target='goal', nav_tuning=options, **nav)
        write_json(folder / 'case.json', dict(nav_tuning=options, navigation=nav, start=start,
                   vehicle=dict(model=model), vehicle_model=dict(center_x=0, center_y=0),
                   comparison=dict(variant=variant, load_profile='empty', repeat=repeat, target=dict(id='goal'))))
        write_json(folder / 'manifest.json', dict(inputs_sha256={}, tree_sha256='tree', map_data_sha256='map',
                   case_sha256=digest(folder / 'case.json')))
        row['manifest'] = digest(folder / 'manifest.json')
        self.rows.append(row)
        write_json(self.root / 'batch.json', self.rows)
        finish(self.root, row)

    def test_reference_coverage_derivatives_and_paired_outcomes(self):
        for i, row in enumerate(self.rows):
            finish(self.root, row, passed=i != 3, seconds=i+1,
                   reference=dict(max_lateral_error_m=i / 10, replans=i) if i < 3 else None)
        group, = analyze(self.root)['groups']
        self.assertEqual(group['parameter'], 'tolerance')
        self.assertEqual(group['recommended_variant'], 'A')
        a, b = [v['metrics'] for v in group['variants']]
        self.assertEqual((a['mean_time_s'], a['worst_time_s'], a['path_length_m']), (3, 4, 1.5))
        self.assertEqual((a['reversals'], a['max_acceleration_mps2'], a['max_jerk_mps3']), (2, 1, 1.5))
        self.assertAlmostEqual(a['speed_std_mps'], (1 / 6) ** .5)
        self.assertEqual((a['max_lateral_error_m'], a['replans'], a['min_clearance_m']), (.1, 1, .12))
        self.assertEqual((b['max_lateral_error_m'], b['replans']), (None, None))
        self.assertEqual((b['success_rate'], b['mean_time_s']), (.5, 6))
        self.assertEqual(group['sensitivity']['success_rate'], .5)
        self.assertIsNone(group['sensitivity']['mean_time_s'])
        self.assertIsNone(group['sensitivity']['replans'])

    def test_matching_all_frozen_inputs_and_repeats(self):
        for i in (1, 2):
            self.add('other chassis', .3, i, model='mecanum')
            self.add('other route', .4, i, start=1)
            self.add('two changes', .5, i, vx_samples=10)
        self.add('partial', .6, 1)
        group, = analyze(self.root)['groups']
        self.assertEqual([v['variant'] for v in group['variants']], ['A', 'B'])
        self.assertIsNone(group['recommended_variant'])
        self.assertIsNone(group['variants'][0]['metrics']['max_lateral_error_m'])
        self.assertIsNone(group['variants'][0]['metrics']['replans'])

    def test_tampered_or_missing_evidence_excludes_whole_variant(self):
        for name in ('manifest.json', 'case.json', 'evaluation.json', 'evaluated.json', 'raw_gt.jsonl'):
            with self.subTest(name=name):
                path = self.root / 'r00001' / name
                data = path.read_bytes()
                path.write_bytes(b'{}')
                self.assertFalse(analyze(self.root)['available'])
                path.write_bytes(data)
        with patch('studio.sensitivity._MAX_TRACE', 1):
            self.assertFalse(analyze(self.root)['available'])
        with patch('studio.sensitivity._MAX_BYTES', 1):
            self.assertFalse(analyze(self.root)['available'])
        self.rows[0]['previous_run'] = 'r00020'
        write_json(self.root / 'batch.json', self.rows)
        self.assertFalse(analyze(self.root)['available'])

    def test_symlinks_and_path_traversal(self):
        path = self.root / 'r00001' / 'raw_gt.jsonl'
        path.rename(self.root / 'real')
        path.symlink_to(self.root / 'real')
        self.assertFalse(analyze(self.root)['available'])
        path.unlink()
        (self.root / 'real').rename(path)
        path.parent.rename(self.root / 'elsewhere')
        path.parent.symlink_to(self.root / 'elsewhere')
        self.assertFalse(analyze(self.root)['available'])
        self.rows[0]['run'] = '../elsewhere'
        write_json(self.root / 'batch.json', self.rows)
        with self.assertRaises(ValueError):
            analyze(self.root)


class ApiTests(unittest.IsolatedAsyncioTestCase):
    async def test_frozen_studio_sweep(self):
        with tempfile.TemporaryDirectory(dir='/tmp') as tmp:
            home = await to_thread(Path(tmp).resolve)
            app = create_app(home, home / 'runs', [FAB])
            async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url='http://127.0.0.1',
                                         headers={'X-MRP-Studio': '1'}) as client:
                draft = (await client.get('/api/start')).raise_for_status().json()['templates'][0]['draft']
                plan = dict(all=False, nav=False, axes=[[0, 0, 1]]*3, sweep=dict(key='rpp_time_s', values=[1.1, 1.7]))
                drafts = [dict(draft, model='differential', controller='rpp', matrix_plan=plan,
                               nav_tuning=dict(rpp_time_s=x)) for x in [1.1, 1.7]]
                batch = (await client.post('/api/matrix', json=dict(drafts=drafts, screen=False))).raise_for_status().json()
                root = home / 'runs' / batch['id']
                url = f"/api/runs/0/{batch['id']}?sensitivity=true"
                self.assertFalse((await client.get(url)).raise_for_status().json()['available'])
                for i, row in enumerate(load(root / 'batch.json')):
                    finish(root, row, seconds=i+1, clearance=100 + 40*i)
                report = (await client.get(url)).raise_for_status().json()
                self.assertTrue(report['available'], report)
                group, = report['groups']
                self.assertEqual(group['recommended_variant'], 'V002')
                self.assertEqual(group['sensitivity']['mean_time_s'], 2)
                self.assertEqual([v['value'] for v in group['variants']], [1.1, 1.7])
