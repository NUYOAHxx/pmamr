"""Studio fleet tour API, using real site compilation and CPU-only evidence."""
import json
import math
import sys
import tempfile
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from unittest import TestCase
from unittest.mock import patch

from fastapi.testclient import TestClient

from studio import fleet_tour as ft
from studio.fleet_tour_api import FleetTours, prepare
from studio.server import create_app
from studio.tests.test_fleet_tour import interlocked_worker, simulated_worker

URL = '/api/fleet-tour'
TUNING = {'profile': {'model': 'mecanum', 'controller': 'mppi', 'planner': 'navfn',
                      'speed': 1.2, 'size': [840, 510, 612]}, 'fields': ['mppi_goal_weight']}


class FleetTourApi(TestCase):
    def setUp(self):
        self.home = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.store = ft.Projects(self.home, self.home/'runs', [ft.SITE])
        self.enterContext(patch.object(ft, 'TemporaryDirectory', lambda **kw: tempfile.TemporaryDirectory(dir=self.home)))
        self.command = self.enterContext(patch('studio.fleet_tour_api.command', side_effect=AssertionError('no ROS')))
        self.enterContext(patch('studio.server.FAB', ft.SITE))
        self.api = self.enterContext(TestClient(create_app(self.home, self.store.runs),
            base_url='http://127.0.0.1', headers={'X-MRP-Studio': '1'}))

    def draft(self, scenario='patrol'):
        return ft.example(self.store, scenario).model_dump(mode='json')

    def request(self, scenario='patrol'):
        draft = self.draft(scenario)
        preview = self.api.post(URL+'/preview', json=draft).raise_for_status().json()
        self.assertEqual(len(preview['legs']), 5 if scenario == 'supply' else 3)
        self.assertEqual(preview['simulated'], scenario == 'supply')
        return {'draft': draft, 'key': preview['key'], 'simulate_receipts': preview['simulated']}

    def wait(self, check=lambda job: not job['busy']):
        deadline = time.monotonic()+8
        while time.monotonic() < deadline:
            status = self.api.get(URL).raise_for_status().json()
            if check(status):
                return status
            time.sleep(.02)
        self.fail(str(status))

    def test_patrol_and_simulated_retreat_use_verified_stops(self):
        for scenario, worker, legs in [('patrol', simulated_worker, 3), ('supply', interlocked_worker, 6)]:
            body = self.request(scenario)
            with patch.object(FleetTours, 'run_leg', side_effect=worker):
                started = self.api.post(URL, json=body)
                self.assertEqual(started.status_code, 202, started.text)
                job = self.wait()
            self.assertEqual(job['state'], 'finished', job)
            self.assertEqual(job['key'], body['key'])
            self.assertEqual(len(job['rows']), legs)
            root = self.home/'fleet-tours'/job['id']
            self.assertEqual(ft.verify_tour(self.store, root)['events_sha256'], job['events_sha256'])
            for row in job['rows']:
                for car in row['cars']:
                    if car['visit']:
                        p = car['precision']
                        self.assertLessEqual(p['center_error_m'], .00001)
                        self.assertLessEqual(abs(p['yaw_error_rad']), math.radians(.01))
                        self.assertGreaterEqual(p['hold_s'], .5)
            if scenario == 'supply':
                self.assertTrue(job['simulated'])
                self.assertEqual(len(job['confirmations']), 7)
                self.assertEqual((job['clear'], job['recheck_clear']), ('measured', 'measured'))
                self.assertEqual((job['blocked'], job['retreat']), (5, 'spare'))
                self.assertEqual([r['leg'] for r in job['rows']], [1, 2, 3, 4, 6, 7])
        self.assertFalse(self.store.list())
        self.assertFalse(list(self.store.runs.iterdir()))
        self.assertFalse(self.api.get('/api/planar/history').json())

    def test_origin_inputs_permissions_and_stale_key(self):
        patrol = self.request()
        draft = patrol['draft']
        for headers in [{'X-MRP-Studio': ''}, {'Origin': 'http://localhost:1234'}]:
            for path in [URL, URL+'/preview', URL+'/stop']:
                self.assertEqual(self.api.post(path, json=patrol, headers=headers).status_code, 403)
            self.assertEqual(self.api.get(URL, headers=headers).status_code, 403)
        for extra in [{'domain': 87}, {'out': '../runs'}, {'simulate_receipts': True}, {'operator': True}]:
            self.assertEqual(self.api.post(URL, json=patrol | extra).status_code, 422)
        for invalid in [{'source': 'unknown'}, {'static_clearance_m': .099}, {'static_clearance_m': .101},
                        {'fleet_plan': draft['fleet_plan'] | {'precision_stop': False}},
                        {'fleet_plan': draft['fleet_plan'] | {'dispatch': 'async'}}]:
            self.assertEqual(self.api.post(URL, json=patrol | {'draft': draft | invalid}).status_code, 422)
        self.assertEqual(self.api.post(URL, json=patrol | {'key': '0'*64}).status_code, 409)
        supply = self.request('supply')
        del supply['simulate_receipts']
        for patch_body in [{}, {'simulate_receipts': False}, {'simulate_receipts': 'true'}, {'simulate_receipts': 1}]:
            self.assertEqual(self.api.post(URL, json=supply | patch_body).status_code, 422)
        self.assertFalse((self.home/'fleet-tours').exists())
        (self.home/'fleet-tours').symlink_to(self.store.runs, target_is_directory=True)
        self.assertEqual(self.api.post(URL, json=patrol).status_code, 422)
        self.command.assert_not_called()

    def test_racing_starts_freeze_one_draft(self):
        body = self.request()
        edited = body['draft'] | {'name': '编辑后的草稿'}
        self.assertEqual(self.api.post(URL, json=body | {'draft': edited}).status_code, 409)
        barrier = threading.Barrier(2)
        release = threading.Event()

        def simultaneous(store, draft):
            compiled = prepare(store, draft)
            barrier.wait(5)
            return compiled

        def worker(folder, project, domain):
            release.wait(5)
            simulated_worker(folder, project, domain)

        with patch('studio.fleet_tour_api.prepare', side_effect=simultaneous), patch.object(
                FleetTours, 'run_leg', side_effect=worker), ThreadPoolExecutor(2) as pool:
            try:
                calls = [pool.submit(self.api.post, URL, json=body) for _ in range(2)]
                self.assertEqual(sorted(c.result().status_code for c in calls), [202, 409])
                running = self.wait(lambda job: job.get('leg') == 1)
                self.assertEqual(running['rows'], [])
            finally:
                release.set()
            job = self.wait()
        self.assertEqual((job['state'], job['name']), ('finished', body['draft']['name']))
        self.assertEqual(len(list((self.home/'fleet-tours').iterdir())), 1)

    def test_eof_cancel_is_job_scoped_and_shares_slot(self):
        body = self.request()
        ready = self.home/'received'
        self.command.side_effect = None
        self.command.return_value = [sys.executable, '-B', '-c',
            'import sys,pathlib; pathlib.Path(sys.argv[1]).write_text(sys.stdin.readline()); sys.stdin.read()', str(ready)]
        with patch('studio.planar.Lab.run'), patch('studio.tuning_lab.TuningLab.execute'):
            started = self.api.post(URL, json=body).raise_for_status().json()
            self.wait(lambda job: job.get('leg') == 1 and ready.exists() and ready.stat().st_size > 0)
            packet = json.loads(ready.read_text())
            self.assertEqual(packet['settings']['clearance_m']['static'], .1)
            self.assertTrue(all(m['precision_stop'] for m in packet['members']))
            self.assertEqual(self.api.post(URL, json=body).status_code, 409)
            self.assertEqual(self.api.post('/api/navigation-tuning', json=TUNING).status_code, 409)
            draft = self.store.template(body['draft']['source'])['draft'].model_dump(mode='json')
            key = self.api.post('/api/planar/preview', json=draft).raise_for_status().json()['key']
            self.assertEqual(self.api.post('/api/planar/project', json={'draft': draft, 'key': key}).status_code, 409)
            self.assertEqual(self.api.post(URL+'/stop', json={'id': '0'*32}).status_code, 409)
            self.api.post('/api/planar/stop')
            self.assertEqual(self.api.get(URL).json()['state'], 'running')
            self.assertEqual(self.api.post(URL+'/stop', json={'id': started['id']}).json()['state'], 'stopping')
            cancelled = self.wait()
            self.assertEqual((cancelled['state'], cancelled['not_executed']), ('cancelled', [2, 3]))
            self.command.assert_called_once()
        release = threading.Event()
        with patch('studio.tuning_lab.TuningLab.execute', side_effect=lambda *_: release.wait(5)):
            try:
                self.api.post('/api/navigation-tuning', json=TUNING).raise_for_status()
                self.assertEqual(self.api.post(URL, json=body).status_code, 409)
            finally:
                release.set()
            self.wait()

    def test_error_stops_at_bad_leg_without_claiming_success(self):
        def worker(folder, project, domain):
            if project['fleet_tour']['leg'] == 2:
                (folder/'exit.txt').write_text('1')
            else:
                simulated_worker(folder, project, domain)

        with patch.object(FleetTours, 'run_leg', side_effect=worker) as run:
            self.api.post(URL, json=self.request()).raise_for_status()
            job = self.wait()
            self.assertEqual((job['state'], job['leg'], len(job['rows']), run.call_count), ('error', 2, 1, 2))
            self.assertIn('leg0002', job['error'])
            self.assertEqual(job['not_executed'], [3])
            self.assertNotIn('events_sha256', job)
