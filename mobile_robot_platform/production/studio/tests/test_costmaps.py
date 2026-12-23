import base64
import json
import tempfile
import time
import unittest
from array import array
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch

import httpx

from ros2_ws.src.mrp_bringup.mrp_bringup.costmaps import Costmaps, snapshot
from studio.costmaps import read_costmap
from studio.server import create_app


def grid(values):
    origin = NS(position=NS(x=-2., y=3.), orientation=NS(x=0., y=0., z=0., w=1.))
    return NS(header=NS(frame_id='map'), data=array('b', values),
              info=NS(width=len(values), height=1, resolution=.05, origin=origin))


class CostmapTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(dir='/tmp')
        self.addCleanup(tmp.cleanup)
        self.home = Path(tmp.name).resolve()
        self.root = self.home / 'runs'
        self.run = self.root / 'example'
        self.run.mkdir(parents=True)
        self.data = snapshot(grid([-1, 0, 100]), 'alpha', 123, time.time())

    def prepare(self, folder):
        (folder / 'case.json').write_text(json.dumps({'robot': 'alpha'}))
        (folder / 'costmap_local.json').write_text(json.dumps(self.data))

    def test_paired_scan_snapshot(self):
        from vehicle_core.model import load_model
        from vehicle_core.mounted_navigation import TOPICS
        from ros2_ws.src.mrp_bringup.mrp_bringup.costmaps import scan_snapshot
        spec=dict(model='differential',design=dict(low_front=True,low_rear=True,mounted_navigation=True))
        case=dict(vehicle=spec,vehicle_model=load_model(spec).snapshot(),robot='alpha')
        (self.run/'case.json').write_text(json.dumps(case))
        scans={topic:[float('nan'),float('inf'),1.25]*120 for topic in TOPICS.values()}
        data=scan_snapshot(scans,'alpha',123,time.time())
        path=self.run/'costmap_scans.json'
        path.write_text(json.dumps(data,allow_nan=False))
        result=read_costmap(self.root,'example','scans')
        self.assertEqual(result['status'],'live')
        self.assertEqual(result['scans']['scan_low_front'][:3],[-1,None,1.25])
        (self.run/'halt.json').write_text('{}')
        self.assertEqual(read_costmap(self.root,'example','scans')['status'],'stale')
        del data['scans']['scan_low_rear']
        path.write_text(json.dumps(data))
        with self.assertRaises(ValueError):
            read_costmap(self.root,'example','scans')

    def test_peak_and_unknown_and_edge(self):
        result = snapshot(grid([-1, -1, 0, 100] + [0]*380 + [99]), 'alpha', 1, 1)
        self.assertEqual(result['step'], 2)
        self.assertEqual(base64.b64decode(result['cells']), bytes([255, 100]+[0]*190+[99]))
        with self.assertRaises(ValueError):
            snapshot(grid([101]), 'alpha', 1, 1)

    def test_throttle_reset_and_bounds(self):
        with patch('threading.Thread.start'):
            writer = Costmaps()
        for stamp, layer in enumerate(('local', 'local', 'global'), 1):
            writer.submit(layer, self.run, 'alpha', stamp, grid([0]))
        self.assertEqual(writer.pending.qsize(), 2)
        old = writer.pending.get()
        writer.reset()
        writer.submit('local', self.run / 'next', 'alpha', 2, grid([1]))
        self.assertEqual(writer.pending.get()[1], 'global')
        new = writer.pending.get()
        self.assertIsNot(old[0], new[0])
        self.assertEqual(new[2], self.run / 'next')

    def test_background_writer_and_batch(self):
        (self.run / 'batch.json').write_text('[{"run":"r00001"}]')
        folder = self.run / 'r00001'
        folder.mkdir()
        (folder / 'case.json').write_text('{"robot":"alpha"}')
        writer = Costmaps()
        self.addCleanup(writer.close)
        writer.submit('global', folder, 'alpha', 123, grid([-1, 98, 100]))
        deadline = time.monotonic() + 2
        while not (folder / 'costmap_global.json').exists() and time.monotonic() < deadline:
            time.sleep(.01)
        result = read_costmap(self.root, 'example', 'global', 'r00001')
        self.assertEqual(result['status'], 'live')
        self.assertEqual(base64.b64decode(result['cells']), bytes([255, 98, 100]))
        self.assertFalse((self.run / 'costmap_global.json').exists())

    async def test_endpoint(self):
        self.prepare(self.run)
        app = create_app(self.home, self.root)
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app), base_url='http://127.0.0.1') as c:
            url = '/api/costmaps/example/'
            self.assertEqual((await c.get(url+'local')).status_code, 403)
            c.headers['X-MRP-Studio'] = '1'
            response = await c.get(url+'local')
            self.assertEqual(response.json()['status'], 'live')
            self.assertEqual(response.headers['cache-control'], 'no-store')
            self.assertEqual((await c.get(url+'global')).json()['status'], 'waiting')
            self.assertEqual((await c.get(url+'other')).status_code, 422)
            self.assertEqual((await c.get(url+'local?robot=beta')).status_code, 422)
            self.data['received'] -= 10
            self.prepare(self.run)
            self.assertEqual((await c.get(url+'local')).json()['status'], 'stale')

    def test_mission_fleet_and_paths(self):
        (self.run / 'mission.json').write_text('{"rounds":[{"run":"leg0001"}]}')
        leg = self.run / 'leg0001'
        (leg / 'alpha').mkdir(parents=True)
        (leg / 'fleet.json').write_text('{"alpha":{},"beta":{}}')
        self.prepare(leg / 'alpha')
        (leg / 'beta').symlink_to(leg / 'alpha')
        self.assertEqual(read_costmap(self.root, 'example', 'local', 'leg0001', 'alpha')['robot'], 'alpha')
        for member, robot in [('leg0002', 'alpha'), ('leg0001', '../alpha'), ('leg0001', 'beta')]:
            with self.assertRaises(ValueError):
                read_costmap(self.root, 'example', 'local', member, robot)

    def test_reject_unsafe_or_invalid_snapshots(self):
        self.assertEqual(read_costmap(self.root, 'example', 'local')['status'], 'unsupported')
        self.prepare(self.run)
        path = self.run / 'costmap_local.json'
        for data in ['x'*200001, json.dumps(dict(self.data, cells='AA==')), json.dumps(dict(self.data, width=0))]:
            path.write_text(data)
            with self.assertRaises(ValueError):
                read_costmap(self.root, 'example', 'local')
        path.unlink()
        path.symlink_to(self.run / 'case.json')
        self.assertEqual(read_costmap(self.root, 'example', 'local')['status'], 'waiting')
        with self.assertRaises(ValueError):
            read_costmap(self.root, '..', 'local')
