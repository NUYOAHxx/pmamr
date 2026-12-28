import asyncio
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch, MagicMock

import httpx
import numpy as np
from fastapi import HTTPException
from pxr import Usd, UsdGeom

from studio.history import timeline
from studio.native_views import NativeViews
from studio.scheduler import Scheduler
from studio.server import create_app


class Runtime(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory(dir='/tmp')
        self.addCleanup(tmp.cleanup)
        self.home = Path(tmp.name).resolve()
        self.store = SimpleNamespace(db=self.home/'studio.sqlite3', runs=self.home/'runs')
        for name in ['one', 'two']:
            folder = self.store.runs/name
            folder.mkdir(parents=True)
            (folder/'manifest.json').write_text('{}')
        self.queue = Scheduler(self.store)
        self.state = self.queue.edit(0, ['one', 'two'])
        self.kit = dict(online=True, auto_ros=True, session='abc', controlled=True, started=True,
                        run='one', token='a'*32, timeline='playing')
        self.queue.acknowledge(self.state, SimpleNamespace(action='play', run='one', chain=True), self.kit)
        self.send = Mock()

    def finish(self, status='passed'):
        self.kit.update(controlled=False, started=False, timeline='stopped')
        (self.store.runs/'one'/'evaluation.json').write_text(json.dumps(dict(status=status)))

    def test_recovery_and_single_submission(self):
        queue = Scheduler(self.store)
        queue.tick(lambda: self.kit, self.send)
        self.send.assert_not_called()
        self.finish()
        queue.tick(lambda: self.kit, self.send)
        self.assertEqual(queue.get()['ids'], ['two'])
        self.assertEqual(queue.get()['phase'], 'mounting')
        queue = Scheduler(self.store)
        queue.tick(lambda: self.kit, self.send)
        self.assertEqual(queue.get()['phase'], 'paused')
        self.send.assert_called_once_with('two', 'a'*32)

    def test_late_verdict_and_ready(self):
        self.kit.update(controlled=False, started=False, timeline='stopped')
        (self.store.runs/'one'/'isaac_result.json').write_text('{}')
        self.queue.tick(lambda: self.kit, self.send)
        self.assertEqual(self.queue.get()['phase'], 'evaluating')
        self.finish()
        self.queue.tick(lambda: self.kit, self.send)
        self.kit.update(run='two', controlled=True)
        self.queue.tick(lambda: self.kit, self.send)
        self.assertEqual(self.queue.get()['phase'], 'ready')
        self.send.assert_called_once()

    def test_failure_and_busy_edit(self):
        with self.assertRaises(HTTPException):
            self.queue.edit(self.queue.get()['revision'], [])
        self.finish('failed')
        self.queue.tick(lambda: self.kit, self.send)
        self.send.assert_not_called()
        self.assertEqual(self.queue.get()['phase'], 'paused')

    def test_changed_session(self):
        self.finish()
        self.queue.tick(lambda: dict(self.kit, session='other'), self.send)
        self.send.assert_not_called()
        self.assertEqual(self.queue.get()['phase'], 'paused')

    def test_pause_and_conflict(self):
        self.queue.edit(self.queue.get()['revision'], None)
        with self.assertRaises(HTTPException):
            self.queue.edit(self.state['revision'], ['two'])
        self.finish()
        self.queue.tick(lambda: self.kit, self.send)
        self.send.assert_not_called()

    def test_real_intervals(self):
        rows = [dict(stamp_ns=t*10**9, phase='nav', visit=1, wait_reason='peer' if 5<=t<9 else '',
                     collision_count=int(t>=9)) for t in (3,4,5,7,9,10)]
        log = self.home/'raw_gt.jsonl'
        log.write_text(''.join(json.dumps(row)+chr(10) for row in rows))
        spans = timeline(self.home)
        self.assertEqual([(s['start'],s['end']) for s in spans], [(3,5),(5,9),(9,10)])
        self.assertEqual(spans[1]['kind'], 'wait')
        self.assertEqual(spans[2]['hits'], 1)
        self.assertIn('第 2 段', spans[0]['label'])
        with log.open('a') as f:
            f.write(json.dumps(rows[0]))
        with self.assertRaises(ValueError):
            timeline(self.home)

    def test_independent_rgb_and_release(self):
        stage = Usd.Stage.CreateInMemory()
        for path in ('/Front','/Top'):
            UsdGeom.Camera.Define(stage, path)
        views = NativeViews()
        keys = [c['id'] for c in views.catalog(stage, [])]
        rep = MagicMock()
        products, annotators = [Mock(path=p) for p in ('a','b')], [Mock(),Mock()]
        rep.create.render_product.side_effect = products
        rep.AnnotatorRegistry.get_annotator.side_effect = annotators
        omni = MagicMock()
        omni.replicator.core = rep
        with patch.dict('sys.modules', {'omni':omni,'omni.replicator':omni.replicator,'omni.replicator.core':rep}):
            for i, key in enumerate(keys):
                self.assertFalse(views.frame(stage,key,self.home)['ready'])
                annotators[i].get_data.return_value = np.full((360,640,4), i, dtype=np.uint8)
                self.assertTrue(views.frame(stage,key,self.home)['ready'])
                raw = self.home/'rgb'
                self.assertEqual(raw.read_bytes(), bytes([i])*(640*360*3))
                raw.unlink()
            with patch('studio.native_views.monotonic', return_value=1e12):
                views.expire(stage)
        for product, anno in zip(products, annotators, strict=True):
            anno.detach.assert_called_once_with([product.path])
            product.destroy.assert_called_once()
        with self.assertRaises(ValueError):
            views.frame(stage,'other',self.home)


class RuntimeApi(unittest.IsolatedAsyncioTestCase):
    async def test_camera_and_timeline_http(self):
        with TemporaryDirectory(dir='/tmp') as tmp:
            home = await asyncio.to_thread(Path(tmp).resolve)
            runs = home/'runs'
            app = create_app(home,runs)
            root = runs/'fleet'
            member = root/'robot01'
            member.mkdir(parents=True)
            (root/'fleet.json').write_text('{"robot01":"hash"}')
            (member/'raw_gt.jsonl').write_text('{"stamp_ns":1500000000,"phase":"nav"}')
            key = 'f'*32
            def rpc(parent, action, run='', token=''):
                if action == 'cameras':
                    return {'cameras':[{'id':key, 'path':'/Follow'}]}
                self.assertEqual((action,run), ('camera_rgb',key))
                (parent/('.view-'+token)/'rgb').write_bytes(bytes([120])*(640*360*3))
                return {'ready':True}
            with patch('studio.server.rpc',side_effect=rpc):
                async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app),base_url='http://localhost',headers={'X-MRP-Studio':'1'}) as c:
                    self.assertEqual((await c.get('/api/cameras')).json()[0]['id'],key)
                    image = (await c.get('/api/cameras/'+key)).raise_for_status()
                    self.assertEqual(image.headers['content-type'],'image/jpeg')
                    self.assertTrue(image.content.startswith(bytes([255,216])))
                    self.assertFalse(list(runs.glob('.view-*')))
                    self.assertEqual((await c.get('/api/cameras/wrong')).status_code,404)
                    url = '/api/runs/0/fleet?timeline=true&member='
                    self.assertEqual((await c.get(url+'robot01')).json()[0]['start'],1.5)
                    self.assertEqual((await c.get(url+'robot02')).status_code,422)

    async def test_persisted_queue_api_and_worker(self):
        with TemporaryDirectory(dir='/tmp') as tmp:
            home = await asyncio.to_thread(Path(tmp).resolve)
            runs = home/'runs'
            app = create_app(home,runs)
            for name in ('one','two'):
                (runs/name).mkdir()
                (runs/name/'manifest.json').write_text('{}')
            state = dict(online=True, auto_ros=True, controlled=True, started=True,
                         run='one', token='a'*32, session='kit')
            def rpc(parent, action='status', run='', token=''):
                if action=='setup':
                    state.update(run=run, controlled=True, started=False)
                return state.copy()
            with patch('studio.server.rpc',side_effect=rpc) as calls, patch('studio.server.inspect_run'), patch('studio.server.check_navigation'):
                async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app),base_url='http://localhost',headers={'X-MRP-Studio':'1'}) as c:
                    url = '/api/trial-queue'
                    edit = dict(ids=['one','two'], revision=0)
                    (await c.post(url,json=edit)).raise_for_status()
                    self.assertEqual((await c.post(url,json=edit)).status_code,409)
                    play = dict(run='one',action='play',token='b'*32,chain=True,revision=1)
                    (await c.post('/api/kit',json=play)).raise_for_status()
                    self.assertEqual((await c.post('/api/kit',json=play)).status_code,409)
                    (runs/'one'/'evaluation.json').write_text('{"status":"passed"}')
                    state.update(controlled=False, started=False, timeline='stopped')
                    app2 = create_app(home,runs)
                    async with app2.router.lifespan_context(app2):
                        for _ in range(35):
                            await asyncio.sleep(.1)
                            if (await c.get(url)).json()['phase']=='ready':
                                break
                        self.assertEqual((await c.get(url)).json()['phase'],'ready')
                    actions = [call.args[1] for call in calls.call_args_list if len(call.args)>1]
                    self.assertEqual(actions,['play','setup'])
