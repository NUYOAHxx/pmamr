from asyncio import to_thread
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import IsolatedAsyncioTestCase
from unittest.mock import patch
import httpx
from studio.server import create_app
from studio.projects import FAB
from vehicle_core.course import write_json,read_json


class Acceptance(IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        tmp=TemporaryDirectory(dir='/tmp')
        self.addCleanup(tmp.cleanup)
        self.home = await to_thread(Path(tmp.name).resolve)
        self.runs=self.home/'runs'
        self.c=httpx.AsyncClient(transport=httpx.ASGITransport(app=create_app(self.home,self.runs, [FAB])),
                                base_url='http://127.0.0.1',headers={'X-MRP-Studio':'1'})
        self.addAsyncCleanup(self.c.aclose)
        self.url='/api/acceptance/'+(await self.c.post('/api/acceptance')).raise_for_status().json()['id']

    async def review(self):
        return (await self.c.get(self.url+'?audit=true')).raise_for_status().json()

    async def test_retests_never_hide_other_scenarios(self):
        import sqlite3
        from contextlib import closing
        from studio.acceptance import SCENARIOS
        key = self.url.split('/')[-1]
        with closing(sqlite3.connect(self.home / 'studio.sqlite3')) as db, db:
            db.executemany('INSERT INTO acceptance_runs VALUES (?,?,?,?,?)',
                           [(str(i), key, kind, '{}', '[]') for i, kind in
                            enumerate([*SCENARIOS, *(['chassis'] * 501)])])
        with patch('studio.acceptance.read_run', return_value={'status':'recorded'}), \
                patch('studio.acceptance.verify', return_value=1):
            result = await self.review()
        self.assertEqual(set(result['runs']), set(SCENARIOS))
        self.assertEqual(result['runs']['chassis']['name'], '507')
        self.assertEqual(len(result['history']), 501)
        self.assertEqual(result['history'][-1]['name'], '0')
        def change_evidence(*args):
            with closing(sqlite3.connect(self.home / 'studio.sqlite3')) as db, db:
                db.execute("UPDATE acceptance_runs SET inputs='[1]' WHERE scenario='traffic'")
            return 1
        with patch('studio.acceptance.read_run', return_value={'status': 'recorded'}), \
                patch('studio.acceptance.verify', side_effect=change_evidence):
            response = await self.c.get(self.url + '?audit=true')
        self.assertEqual(response.status_code, 422)
        self.assertIn('复核期间试验已更新', response.text)

    async def test_suite_fresh_then_tampered(self):
        for _ in range(2):
            response=await self.c.post(self.url+'/prepare/all')
            self.assertEqual(response.status_code,200,response.text)
        self.assertEqual(len(list(self.runs.glob('r-*'))),7)
        audit=await self.review()
        self.assertTrue(audit['control']['passed'])
        self.assertEqual(len(audit['manual']),15)
        self.assertFalse(audit['passed'])
        for r in audit['runs'].values():
            self.assertEqual(r['status'],'prepared',r)
            self.assertFalse((self.runs/r['name']/'ros.request').exists())
        for i in range(15):
            (await self.c.post(self.url+'/note',json=dict(index=i,status='passed',evidence='模拟回执'))).raise_for_status()
        with patch('studio.acceptance.read_run',return_value={'status':'recorded'}),patch('studio.acceptance.verify',return_value=4):
            self.assertTrue((await self.review())['passed'])
            self.assertFalse((await self.c.get(self.url)).json()['passed'])
        root=self.runs/audit['runs']['chassis']['name']
        (root/'r00001/nav2.yaml').write_text('changed')
        fleet=self.runs/audit['runs']['traffic']['name']
        write_json(fleet/'evaluation.json',dict(status='passed',robots={n:dict(status='passed') for n in read_json(fleet/'fleet.json')}))
        audit=await self.review()
        self.assertEqual(audit['runs']['chassis']['status'],'invalid')
        self.assertEqual(audit['runs']['traffic']['status'],'invalid')
        self.assertFalse(audit['passed'])

    async def test_manual_isolation_and_retest(self):
        body=dict(index=0,status='passed',evidence=' ')
        self.assertEqual((await self.c.post(self.url+'/note',json=body)).status_code,422)
        body['evidence']='记录 01 · 启动需确认'
        (await self.c.post(self.url+'/note',json=body)).raise_for_status()
        for _ in range(2):
            (await self.c.post(self.url+'/prepare/traffic')).raise_for_status()
        audit=await self.review()
        self.assertEqual(audit['manual'][0]['evidence'],body['evidence'])
        self.assertEqual(len(audit['history']),1)
        other=(await self.c.post('/api/acceptance')).json()['id']
        self.assertEqual((await self.c.get('/api/acceptance/'+other)).json()['manual'][0]['status'],'pending')

    async def test_play_rechecks_packages(self):
        name=(await self.c.post('/api/validation/traffic')).raise_for_status().json()['id']
        (self.runs/name/'kit.lock').touch()
        cmd=dict(action='play',run=name,token='a'*32)
        with patch('studio.server.station',return_value=dict(online=True,reason='',packages=[])),patch('studio.server.rpc',return_value={'supply':None}) as rpc:
            res=await self.c.post('/api/kit',json=cmd)
            self.assertEqual(res.status_code,422,res.text)
            self.assertIn('缺少导航组件',res.text)
            self.assertFalse(any('play' in call.args for call in rpc.call_args_list))

    async def test_complete_patrol_chain_and_changed_evidence(self):
        from evaluation.acceptance import verify,snapshot
        from vehicle_core import mission,course
        name=(await self.c.post('/api/validation/patrol')).raise_for_status().json()['id']
        root=self.runs/name
        original=snapshot(root)
        for _ in range(6):
            state=read_json(root/'mission.json')
            folder=mission.verify_leg(root,state)
            case=read_json(folder/'case.json')
            proof=dict(status='passed',case_sha256=course.digest(folder/'case.json'),
                       final_center_map=case['goal_center_map'])
            write_json(folder/'evaluation.json',proof)
            mission.finish(root,state,proof)
        with patch('evaluation.acceptance.evaluate',side_effect=lambda f:read_json(f/'evaluation.json')):
            self.assertEqual(verify(root,'patrol',original),6)
            write_json(root/'leg0003/evaluation.json',{})
            with self.assertRaisesRegex(ValueError,'第 3 段'):
                verify(root,'patrol',original)

    async def test_notes_cannot_override_missing_evidence(self):
        for i in range(15):
            (await self.c.post(self.url+'/note',json=dict(index=i,status='passed',evidence='QA'))).raise_for_status()
        self.assertFalse((await self.review())['passed'])
        self.assertEqual((await self.c.post(self.url+'/note',json=dict(index=15,status='passed',evidence='QA'))).status_code,422)
