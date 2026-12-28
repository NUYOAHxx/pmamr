from asyncio import to_thread
from pathlib import Path
import tempfile
from unittest import IsolatedAsyncioTestCase
import httpx
from studio.server import create_app
from studio.projects import FAB
from vehicle_core.course import verify_run, load_case, digest
from vehicle_core.fleet import load_fleet


class Workspace(IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        tmp=tempfile.TemporaryDirectory(dir='/tmp')
        self.addCleanup(tmp.cleanup)
        home = await to_thread(Path(tmp.name).resolve)
        self.client=httpx.AsyncClient(transport=httpx.ASGITransport(app=create_app(home,home/'runs', [FAB])),
                                     base_url='http://127.0.0.1',headers={'X-MRP-Studio':'1'})
        self.addAsyncCleanup(self.client.aclose)
        self.d=(await self.client.get('/api/start')).json()['templates'][0]['draft']
        self.d.update(start=[3,1.6,0],goal=[5,1.6,0],keepouts=[[7,1.2,7.6,2.1]])

    async def test_navigation_grid(self):
        old=load_case(FAB)
        original=digest(old.assets['map_yaml'])
        project=(await self.client.post('/api/projects',json=self.d)).raise_for_status().json()
        response=await self.client.post(f"/api/projects/{project['id']}/prepare?revision=1")
        self.assertEqual(response.status_code,200,response.text)
        case=verify_run(Path(response.json()['path']))
        self.assertEqual(case.grid.at(*case.grid.coordinates(7.3,1.6)),100)
        self.assertEqual(old.grid.at(*old.grid.coordinates(7.3,1.6)),0)
        self.assertEqual(digest(old.assets['map_yaml']),original)
        self.assertNotEqual(case.assets['map_yaml'],old.assets['map_yaml'])
        self.d['start']=[6.8,1.6,0]
        self.assertEqual((await self.client.post('/api/check',json=self.d)).status_code,422)
        r=(await self.client.post('/api/layout-review',json=self.d)).raise_for_status().json()
        self.assertIn('禁行区',str(r))

    async def test_fleet(self):
        jobs=[[3,1.6,0,5,1.6,0,1],[9,1.6,0,11,1.6,0,2]]
        zones=[dict(kind='lane_x',bounds=[2,1,6,2])]
        plan=dict(jobs=jobs,zones=zones,auto=False,dispatch='async')
        self.d.update(mode='fleet',fleet_plan=plan)
        r=(await self.client.post('/api/layout-review',json=self.d)).raise_for_status().json()
        self.assertEqual([v['notes'] for v in r],[[],[]])
        payload=dict(draft=self.d,zones=zones,jobs=[dict(start=j[:3],goal=j[3:6],priority=j[-1]) for j in jobs])
        response=await self.client.post('/api/fleet',json=payload)
        self.assertEqual(response.status_code,200,response.text)
        for case in load_fleet(Path(response.json())).values():
            self.assertEqual(case.grid.at(*case.grid.coordinates(7.3,1.6)),100)
            self.assertEqual(case.settings['fleet']['zones']['Z0']['kind'],'lane_x')
        jobs[1][:3]=jobs[0][:3]
        r=(await self.client.post('/api/layout-review',json=self.d)).raise_for_status().json()
        self.assertTrue(all('起点与车' in str(v['notes']) for v in r))

    async def test_centers_and_cycles(self):
        profiles=[dict(model='differential',size=[length,510,612],speed=.8,planner='navfn',controller='dwb')
                  for length in [840,940]]
        self.d.update(mode='fleet',stops=[dict(id='A',face='P01A',gap_mm=120)],
                      fleet_plan=dict(jobs=[[3,1.6,0,5,1.6,0,1],[9,1.6,0,11,1.6,0,2]],
                                      profiles=profiles,routes=[dict(ids=['A'],cycles=2),dict(ids=['A'])],
                                      zones=[],auto=False))
        r=(await self.client.post('/api/layout-review',json=self.d)).raise_for_status().json()
        self.assertNotEqual(r[0]['centers']['A'],r[1]['centers']['A'])
        self.assertIn('跨圈',str(r[0]['notes']))
        self.d['keepouts']=[[-1,1,2,3]]
        self.assertEqual((await self.client.post('/api/layout-review',json=self.d)).status_code,422)

    async def test_batch_and_patrol_use_restricted_map(self):
        self.d.update(stops=[dict(id='A',goal_center_map=[5,1.6,0],gap_mm=120),
                             dict(id='B',goal_center_map=[4,1.6,0],gap_mm=120)])
        for route in (None,dict(ids=['A','B'],cycles=2)):
            self.d.update(route=route,single_goal=False)
            p=(await self.client.post('/api/projects',json=self.d)).raise_for_status().json()
            response=await self.client.post(f"/api/projects/{p['id']}/prepare?revision=1")
            self.assertEqual(response.status_code,200,response.text)
            root=Path(response.json()['path'])
            cases = await to_thread(lambda root=root: list(root.rglob('case.json')))
            self.assertTrue(cases)
            for case in cases:
                grid=verify_run(case.parent).grid
                self.assertEqual(grid.at(*grid.coordinates(7.3,1.6)),100)

    async def test_unassigned_station_does_not_block_selected_route(self):
        self.d.update(single_goal=True, stops=[dict(id='S1',goal_center_map=[7.3,1.6,0],gap_mm=120)])
        row = (await self.client.post('/api/layout-review',json=self.d)).raise_for_status().json()[0]
        self.assertFalse(row['notes'])
        self.assertIn('禁行区', str(row['unused']['S1']))

    async def test_bays_survive_async_and_round_preparation(self):
        jobs=[[3,1.6,0,5,1.6,0,1],[9,1.6,0,11,1.6,0,2]]
        plan=dict(jobs=jobs,zones=[],auto=False,bays=[[6,1.6,0]])
        self.d.update(mode='fleet',fleet_plan=plan)
        payload=dict(draft=self.d,zones=[],jobs=[dict(start=j[:3],goal=j[3:6],priority=j[-1]) for j in jobs])
        for mode in ('rounds','async'):
            plan['dispatch']=mode
            result=await self.client.post('/api/fleet',json=payload)
            self.assertEqual(result.status_code,200,result.text)
            for name,case in load_fleet(Path(result.json())).items():
                self.assertEqual(case.settings['fleet']['pullouts'][name],plan['bays'])
        plan['bays']=[[7.3,1.6,0]]
        rows=(await self.client.post('/api/layout-review',json=self.d)).raise_for_status().json()
        self.assertIn('退让位 1',str(rows[0]['notes']))
        self.assertEqual((await self.client.post('/api/fleet',json=payload)).status_code,422)
