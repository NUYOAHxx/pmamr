from asyncio import to_thread
import tempfile
from pathlib import Path
from unittest import IsolatedAsyncioTestCase, TestCase
from unittest.mock import patch
import httpx
from studio.server import create_app
from studio.projects import FAB
from vehicle_core.course import read_json, write_json
from vehicle_core.fleet import load_fleet
from vehicle_core.experiments import comparison_grid, capacity_cases
from evaluation.capacity import compare
from evaluation.ranking import prioritize


class Selection(TestCase):
    def test_choice_and_compatibility(self):
        p=dict(all=True,nav=True,models=['differential','mecanum'],planners=['smac'],
               controllers=['rpp','dwb'],axes=[[-10,10,10],[0,0,1],[0,0,1]])
        rows=comparison_grid('mecanum',[840,510,612],'navfn','dwb',p)['rows']
        self.assertEqual(len(rows),9)
        self.assertFalse(any(v['controller']=='rpp' and v['model']=='mecanum' for v in rows))
        self.assertEqual({v['size'][0] for v in rows},{830,840,850})

    def test_duration_includes_intermediate_stops_and_waits(self):
        import json
        from evaluation.fleet import verify_frames
        from vehicle_core.model import MODEL
        streams={}
        for i,name in enumerate(('a','b')):
            streams[name]=[json.dumps(dict(stamp_ns=t*10**9,phase=phase,visit=visit,visit_count=2,
                reset=False,dispatched=True,xyz=[3*i,0,0],xyzw=[0,0,0,1],drive_vxyw=[0,0,0]))
                for t,phase,visit in [(1,'ready',0),(3,'nav',0),(9,'done',0),(11,'nav',1),
                                    (15,'nav' if i else 'done',1),(18,'done',1),(20,'done',1)]]
        clock={}
        verify_frames(streams,dict(a=MODEL,b=MODEL),clock=clock)
        self.assertEqual(clock,dict(start=3*10**9,end=18*10**9))

    def test_policies(self):
        rows=[dict(load='empty',variant=k,seconds=t,error=e,yaw=.1,clearance=c)
              for k,t,e,c in [('a',10,2,10),('b',12,1,120),('c',15,.1,None)]]
        for policy,winner in [('speed','a'),('precision','c'),('balanced','b'),('clearance','b')]:
            self.assertEqual(prioritize(rows,policy)[0]['variant'],winner)
        self.assertEqual(len(prioritize(rows,'balanced')),2)
        self.assertNotIn('score',rows[0])

    def test_capacity_fixed_workload_and_incomplete_trials(self):
        for case in capacity_cases(list('ABCDE'),3,2,3,2):
            self.assertEqual(sorted(s for r in case['routes'] for s in r['ids']),list('ABCDE'))
        rows=[dict(count=n,repeat=i+1,seconds=t,clearance=40,waiting=2,status='passed')
              for n,times in [(2,[100,120]),(3,[80,90])] for i,t in enumerate(times)]
        self.assertEqual(compare(rows,10,2,300)['winner'],2)
        self.assertEqual(compare(rows,10,2,310)['winner'],3)
        self.assertEqual(compare(rows,10,2,0)['winner'],3)
        self.assertIsNone(compare(rows,10,2,401)['winner'])
        rows[0]['status']='prepared'
        self.assertIsNone(compare(rows,10,2,300)['winner'])
        rows[0]['status']='invalid'
        self.assertIsNone(compare(rows,10,2,300)['winner'])
        rows[0]['status']='failed'
        self.assertEqual(compare(rows,10,2,300)['winner'],3)


class CapacityAPI(IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        temp=tempfile.TemporaryDirectory(dir='/tmp')
        self.addCleanup(temp.cleanup)
        self.home = await to_thread(Path(temp.name).resolve)
        self.runs=self.home/'runs'
        self.client=httpx.AsyncClient(transport=httpx.ASGITransport(app=create_app(self.home,self.runs, [FAB])),
                    base_url='http://127.0.0.1',headers={'X-MRP-Studio':'1'})
        self.addAsyncCleanup(self.client.aclose)
        d=(await self.client.get('/api/start')).json()['templates'][0]['draft']
        d.update(mode='fleet',stops=[dict(id=f'S{i}',goal_center_map=[x,1.6,0],gap_mm=120)
                    for i,x in enumerate([4,8,12])],fleet_plan=dict(jobs=[[x,1.6,0,6,1.6,0,1]
                    for x in [2,6,10]],zones=[],auto=False))
        self.body=dict(draft=d,minimum=2,maximum=3,cycles=2,repeats=1,demand=80)

    async def test_end_to_end(self):
        preview=await self.client.post('/api/capacity',json=self.body)
        self.assertEqual(preview.status_code,200,preview.text)
        self.assertEqual(len(preview.json()),2)
        self.assertFalse(list(self.runs.glob('r-*')))
        result=await self.client.post('/api/capacity?preview=false',json=self.body)
        self.assertEqual(result.status_code,200,result.text)
        url='/api/capacity/'+result.json()
        report=(await self.client.get(url)).raise_for_status().json()
        self.assertFalse(report['done'])
        self.assertEqual(report['workload'],6)
        for row in report['trials']:
            root=self.runs/row['run']
            cases=load_fleet(root)
            self.assertEqual(len(cases),row['count'])
            self.assertEqual(sum(len(c.settings['fleet']['patrol']) for c in cases.values()),6+2*len(cases))
            robots={}
            for name,c in cases.items():
                visits=[dict(target=v['comparison']['target']['id'],cycle=v['comparison']['repeat'],status='passed',final_center_map=[1,2,3]) for v in c.settings['fleet']['patrol']]
                robots[name]=dict(status='passed',visits=visits,diagnostics=dict(min_clearance_mm=80))
            write_json(root/'evaluation.json',dict(status='passed',robots=robots,elapsed_s=180,traffic={}))
        def recompute(root):
            evidence=read_json(root/'evaluation.json')
            evidence['robots']['robot01']['visits'][0]['final_center_map']=(1,2,3)
            return evidence
        with patch('evaluation.capacity.evaluate',side_effect=recompute):
            self.assertEqual((await self.client.get(url)).json()['winner'],2)
        report=(await self.client.get(url)).json()
        self.assertIsNone(report['winner'])
        self.assertEqual(report['trials'][0]['status'],'invalid')

    async def test_screen_coverage_and_dimensions(self):
        draft={**self.body['draft'],'mode':'matrix','start':[2,1.6,0],'fleet_plan':None}
        response=await self.client.post('/api/matrix',json=dict(drafts=[draft,dict(draft,planner='smac')],screen=True))
        self.assertEqual(response.status_code,200,response.text)
        batch=response.json()
        self.assertEqual([r['passed'] for r in batch['coverage']],[3,3])
        data=(await self.client.get('/api/runs/0/'+batch['id'])).raise_for_status().json()
        self.assertEqual(data['coverage'][0]['screened'],6)
        self.assertEqual(data['maxima'][0]['dimensions_mm'],draft['size'])
        self.assertEqual(len(data['corridors']),3)
        self.assertNotIn('ranking',data)

    async def test_invalid_count(self):
        self.body['maximum']=4
        self.assertEqual((await self.client.post('/api/capacity',json=self.body)).status_code,422)
