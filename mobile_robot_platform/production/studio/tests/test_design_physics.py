from asyncio import to_thread
from pathlib import Path
from types import SimpleNamespace
import tempfile
from unittest import IsolatedAsyncioTestCase
from unittest.mock import patch
import httpx
from pxr import Usd, UsdGeom, UsdPhysics as P
from isaac_runtime.joint_drive import JointDrive
from studio.server import create_app
from studio.projects import FAB
from vehicle_core.course import verify_run
from vehicle_core.drive import Actuation,actuate
from vehicle_core.model import Twist,MODELS
from vehicle_core.physics import DEFAULTS


class DynamicChassis(IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        tmp=tempfile.TemporaryDirectory(dir='/tmp')
        self.addCleanup(tmp.cleanup)
        home = await to_thread(Path(tmp.name).resolve)
        self.runs=home/'runs'
        self.client=httpx.AsyncClient(transport=httpx.ASGITransport(app=create_app(home,self.runs, [FAB])),
                                      headers={'X-MRP-Studio':'1'},base_url='http://127.0.0.1')
        self.addAsyncCleanup(self.client.aclose)
        self.draft=(await self.client.get('/api/start')).json()['templates'][0]['draft']

    async def test_matrix_and_physics(self):
        response=await self.client.post('/api/validation/physical')
        self.assertEqual(response.status_code,200,response.text)
        name=response.json()['id']
        report=(await self.client.get('/api/preflight/'+name)).raise_for_status().json()
        self.assertTrue(all(p['physical'] for p in report['profiles']))
        self.assertEqual({p['model'] for p in report['profiles']},set(MODELS))
        stage=Usd.Stage.CreateInMemory()
        stage.SetEditTarget(stage.GetSessionLayer())
        for i in range(1,5):
            case=verify_run(self.runs/name/f'r{i:05}')
            model=case.model
            scene=SimpleNamespace(stage=stage,model=model,case=case,robot_path='/MRP_'+model.name,
                start=case.map_from_world.inverse().compose(model.base(case.start)),floor_z=case.settings['floor_z_m'])
            drive=JointDrive(scene,case.settings['vehicle'])
            self.assertEqual(drive.evidence['physics'],DEFAULTS)
            self.assertEqual(drive.body,scene.robot_path+'/Base')
            meshes=[p for p in Usd.PrimRange(stage.GetPrimAtPath(scene.robot_path)) if p.HasAPI(P.MeshCollisionAPI)]
            rows={'mecanum':1,'orthogonal_omni':2}.get(model.name,0)
            self.assertEqual(len(meshes),rows*4*model.design.roller_count)
            def read(path):
                mat=UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
                q=mat.ExtractRotationQuat()
                return dict(ret_val=True,position=list(mat.ExtractTranslation()),rotation=[*q.GetImaginary(),q.GetReal()])
            with patch('isaac_runtime.joint_drive.read_body',side_effect=read):
                drive.observe(.02)
            self.assertTrue(all(abs(a)<1e-6 for a in drive.angles))
            state=Actuation.stopped(model)
            for _ in range(30):
                state=actuate(model,state,Twist(.2),.02)
            drive.write(state,state,.02)
            self.assertTrue(any(a.Get() for a in drive.attrs.values()))
            with self.assertRaisesRegex(ValueError,'堵转'):
                for _ in range(55):
                    drive.write(state,state,.02)
            self.assertTrue(all(drive.attrs[drive.mapping[w.name]['name']].Get()==0 for w in model.wheels))
            drive.rates=[-v for v in state.rates]
            with self.assertRaisesRegex(ValueError,'持续反向'):
                for _ in range(30):
                    drive.write(state,state,.02)
        self.assertFalse(stage.GetRootLayer().dirty)

    async def test_profile_and_grid(self):
        self.draft.update(design_physics=DEFAULTS,matrix_plan=dict(all=True,nav=True,axes=[[0,0,1]]*3))
        grid=(await self.client.post('/api/comparison-grid',json=self.draft)).raise_for_status().json()
        self.assertEqual(len(grid['rows']),20)
        self.draft['design_physics']=dict(DEFAULTS,cargo_kg=20)
        self.assertEqual((await self.client.post('/api/check',json=self.draft)).status_code,422)
        self.draft['structure']=dict(model='differential',values=dict(loaded=True))
        self.draft.update(stops=[],start=[3,1.6,0],goal=[5,1.6,0])
        p=(await self.client.post('/api/projects',json=self.draft)).raise_for_status().json()
        run=await self.client.post(f"/api/projects/{p['id']}/prepare?revision=1")
        self.assertEqual(run.status_code,200,run.text)
        case=verify_run(Path(run.json()['path']))
        self.assertEqual(case.settings['vehicle']['physics']['cargo_kg'],20)
