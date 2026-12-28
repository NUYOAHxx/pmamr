"""Real USD joint drives, injected PhysX observations and frozen navigation cases."""
from asyncio import to_thread
from contextlib import ExitStack
from math import cos, sin, radians
from pathlib import Path
from types import SimpleNamespace as NS
from unittest import IsolatedAsyncioTestCase
from unittest.mock import patch
import tempfile

import httpx
from pxr import Usd, UsdGeom

from studio.server import create_app
from studio.projects import FAB
from vehicle_core.course import read_json,verify_run
from vehicle_core.joint_drive import validate_mapping,project
from vehicle_core.model import MODELS, Pose, Twist, raw_pose
from vehicle_core.drive import Actuation, actuate
from isaac_runtime.joint_drive import JointDrive
from evaluation.verify import verify_supplier_visual,check_motion

SAMPLE = Path(__file__).resolve().parents[1]/'examples/native/drive-test.usda'


class JointNavigation(IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        tmp = tempfile.TemporaryDirectory(dir='/tmp')
        self.addCleanup(tmp.cleanup)
        home = await to_thread(Path(tmp.name).resolve)
        self.client = httpx.AsyncClient(transport=httpx.ASGITransport(app=create_app(home,home/'runs', [FAB])),
                                      headers={'X-MRP-Studio':'1'},base_url='http://127.0.0.1')
        self.addAsyncCleanup(self.client.aclose)
        with patch('studio.robot_trials.choose',return_value=SAMPLE):
            file=(await self.client.post('/api/robots/pick')).raise_for_status().json()
        self.draft=(await self.client.get('/api/start')).json()['templates'][0]['draft']
        self.plan=dict(key=file['key'],name=file['name'],physical=True,body='Body',
                       joints=dict(Left=dict(name='DriveLeft',sign=1),Right=dict(name='DriveRight',sign=1)))
        self.draft.update(vehicle_source='supplier',robot_plan=self.plan)

    async def setup_run(self):
        p=(await self.client.post('/api/projects',json=self.draft)).raise_for_status().json()
        root=Path((await self.client.post(f"/api/projects/{p['id']}/prepare?revision=1")).raise_for_status().json()['path'])
        proof=(await self.client.get('/api/preflight/'+root.name)).raise_for_status().json()
        self.assertTrue(proof['profiles'][0]['physical'])
        case=verify_run(root)
        stage=Usd.Stage.Open(str(FAB.parent/read_json(FAB)['usd']))
        stage.SetEditTarget(stage.GetSessionLayer())
        scene=NS(stage=stage,case=case,model=case.model,start=Pose(3.,2.,.4),floor_z=0.,robot_path='/MRP_'+case.robot)
        spec=case.settings['vehicle']['supplier_asset']
        drive=JointDrive(scene,spec)
        verify_supplier_visual(spec,drive.evidence)
        self.assertFalse(stage.GetRootLayer().dirty)
        return scene,drive

    async def test_bind_drive_feedback(self):
        scene,drive=await self.setup_run()
        state = {}
        for name in ('Body','Left','Right'):
            path=scene.robot_path+'/Vehicle/'+name
            mat=UsdGeom.Xformable(scene.stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            q=mat.ExtractRotationQuat()
            state[path]=dict(ret_val=True,position=list(mat.ExtractTranslation()),rotation=[*q.GetImaginary(),q.GetReal()])
        from vehicle_core.joint_drive import multiply
        with patch('isaac_runtime.joint_drive.read_body',side_effect=state.get):
            drive.observe(0)
            p=raw_pose(drive.raw)
            self.assertAlmostEqual(p.x,3)
            self.assertAlmostEqual(p.y,2)
            self.assertAlmostEqual(p.yaw,.4)
            dt=.02
            old=Actuation.stopped(scene.model)
            actual=actuate(scene.model,old,Twist(.3,0),dt)
            drive.write(actual,old,dt)
            self.assertAlmostEqual(radians(drive.attrs['DriveLeft'].Get()),actual.rates[0],places=5)
            for path,s in state.items():
                if path.endswith('/Body'):
                    s['position'][0]+=.001
                else:
                    s['rotation']=multiply(s['rotation'],(0,sin(.01),0,cos(.01)))
            drive.observe(dt)
            self.assertAlmostEqual(raw_pose(drive.raw).x,3.001)
            self.assertAlmostEqual(drive.rates[0],1.)
            self.assertAlmostEqual(drive.positions[1],.02)
            self.assertEqual(project(drive.data,drive.reference),drive.raw)
            self.assertNotAlmostEqual(drive.rates[0],actual.rates[0])
            drive.stop()
            self.assertEqual(drive.attrs['DriveRight'].Get(),0.)
            state[drive.body]['ret_val']=False
            with self.assertRaisesRegex(ValueError,'反馈中断'):
                drive.observe(dt)

    async def test_mapping(self):
        for model in MODELS.values():
            names=[w.name for w in model.wheels]+[w.name+'_steer' for w in model.wheels if w.steer_rate]
            mapping={n:dict(name='Joint_'+n,sign=-1) for n in names}
            validate_mapping(mapping,model)
            mapping[names[1]]=mapping[names[0]]
            with self.assertRaises(ValueError):
                validate_mapping(mapping,model)
        self.plan['joints']['Left']['name']='DriveRight'
        self.assertEqual((await self.client.post('/api/check',json=self.draft)).status_code,422)

    async def test_mixed_fleet(self):
        profiles=[dict(model="differential",size=[840,510,612],speed=.8,planner="navfn",controller="dwb")
                  for _ in range(2)]
        profiles[0].update(vehicle_source="supplier",robot_plan=self.plan)
        jobs=[[3,1.6,0,5,1.6,0,2],[9,1.6,0,11,1.6,0,1]]
        stops=[dict(id=k,goal_center_map=[x,1.6,0],gap_mm=120) for k,x in zip("ABC",[5,7,11], strict=True)]
        plan=dict(jobs=jobs,zones=[],auto=False,dispatch="async",profiles=profiles,
                  routes=[dict(ids=["A","B"],cycles=2),dict(ids=["A","C"])])
        payload=dict(draft=dict(self.draft,stops=stops,mode="fleet",fleet_plan=plan),
                     jobs=[dict(start=j[:3],goal=j[3:6],priority=j[-1]) for j in jobs])
        result=await self.client.post("/api/fleet",json=payload)
        self.assertEqual(result.status_code,200,result.text)
        report=(await self.client.get("/api/preflight/"+Path(result.json()).name)).raise_for_status().json()
        self.assertEqual({p['robot']:p['physical'] for p in report['profiles']},{"robot01":True,"robot02":False})

    async def test_missing_body(self):
        self.plan['body']='NoSuchBody'
        with self.assertRaisesRegex(ValueError,'底盘刚体'):
            await self.setup_run()

    async def test_channel_uses_link_feedback_and_never_moves_root(self):
        import socket,time
        from isaac_runtime.run import Channel,CourseLoop
        from vehicle_core.protocol import Wire
        from vehicle_core.perception import SCAN_COUNT
        from vehicle_core.model import STOP
        from vehicle_core.course import write_json
        from vehicle_core.joint_drive import multiply
        scene,drive=await self.setup_run()
        scene.physical=drive
        scene.pose=lambda:raw_pose(drive.raw)
        scene.chassis_hits=lambda *a:[]
        scene.overlap=lambda *a:[]
        scene.parked={}
        scene.floor_clearance=.01
        scene.changed_environment=None
        scene.goal=scene.start
        scene.preflight={'colliders':{'obstacles':{'machines':scene.case.settings['coverage']['machine_roots']}}}
        scene.scan=lambda p:[[None]*SCAN_COUNT for _ in range(3)]
        angle=distance=0.
        def observe(path):
            x,y,z=drive.reference['body_xyz']
            q=drive.reference['body_xyzw']
            if path!=drive.body:
                q=multiply(q,(0,sin(angle/2),0,cos(angle/2)))
            return dict(ret_val=True,position=[x+distance*cos(.4),y+distance*sin(.4),z],rotation=q)

        with ExitStack() as stack,patch('isaac_runtime.joint_drive.read_body',side_effect=observe):
            root=Path(stack.enter_context(tempfile.TemporaryDirectory(dir='/tmp')))
            write_json(root/'case.json',scene.case.settings)
            ch=Channel(stack,scene,root,'test')
            sock=stack.enter_context(socket.socket(socket.AF_UNIX,socket.SOCK_STREAM))
            sock.connect(str(root/'io.sock'))
            client=Wire(sock)
            loop=CourseLoop(scene,{ch.name:ch})
            before=None
            for tick in range(80):
                rate=radians(drive.attrs['DriveLeft'].Get())
                angle+=rate*.02
                distance+=rate*.02*.075*.85  # Inject wheel slip, no kinematic pose writes.
                c=ch.control
                if tick>=2:
                    msg=dict(kind='heartbeat')
                    if not c.connected:
                        msg.update(kind='hello',case_sha256=c.digest)
                    elif c.phase=='idle':
                        msg.update(kind='reset')
                    elif c.phase=='ready':
                        msg.update(kind='phase',phase='nav')
                    elif c.phase=='nav':
                        if tick<25:
                            msg.update(kind='drive',phase='nav',source_ns=c.stamp,twist=Twist(.1,0).components())
                        else:
                            msg.update(kind='phase',phase='nav_stop')
                    elif c.phase=='nav_stop' and ch.actual.twist==STOP and not rate:
                        msg.update(kind='phase',phase='fine')
                    elif c.phase=='fine':
                        msg.update(kind='phase',phase='settle')
                    elif c.phase=='settle' and c.stamp-c.phase_stamp>500000000:
                        msg.update(kind='phase',phase='done')
                    client.send(dict(msg,seq=c.seq+1,ack_ns=c.stamp))
                done=loop.tick((tick+1)*20000000,time.monotonic())
                if tick:
                    row=client.poll()[0]
                    if before and not row['reset']:
                        check_motion(before,row,.02,scene.model)
                    if tick==22:
                        self.assertAlmostEqual(row['measured_vxyw'][0],.085,places=5)
                        self.assertAlmostEqual(row['drive_vxyw'][0],.1,places=5)
                    before=row
                if done:
                    break
            self.assertTrue(done)
            self.assertGreater(distance,.01)
