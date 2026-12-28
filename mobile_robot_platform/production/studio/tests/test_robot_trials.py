from asyncio import to_thread
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock,patch
import sys

from pxr import Usd, UsdGeom, Sdf
import httpx
from isaac_runtime.supplier import NativeTrial, ROOT, verify, convert_urdf
from studio.server import create_app
from studio.bridge import KitBridge
from studio.projects import FAB
from vehicle_core.course import digest, read_json
from vehicle_core.launcher import prepared_scene

SAMPLE = Path(__file__).resolve().parents[1]/"examples/native/drive-test.usda"


class Host:
    def __init__(self):
        self.stage=Usd.Stage.Open(str(FAB.parent/read_json(FAB)["usd"]))
        self.time=0.

    def check_stage(self,path):
        assert self.stage.GetRootLayer().realPath==str(path)

    def attach(self,stack):
        self.layer=Sdf.Layer.CreateAnonymous()
        layers=self.stage.GetSessionLayer().subLayerPaths
        layers.insert(0,self.layer.identifier)
        stack.callback(layers.remove,self.layer.identifier)

    def edit(self):
        return Usd.EditContext(self.stage,self.layer)

    def subscribe(self,stack,fn):
        self.tick=fn

    def check_active(self):
        assert self.stage.GetPrimAtPath(ROOT)

    def sim_seconds(self):
        return self.time


class RobotTrials(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        tmp=tempfile.TemporaryDirectory(dir="/tmp")
        self.addCleanup(tmp.cleanup)
        home = await to_thread(Path(tmp.name).resolve)
        self.runs=home/"runs"
        self.source=home/"robot.usda"
        self.source.write_bytes(SAMPLE.read_bytes())
        self.client=httpx.AsyncClient(transport=httpx.ASGITransport(app=create_app(home,self.runs, [FAB])),
                                     headers={"X-MRP-Studio":"1"},base_url="http://127.0.0.1")
        self.addAsyncCleanup(self.client.aclose)
        with patch("studio.robot_trials.choose",return_value=self.source):
            source=(await self.client.post("/api/robots/pick")).raise_for_status().json()
        draft=(await self.client.get("/api/start")).json()["templates"][0]["draft"]
        draft.update(vehicle_source="supplier",robot_plan=dict(key=source["key"],name=source["name"]))
        self.data=dict(key=source["key"],draft=draft,mode="drive",duration=1,
                       rates={"DriveLeft":1,"DriveRight":1})

    async def make(self,**changes):
        result=await self.client.post("/api/robots/prepare",json={**self.data,**changes})
        self.assertEqual(result.status_code,200,result.text)
        root=self.runs/result.json()["id"]
        self.assertFalse((root/"ros.request").exists())
        return root

    async def test_project_keeps_vehicle_source_and_model_after_restart(self):
        draft=self.data["draft"]
        draft["robot_plan"].update(drive=True,rows=[["DriveLeft","1"],["DriveRight","1"]],duration="1")
        draft["speed"]=.85
        project=(await self.client.post("/api/projects",json=draft)).raise_for_status().json()
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=create_app(self.runs.parent,self.runs, [FAB])),
                headers={"X-MRP-Studio":"1"},base_url="http://127.0.0.1") as c:
            saved=(await c.get("/api/start")).json()["projects"][0]["draft"]
            self.assertEqual(saved["robot_plan"],project["draft"]["robot_plan"])
            self.assertEqual(saved["vehicle_source"],"supplier")
            self.assertEqual((await c.get("/api/robots")).json()[0]["key"],self.data["key"])
            (await c.post("/api/robots/prepare",json=dict(self.data,draft=saved))).raise_for_status()
            result = await c.post("/api/projects/"+project["id"]+"/prepare?revision=1")
            self.assertEqual(result.status_code,200,result.text)
            from vehicle_core.course import verify_run
            run = Path(result.json()["path"])
            case = verify_run(run)
            self.assertEqual(case.settings["vehicle"]["supplier_asset"]["sha256"],digest(self.source))
            self.source.write_bytes(b"changed")
            with self.assertRaisesRegex(ValueError,"厂商模型"):
                verify_run(run)
            self.source.unlink()
            self.assertTrue((await c.post("/api/dependencies",json=saved)).json())
            saved["vehicle_source"]="design"
            self.assertEqual(saved["speed"],.85)
            (await c.post("/api/check",json=saved)).raise_for_status()
            self.assertEqual((await c.post("/api/robots/prepare",json=dict(self.data,draft=saved))).status_code,422)

    async def test_navigation_visual(self):
        from isaac_runtime.supplier_visual import insert
        from vehicle_core.model import load_model
        from vehicle_core.workbench import sized_vehicle
        from pxr import UsdPhysics
        spec = dict(path=str(self.source),sha256=digest(self.source),rotation=0)
        stage = Usd.Stage.CreateInMemory()
        model = load_model(sized_vehicle({"model":"differential"}, [840,510,612]))
        result = insert(stage,"/Car",spec,model)
        from evaluation.verify import verify_supplier_visual
        verify_supplier_visual(spec,result)
        for invalid in (None,dict(result,sha256="wrong"),dict(result,rotation=90)):
            with self.assertRaises(ValueError):
                verify_supplier_visual(spec,invalid)
        self.assertEqual(result["parts"],5)
        for prim in stage.Traverse():
            self.assertFalse(prim.HasAPI(UsdPhysics.CollisionAPI) or prim.HasAPI(UsdPhysics.RigidBodyAPI))
            self.assertFalse(prim.IsA(UsdPhysics.Joint))
        box = UsdGeom.BBoxCache(Usd.TimeCode.Default(),["default"]).ComputeWorldBound(
            stage.GetPrimAtPath("/Car")).ComputeAlignedRange()
        self.assertAlmostEqual(box.GetMin()[2],0)
        self.assertAlmostEqual(box.GetMidpoint()[0],model.center_x)
        with self.assertRaisesRegex(ValueError,"超出"):
            insert(stage,"/Wrong",dict(spec,rotation=90),model)

    async def test_mixed_navigation(self):
        from vehicle_core import fleet
        draft = self.data["draft"]
        stops = [dict(id=k,goal_center_map=[x,1.6,0],gap_mm=120) for k,x in zip("ABC",[5,7,11], strict=True)]
        jobs = [[3,1.6,0,5,1.6,0,2],[9,1.6,0,11,1.6,0,1]]
        profiles = [dict(model=m,size=draft["size"],speed=.8,planner=p,controller=c)
                    for m,p,c in [("differential","navfn","rpp"),("mecanum","smac","mppi")]]
        profiles[1].update(vehicle_source="supplier",robot_plan=draft["robot_plan"])
        plan = dict(jobs=jobs,zones=[],auto=False,dispatch="async",profiles=profiles,
                    routes=[dict(ids=["A","B"],cycles=2),dict(ids=["A","C"])])
        payload = dict(draft=dict(draft,stops=stops,mode="fleet",fleet_plan=plan),
                       jobs=[dict(start=j[:3],goal=j[3:6],priority=j[-1]) for j in jobs])
        result = await self.client.post("/api/fleet",json=payload)
        self.assertEqual(result.status_code,200,result.text)
        cases = fleet.load_fleet(Path(result.json()))
        self.assertNotIn("supplier_asset",cases["robot01"].settings["vehicle"])
        self.assertEqual(cases["robot02"].settings["vehicle"]["supplier_asset"]["path"],str(self.source))
        report = (await self.client.get("/api/preflight/"+Path(result.json()).name)).raise_for_status().json()
        self.assertEqual({r["robot"]:r["supplier_name"] for r in report["profiles"]},
                         {"robot01":"","robot02":self.source.name})
        plan.update(dispatch="rounds",routes=[dict(ids=["A","B"],cycles=2),dict(ids=["C"],return_home=True)])
        result = await self.client.post("/api/fleet",json=payload)
        self.assertEqual(result.status_code,200,result.text)
        robots = read_json(Path(result.json())/"mission.json")["robots"]
        self.assertNotIn("supplier_asset",robots["robot01"]["vehicle"])
        self.assertEqual(robots["robot02"]["vehicle"]["supplier_asset"]["path"],str(self.source))
        profiles[1]["robot_plan"] = dict(draft["robot_plan"],name="wrong")
        self.assertEqual((await self.client.post("/api/fleet/check",json=payload)).status_code,422)

    async def test_supplier_patrol(self):
        stops = [dict(id=k,goal_center_map=[x,1.6,0],gap_mm=120) for k,x in zip("AB",[5,7], strict=True)]
        draft = dict(self.data["draft"],start=[3,1.6,0],stops=stops,route=dict(ids=["B","A"],cycles=2))
        p=(await self.client.post("/api/projects",json=draft)).raise_for_status().json()
        result=await self.client.post(f"/api/projects/{p['id']}/prepare?revision=1")
        self.assertEqual(result.status_code,200,result.text)
        root=Path(result.json()["path"])
        self.assertEqual(len(read_json(root/"mission.json")["tasks"]),4)
        report = (await self.client.get("/api/preflight/"+root.name)).raise_for_status().json()
        self.assertEqual(report["profiles"][0]["supplier_name"],self.source.name)
        draft.update(route=None,single_goal=False)
        project=(await self.client.post("/api/projects",json=draft)).raise_for_status().json()
        result=await self.client.post(f"/api/projects/{project['id']}/prepare?revision=1")
        self.assertEqual(result.status_code,200,result.text)
        batch=Path(result.json()["path"])
        report=(await self.client.get("/api/preflight/"+batch.name)).raise_for_status().json()
        self.assertEqual(report["count"],2)
        self.assertTrue(all(p["supplier_name"]==self.source.name for p in report["profiles"]))

    async def test_reference_and_feedback(self):
        root=await self.make()
        host=Host()
        trial=NativeTrial(host,root)
        trial.arm()
        self.addCleanup(trial.close)
        self.assertEqual(trial.steps,0)
        self.assertFalse(host.stage.GetRootLayer().dirty)
        bounds=UsdGeom.BBoxCache(Usd.TimeCode.Default(),["default"]).ComputeWorldBound(
            host.stage.GetPrimAtPath(ROOT)).ComputeAlignedRange()
        self.assertAlmostEqual(bounds.GetMin()[2],.003)
        for x,y in zip(tuple(bounds.GetMidpoint())[:2],self.data["draft"]["start"][:2], strict=True):
            self.assertAlmostEqual(x,y)
        self.assertAlmostEqual(bounds.GetSize()[0],.51)
        self.assertEqual(trial.body,ROOT+"/Vehicle/Body")
        physx=Mock()
        get=physx.get_physx_interface.return_value.get_rigidbody_transformation
        with patch.dict(sys.modules,{"omni":NS(physx=physx),"omni.physx":physx}):
            for i in range(151):
                host.time=i/50
                get.return_value=dict(ret_val=True,position=[min(1,max(0,host.time-1))*.1,0,.3],
                                      rotation=[0,0,0,1])
                host.tick(.02)
                if i==60:
                    self.assertAlmostEqual(trial.controls["DriveLeft"].Get(),57.29578,places=4)
            self.assertEqual(trial.controls["DriveLeft"].Get(),0)
        trial.update()
        self.assertFalse(trial.fault)
        self.assertFalse(host.stage.GetPrimAtPath(ROOT))
        self.assertEqual(digest(self.source),digest(SAMPLE))
        report=(await self.client.get("/api/runs/0/"+root.name)).json()
        self.assertEqual(report["status"],"recorded")
        self.assertEqual(report["kind"],"supplier")
        self.assertAlmostEqual(report["metrics"]["行程（m）"],.1)

    async def test_missing_drive_no_substitute(self):
        root=await self.make(rates={"Unknown":1})
        host=Host()
        trial=NativeTrial(host,root)
        with self.assertRaisesRegex(ValueError,"找不到轮关节"):
            trial.arm()
        trial.close("failed")
        self.assertFalse(host.stage.GetPrimAtPath(ROOT))
        self.assertEqual(read_json(root/"bench_result.json")["status"],"failed")

    async def test_load_from_studio_without_station_or_prior_robot(self):
        root=await self.make(mode="settle",rates={})
        report=(await self.client.get("/api/preflight/"+root.name)).raise_for_status().json()
        self.assertFalse(report["packages"])
        self.assertEqual(prepared_scene(root),Path(verify(root)["usd"]))
        host=Host()
        panel=NS(_run=None,_scene_wait=None,_scene_pending=None,_preparing=None,_preview=None,_status=NS(text=""))
        def opened(now):
            host.check_stage(panel._scene_pending)
            panel._scene_pending=None
        def attach(folder):
            panel._run=NativeTrial(host,folder)
            panel._run.arm()
        panel._open_if_ready=opened
        panel._attach=attach
        panel._abort=lambda:panel._run.close("aborted")
        timeline=Mock()
        timeline.is_playing.return_value=False
        bridge=KitBridge(self.runs,panel,timeline,NS(get_stage=lambda:host.stage),lambda:False,object)
        self.addCleanup(bridge.close)
        bridge.command("setup",root.name,bridge.token)
        timeline.play.assert_not_called()
        self.assertEqual(bridge.status()["supplier"]["model"],"robot.usda")
        self.assertTrue(host.stage.GetPrimAtPath(ROOT))
        bridge.command("abort",root.name,bridge.token)
        self.assertFalse(host.stage.GetPrimAtPath(ROOT))

    async def test_stale_source_and_invalid_requests(self):
        for change in ({"key":str(self.source)},{"duration":0},{"rates":{}},{"rates":{"Left":11}},
                       {"mode":"settle"},{"rotation":12}):
            r=await self.client.post("/api/robots/prepare",json={**self.data,**change})
            self.assertEqual(r.status_code,422)
        root=await self.make()
        self.source.write_text("changed")
        self.assertEqual((await self.client.get("/api/preflight/"+root.name)).status_code,422)
        with self.assertRaisesRegex(ValueError,"已变化"):
            NativeTrial(Host(),root).arm()
        self.assertFalse((root/"bench.started").exists())

    def test_urdf_delegated_to_kit(self):
        interface=Mock()
        def export(folder,name,robot,config,target):
            self.assertFalse(config.fix_base)
            Path(target).write_bytes(SAMPLE.read_bytes())
        interface.import_robot.side_effect=export
        api=NS(ImportConfig=NS,acquire_urdf_interface=lambda:interface)
        with patch.dict(sys.modules,{"isaacsim.asset.importer.urdf":NS(_urdf=api)}):
            path=convert_urdf(SAMPLE.with_name("model.urdf"),self.source.parent)
        self.assertEqual(path.name,"robot.usd")
        interface.parse_urdf.assert_called_once()
