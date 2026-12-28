from asyncio import to_thread
import tempfile
import unittest
from pathlib import Path

import httpx
import numpy as np
from pxr import Gf, Usd, UsdPhysics

from isaac_runtime import dynamics
from studio import vendor
from studio.server import create_app
from studio.projects import FAB
from vehicle_core.course import load_case, verify_run

PHYSICS = dict(body_kg=80, wheel_kg=2, cargo_kg=0, static_mu=.8, dynamic_mu=.65, torque_nm=12,
               drive_damping=20, com_x_mm=10, com_y_mm=0, com_z_mm=280,
               ixx=3.6, iyy=6.4, izz=6.1, ixy=.1, ixz=0, iyz=0)


class Physics(unittest.TestCase):
    def test_usd_physics_properties(self):
        case = load_case(FAB)
        stage = Usd.Stage.CreateInMemory()
        dynamics.build(stage,case,dynamics.parameters(case.model,PHYSICS))
        mass = UsdPhysics.MassAPI(stage.GetPrimAtPath("/MRP_PhysX/Base"))
        self.assertEqual(mass.GetMassAttr().Get(),80)
        np.testing.assert_allclose(mass.GetCenterOfMassAttr().Get(),
                                   [case.model.center_x+.01,case.model.center_y,.28],atol=1e-6)
        axes = np.array(Gf.Matrix3d(Gf.Rotation(mass.GetPrincipalAxesAttr().Get()))).T
        diag = mass.GetDiagonalInertiaAttr().Get()
        np.testing.assert_allclose(axes @ np.diag(diag) @ axes.T,
                                   [[3.6,.1,0],[.1,6.4,0],[0,0,6.1]],atol=1e-5)
        for bad in [dict(ixx=30),dict(iyz=10),dict(com_z_mm=-2),dict(static_mu=.1),dict(cargo_kg=10)]:
            with self.assertRaises(ValueError):
                dynamics.parameters(case.model,{**PHYSICS,**bad})


class SupplierAPI(unittest.IsolatedAsyncioTestCase):
    async def test_physics_snapshot_without_model(self):
        with tempfile.TemporaryDirectory(dir="/tmp") as tmp:
            home = await to_thread(Path(tmp).resolve)
            app = create_app(home,home/"runs", [FAB])
            async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app),
                    base_url="http://127.0.0.1",headers={"X-MRP-Studio":"1"}) as c:
                template = (await c.get("/api/start")).json()["templates"][0]["draft"]
                spec = dict(vendor.template("differential"),physics=PHYSICS)
                patch = (await c.post("/api/vendor/spec",json=dict(specification=spec))).raise_for_status().json()
                draft = {**template, **patch}
                project = (await c.post("/api/projects",json=draft)).raise_for_status().json()
                run = (await c.post("/api/projects/"+project["id"]+"/prepare?revision=1")).raise_for_status().json()
                verify_run(Path(run["path"]))
                details = (await c.get("/api/runs/0/"+run["id"])).raise_for_status().json()
                self.assertEqual(details["physics"],PHYSICS)
                draft["vendor"]["physics"]["ixx"] = -1
                spec["physics"] = draft["vendor"]["physics"]
                self.assertEqual((await c.post("/api/vendor/spec",json={"specification":spec})).status_code,422)
                self.assertEqual((await c.get("/api/runs/0/"+run["id"])).json()["physics"],PHYSICS)
