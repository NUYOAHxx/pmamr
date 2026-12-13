"""From platform root: python -B -m unittest discover -s tests -p test_sim_usd.py"""
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import shutil
import json
from core.config import ROOT

from core import load_manifest
from core.models import Attachment
from sim import build_stage, check_geometry, export_vehicle

try:
    from pxr import Usd, UsdGeom, UsdPhysics, Gf
except ImportError:
    Usd = None


def fixture(drive="diff"):
    suffix = "" if drive == "diff" else "_"+drive
    return load_manifest(f"config/fixture{suffix}.json").vehicle


DRIVES = ("diff", "mecanum", "omni4", "dual_steer")


class Geometry(unittest.TestCase):
    def test_all(self):
        for drive in DRIVES:
            v = fixture(drive)
            self.assertEqual(check_geometry(replace(v, padding_m=.01)), (.81, .51, .65))
            self.assertEqual(v.footprint()[0], (.405, .255))

    def test_steer(self):
        v = fixture("dual_steer")
        a, b = v.wheels
        # Straight fits. A diagonal steering state protrudes.
        a = replace(a, xyz_m=(.324, .14, -.245))
        with self.assertRaisesRegex(ValueError, "outside"):
            check_geometry(replace(v, wheels=(a, b)))
        self.assertEqual(check_geometry(replace(v, wheels=(
            replace(a, xyz_m=(.19, -.1, -.245)), b)))[0], .81)

    def test_attachments(self):
        v = fixture()
        a = Attachment("rack", (0., 0., .31), (.3, .2, .04), True)
        with self.assertRaisesRegex(ValueError, "rack"):
            check_geometry(replace(v, payload=(a,)))
        check_geometry(replace(v, payload=(replace(a, enabled=False),)))

    def test_unsupported(self):
        with self.assertRaisesRegex(ValueError, "diff"):
            check_geometry(replace(fixture("omni4"), source="carter"))
        with self.assertRaisesRegex(ValueError, "kinematic"):
            build_stage(fixture(), mode="physics")


@unittest.skipUnless(Usd, "requires OpenUSD")
class Generation(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory(prefix="asset test ")
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def test_reopen(self):
        for drive in DRIVES:
            v = replace(fixture(drive), padding_m=.01)
            path = export_vehicle(v, drive+".usda", root=self.root)
            stage = Usd.Stage.Open(str(path))
            self.assertEqual(UsdGeom.GetStageUpAxis(stage), "Z")
            self.assertEqual(UsdGeom.GetStageMetersPerUnit(stage), 1)
            self.assertFalse(stage.GetCompositionErrors())
            self.assertTrue(UsdPhysics.RigidBodyAPI(stage.GetDefaultPrim()).GetKinematicEnabledAttr().Get())
            box, = [p for p in stage.Traverse() if p.HasAPI(UsdPhysics.CollisionAPI)]
            self.assertEqual(box.GetAttribute("xformOp:scale").Get(), Gf.Vec3f(.81,.51,.65))
            for wheel in v.wheels:
                tire = UsdGeom.Cylinder.Get(stage, "/base_link/wheels/"+wheel.id+"/tire")
                self.assertEqual(tire.GetRadiusAttr().Get(), wheel.radius_m)
                matrix = tire.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
                self.assertEqual(matrix.ExtractTranslation(), Gf.Vec3d(*wheel.xyz_m))
                self.assertTrue(Gf.IsClose(matrix.TransformDir(Gf.Vec3d.YAxis()),
                                           Gf.Vec3d(*wheel.axis), 1e-6))
                for name in filter(None, [wheel.drive_joint, wheel.steer_joint]):
                    j = UsdPhysics.RevoluteJoint.Get(stage, "/base_link/joints/"+name)
                    self.assertTrue(j)
                    self.assertFalse(j.GetJointEnabledAttr().Get())
                    self.assertTrue(stage.GetPrimAtPath(j.GetBody1Rel().GetTargets()[0]))
            with self.assertRaises(FileExistsError):
                export_vehicle(v, drive+".usda", root=self.root)

    def test_adjusted_center_and_layout(self):
        v = fixture("dual_steer")
        w, other = v.wheels
        v = replace(v, envelope=replace(v.envelope, length_m=.95, width_m=.7),
                    base_T_center=replace(v.base_T_center, x_m=.04, yaw_rad=.15),
                    wheels=(replace(w, xyz_m=(.21, .12, -.245)), other))
        stage = build_stage(v)
        cube = UsdGeom.Cube.Get(stage, "/base_link/center/envelope")
        matrix = cube.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        for (x,y), (i,j) in zip(v.footprint(), ((1,1),(-1,1),(-1,-1),(1,-1))):
            corner = matrix.Transform(Gf.Vec3d(.5*i,.5*j,0))
            self.assertAlmostEqual(x, corner[0])
            self.assertAlmostEqual(y, corner[1])
        pivot = stage.GetPrimAtPath("/base_link/wheels/"+w.id)
        self.assertEqual(pivot.GetAttribute("xformOp:translate").Get(), Gf.Vec3d(.21,.12,-.245))

    def test_mounts_and_mass(self):
        import numpy as np
        a = Attachment("roof", (.05, 0., .25), (.2, .2, .1), True)
        v = replace(fixture(), sensors=(a,), payload=(replace(a,id="rack",enabled=False),))
        d = dict(mass_kg=35, com_m=(0., .02, .1), inertia_kg_m2=[[2,.1,0],[.1,2,0],[0,0,3]],
                 static_friction=.7, dynamic_friction=.4, restitution=.1)
        for group in ("config", "assets/fixtures"):
            shutil.copytree(ROOT/group, self.root/group)
        path = self.root/"config/vehicles/diff.json"
        raw = json.loads(path.read_text())
        raw["dynamics"] = d
        path.write_text(json.dumps(raw))
        loaded = load_manifest("config/fixture.json", root=self.root)
        stage = build_stage(replace(loaded.vehicle, sensors=v.sensors, payload=v.payload))
        mass = UsdPhysics.MassAPI(stage.GetDefaultPrim())
        self.assertEqual(mass.GetMassAttr().Get(), 35)
        axes = np.array(Gf.Matrix3f(mass.GetPrincipalAxesAttr().Get()))
        np.testing.assert_allclose(axes.T @ np.diag(mass.GetDiagonalInertiaAttr().Get()) @ axes,
                                   d["inertia_kg_m2"], atol=1e-6)
        self.assertTrue(stage.GetPrimAtPath("/base_link/sensors/roof/bounds"))
        self.assertFalse(stage.GetPrimAtPath("/base_link/payload/rack/bounds"))
        box = stage.GetPrimAtPath("/base_link/center/envelope")
        self.assertEqual(box.GetRelationship("material:binding:physics").GetTargets(),
                         ["/base_link/contact"])
        with self.assertRaisesRegex(ValueError, "inertia"):
            build_stage(replace(v, dynamics=dict(d, inertia_kg_m2=np.diag([1.,1.,3.]))))

    def carter(self):
        v = replace(fixture(), source="carter")
        source = self.root/"robot.usda"
        asset = Usd.Stage.CreateNew(str(source))
        UsdGeom.SetStageMetersPerUnit(asset, 1.)
        UsdGeom.SetStageUpAxis(asset, "Z")
        root = UsdGeom.Xform.Define(asset, "/Nova")
        asset.SetDefaultPrim(root.GetPrim())
        body = UsdGeom.Cube.Define(asset, "/Nova/body")
        UsdPhysics.CollisionAPI.Apply(body.GetPrim())
        body.CreateSizeAttr(1.)
        body.AddScaleOp().Set((.81,.51,.65))
        mapping = {}
        for w in v.wheels:
            wheel = UsdGeom.Xform.Define(asset, "/Nova/"+w.id)
            wheel.AddTranslateOp().Set(w.xyz_m)
            joint = UsdPhysics.RevoluteJoint.Define(asset, "/Nova/"+w.drive_joint)
            joint.CreateBody0Rel().SetTargets(["/Nova"])
            joint.CreateBody1Rel().SetTargets([wheel.GetPath()])
            joint.CreateLocalPos0Attr(w.xyz_m)
            joint.CreateAxisAttr("Y")
            mapping[w.drive_joint] = w.drive_joint
        asset.GetRootLayer().Save()
        for group in ("config", "assets/fixtures"):
            shutil.copytree(ROOT/group, self.root/group)
        path = self.root/"config/vehicles/diff.json"
        raw = json.loads(path.read_text())
        raw.update(source="carter", carter=dict(asset_id="mock", version="v1",
                   usd=source.name, root_prim="/Nova", joint_map=mapping))
        path.write_text(json.dumps(raw))
        return load_manifest("config/fixture.json", root=self.root).vehicle

    def test_carter(self):
        v = self.carter()
        source = self.root/v.carter.usd
        before = source.read_bytes()
        dest = export_vehicle(v, "out/car.usda", root=self.root)
        self.assertEqual(before, source.read_bytes())
        self.assertNotIn(str(self.root), dest.read_text())
        stage = Usd.Stage.Open(str(dest))
        self.assertFalse(stage.GetCompositionErrors())
        body = stage.GetPrimAtPath("/base_link/Carter/body")
        self.assertFalse(UsdPhysics.CollisionAPI(body).GetCollisionEnabledAttr().Get())
        with self.assertRaisesRegex(ValueError, "envelope delta"):
            build_stage(replace(v, envelope=replace(v.envelope, length_m=.9)), root=self.root)
        with self.assertRaisesRegex(ValueError, "anchor error"):
            flipped = replace(v.carter, joint_map={"left_drive":"right_drive",
                                                   "right_drive":"left_drive"})
            build_stage(replace(v, carter=flipped), root=self.root)

    def test_asset_boundary(self):
        v = self.carter()
        for name in ("../outside.usda", "https://example.invalid/car.usda", "/tmp/test.usda"):
            with self.assertRaises(ValueError):
                build_stage(replace(v, carter=replace(v.carter, usd=name)), root=self.root)
        layer = self.root/"texture.usda"
        layer.write_text('#usda 1.0\ndef Xform "X" {\n asset a = @https://example.invalid/t.png@\n}\n')
        symlink = self.root/"alias.usda"
        symlink.symlink_to(ROOT/"assets/fixtures/empty.usda")
        with self.assertRaisesRegex(ValueError, "outside root"):
            build_stage(replace(v, carter=replace(v.carter, usd=symlink.name)), root=self.root)
        with self.assertRaisesRegex(ValueError, "relative asset"):
            build_stage(replace(v, carter=replace(v.carter, usd=layer.name)), root=self.root)
