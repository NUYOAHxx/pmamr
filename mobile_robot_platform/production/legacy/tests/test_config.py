"""M01, M02, M04 plus strict schema, units and wheel layout regressions."""
import json
import math
import shutil
import subprocess
import sys
import tempfile
import unittest
from dataclasses import FrozenInstanceError
from pathlib import Path

from core.config import ROOT, ConfigError, load_manifest
from core.models import Pose2D


class ConfigTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name) / "copy with spaces"
        for folder in ("config", "assets/fixtures"):
            shutil.copytree(ROOT / folder, self.root / folder)
        self.manifest = "config/fixture.json"

    def read(self):
        return load_manifest(self.manifest, root=self.root)

    def edit(self, file, **changes):
        target = self.root / "config" / (file + ".json")
        data = json.loads(target.read_text())
        data.update(changes)
        target.write_text(json.dumps(data))
        return data

    def reject(self, file, **changes):
        path = self.root / "config" / (file + ".json")
        before = path.read_bytes()
        try:
            self.edit(file, **changes)
            with self.assertRaises(ConfigError):
                self.read()
        finally:
            path.write_bytes(before)

    def test_copy_with_no_parent_imports(self):
        shutil.copytree(ROOT / "core", self.root / "core")
        subprocess.run([sys.executable, "-B", "-S", "-m", "core", "validate",
                        "--manifest", self.manifest], cwd=self.root, env={},
                       check=True, capture_output=True)

    def test_fixtures(self):
        drives = set()
        for file in (self.root / "config").glob("fixture*.json"):
            c = load_manifest(file.relative_to(self.root), root=self.root)
            drives.add(c.vehicle.drive)
            self.assertEqual((c.dataset, c.seed, len(c.mission.goals)), ("fixture",42,9))
            self.assertEqual(c.vehicle.wheels[0].radius_m, .08)
            self.assertEqual(c.limits.steer_radps, math.pi/2)
            self.assertAlmostEqual(c.limits.yaw_radps, math.pi/3)
            self.assertEqual(c.profile.reset_tolerance_m, .001)
            with self.assertRaises(FrozenInstanceError):
                c.seed = 43
        self.assertEqual(drives, {"diff", "dual_steer", "omni4", "mecanum"})

    def test_schema(self):
        self.reject("fixture", dataset="formal")
        self.reject("fixture", schema_version=True)
        self.reject("fixture", run_id="../escape")
        self.reject("fixture", typo=0)
        self.reject("mission", mode="return")
        self.reject("profile", mode="physics")
        self.reject("vehicles/diff", source="carter")
        for value in (True, 0, -1, "60", math.inf, math.nan):
            self.reject("limits", yaw_degps=value)
        path = self.root / "config/limits.json"
        path.write_text('{"forward_mps": 1,' + path.read_text()[1:])
        with self.assertRaisesRegex(ConfigError, "duplicate"):
            self.read()

    def test_dependencies(self):
        for name in ("https://example.invalid/map", "/etc/hosts", "../outside"):
            self.reject("scene", usd=name)
        outside = self.root.parent / "outside.usda"
        usd = self.root / "assets/fixtures/empty.usda"
        usd.rename(outside)
        usd.symlink_to(outside)
        with self.assertRaisesRegex(ConfigError, "path"):
            self.read()
        usd.unlink()
        usd.write_text(outside.read_text() + '\nasset texture = @https://example.invalid/a@')
        with self.assertRaisesRegex(ConfigError, "USDA"):
            self.read()

    def test_map(self):
        scene = self.read().scene
        self.assertEqual(scene.pixel_center(0, 0), Pose2D(-3.75, 3.75, 0))
        yaml = scene.map_yaml.read_text()
        for old,new in [("grid.pgm","missing.pgm"),("0.65","0.1"),("0.5","0")]:
            scene.map_yaml.write_text(yaml.replace(old,new))
            with self.assertRaises(ConfigError):
                self.read()
        scene.map_yaml.write_text(yaml.replace("0.0]",str(math.pi/2)+"]"))
        self.assertAlmostEqual(self.read().scene.pixel_center(15,0).x_m, -4.25)
        scene.map_pgm.write_bytes(b"P5\n2 1\n255\n\x0a\x23")
        self.assertEqual(self.read().scene.width,2)
        scene.map_pgm.write_bytes(b"P5\n2 1\n255\n\x0a")
        with self.assertRaisesRegex(ConfigError,"raster"):
            self.read()
        scene.map_pgm.unlink()
        with self.assertRaises(ConfigError):
            self.read()

    def test_registration(self):
        self.reject("scene", control_points=[])
        self.reject("scene", world_T_map=dict(x_m=0,y_m=1,yaw_deg=90))
        self.reject("scene", world_T_map=dict(x_m=0,y_m=0,yaw=0))

    def test_envelope_padding_and_payload(self):
        self.edit("vehicles/diff", padding_mm=10)
        robot = self.read().vehicle
        self.assertEqual(robot.footprint()[0], (.405,.255))
        self.assertEqual(robot.envelope.height_m,.65)
        self.assertAlmostEqual(robot.footprint(True)[0][0],.415)
        self.assertAlmostEqual(robot.footprint(True)[0][1],.265)
        self.reject("vehicles/diff", envelope_mm=dict(length=810,width=440,height=650))
        self.reject("vehicles/diff", payload=[dict(id="roof", enabled=True,
                                                   xyz_mm=[0,0,325],size_mm=[20,20,10])])

    def test_wheel_validation(self):
        group = self.edit("vehicles/diff")["wheels"]
        for key,value in (("count",3),("track_mm",390),("track_pair",["left","missing"])):
            self.reject("vehicles/diff", wheels={**group,key:value})
        for key,value in (("drive_joint","right_drive"),("diameter_mm",0),("axis",[0,0,0]),
                          ("drive_sign",True),("id","right")):
            wheels = [{**group["items"][0], key:value}, group["items"][1]]
            self.reject("vehicles/diff", wheels={**group,"items":wheels})

    def test_nonstandard_steering(self):
        self.manifest = "config/fixture_dual_steer.json"
        group = self.edit("vehicles/dual_steer")["wheels"]
        group["items"][0]["xyz_mm"] = [175,-90,-245]
        self.edit("vehicles/dual_steer",wheels=group)
        self.assertEqual(self.read().vehicle.wheels[0].xyz_m, (.175,-.09,-.245))
        group["items"][0]["xyz_mm"] = [175,175,-245]
        self.reject("vehicles/dual_steer",wheels=group)
        group["items"][0]["xyz_mm"] = group["items"][1]["xyz_mm"]
        self.reject("vehicles/dual_steer",wheels=group)

    def test_goals(self):
        goals = self.edit("mission")["goals"]
        self.reject("mission",goals=goals[:-1])
        self.reject("mission",goals=goals[:-1]+goals[:1])
        goals[0].update(approach_yaw_deg=90,approach_length_m=.2)
        self.reject("mission",goals=goals)
        goals[0].update(approach_yaw_deg=0,pre_pose=dict(x_m=1.2,y_m=-1,yaw_deg=0))
        self.reject("mission",goals=goals)
        goals[0].pop("pre_pose")
        self.edit("mission",goals=goals)
        self.assertAlmostEqual(self.read().mission.goals[0].pre_pose.x_m,.8)

    def test_offset_and_inverse(self):
        self.edit("vehicles/diff",base_T_center=dict(x_m=.1,y_m=0,z_m=0,yaw_deg=0))
        self.edit("mission",start=dict(reference="base_link",x_m=1,y_m=2,yaw_deg=90))
        center = self.read().mission.start.center_pose
        self.assertEqual(center, Pose2D(1,2.1,math.pi/2))
        self.edit("mission",start=dict(x_m=1,y_m=2.1,yaw_deg=90))
        self.assertEqual(self.read().mission.start.base_pose, Pose2D(1,2,math.pi/2))

    def test_carter_declaration_only(self):
        asset = dict(asset_id="synthetic",version="0.1",usd="assets/fixtures/empty.usda",
                     root_prim="/Fixture",joint_map=dict(left_drive="Left",right_drive="Right"))
        self.edit("vehicles/diff", source="carter", carter=asset)
        self.assertEqual(self.read().vehicle.carter.root_prim, "/Fixture")
        self.reject("vehicles/diff",carter={**asset,"joint_map":{}})
        self.reject("vehicles/diff",carter={**asset,"usd":"https://invalid/fixture.usda"})

    def test_optional_dynamics(self):
        data = dict(mass_kg=50,com_m=[0,0,0],inertia_kg_m2=[[1,0,0],[0,1,0],[0,0,2]],
                    static_friction=.8,dynamic_friction=.5,restitution=.1)
        self.edit("vehicles/diff",dynamics=data)
        self.assertEqual(self.read().vehicle.dynamics["com_m"],(0,0,0))
        self.reject("vehicles/diff",dynamics={**data,"mass_kg":0})
        self.reject("vehicles/diff",dynamics={**data,"dynamic_friction":1})
        for matrix in ([[1,0,0],[0,1,0],[0,0,3]], [[1,0,0],[0,1,0],[0,0,0]],
                       [[1,0,0],[1,1,0],[0,0,1]]):
            self.reject("vehicles/diff",dynamics={**data,"inertia_kg_m2":matrix})
