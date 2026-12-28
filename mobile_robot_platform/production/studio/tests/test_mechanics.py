import io
import json
import math
import tempfile
import unittest
from pathlib import Path
from zipfile import ZipFile

import httpx

from studio.mechanics import Structure, controls, selection
from studio.projects import FAB, Draft, Projects
from studio.scenes import Stop
from studio.server import create_app
from vehicle_core.course import read_json, verify_run
from vehicle_core.model import MODELS, load_model
from vehicle_core.workbench import sized_vehicle


class MechanicalDesign(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory(dir="/tmp")
        self.addCleanup(temp.cleanup)
        self.home = Path(temp.name).resolve()
        self.store = Projects(self.home, self.home / "runs", [FAB])
        self.d = self.store.template(next(iter(self.store.sources)))["draft"]

    def test_model_defaults_and_linkage(self):
        size = [960, 620, 750]
        for name in MODELS:
            with self.subTest(model=name):
                base = load_model(sized_vehicle({"model": name}, size))
                for structure in (None, Structure(model=name, values={"wall_mm": 1.5})):
                    model = load_model(selection(name, size, 1.2, structure))
                    self.assertAlmostEqual(model.scan_height, base.scan_height)
                    self.assertAlmostEqual(model.center_x, base.center_x)
                    self.assertAlmostEqual(model.track, base.track)
                    for a, b in zip(model.wheels, base.wheels, strict=True):
                        self.assertAlmostEqual(a.x, b.x)
                        self.assertAlmostEqual(a.y, b.y)
                edited = load_model(
                    selection(name, size, 1.2, Structure(model=name, values={"track": 400}))
                )
                self.assertAlmostEqual(edited.track, 0.4)

    def test_loaded_geometry_is_shared_by_viewer_stations_and_frozen_runs(self):
        for name, overrides in {
            "differential": {"axle": 110},
            "dual_steer": {"steer_limit": 130},
            "mecanum": {"roller_angle": 40},
            "orthogonal_omni": {"yaw_offset": 5},
        }.items():
            with self.subTest(model=name):
                self.d.model = name
                self.d.structure = Structure(
                    model=name,
                    values={
                        **overrides,
                        "diameter": 156,
                        "width": 44,
                        "track": 380,
                        "loaded": True,
                        "load_length": 880,
                        "load_x": 10,
                        "wall_mm": 1.5,
                        "corner_mm": 33,
                    },
                )
                self.d.stops = []
                with self.assertRaisesRegex(ValueError, "goal vehicle footprint"):
                    self.store.check(self.d)
                self.d.stops = [Stop(id="A", face="P01A", gap_mm=160)]
                dock = self.store.check(self.d)["stations"][0]
                self.assertAlmostEqual(
                    math.dist(dock["target"]["station_map"][:2], dock["center"][:2]), 0.61
                )
                saved = self.store.save(self.d)
                self.assertEqual(Draft.model_validate(self.store.list()[0]["draft"]), self.d)
                result = self.store.prepare(saved["id"], 1)
                path = Path(result["path"])
                case = verify_run(path / read_json(path / "batch.json")[0]["run"])
                v = case.model
                self.assertEqual(v, load_model(self.store.vehicle(self.d)))
                self.assertAlmostEqual(v.design.wall_mm, 1.5)
                self.assertAlmostEqual(v.envelope_height, 0.852)
                wheel = v.wheels[0]
                self.assertAlmostEqual(wheel.radius, 0.078)
                if name == "mecanum":
                    self.assertAlmostEqual(math.degrees(wheel.roller_angle), 40)
                if name == "orthogonal_omni":
                    self.assertAlmostEqual(math.degrees(wheel.yaw), -40)
                if name == "dual_steer":
                    self.assertAlmostEqual(math.degrees(wheel.steer_min), -130)
                if name == "differential":
                    self.assertAlmostEqual(v.center_x, -0.11)
                data = self.store.assembly_parts(self.d)
                self.assertAlmostEqual(data["dimensions"]["envelope_height_mm"], 852)
                cargo = next(part for part in data["parts"] if part["name"] == "Payload")
                self.assertEqual(tuple(cargo["size"]), v.payload[:3])
                self.assertAlmostEqual(cargo["position"][0], v.center_x + 0.01)

    def test_export_and_restoring_default(self):
        self.d.structure = Structure(
            model="differential",
            values={
                "optical_windows": False,
                "grip_count": 4,
                "caster_diameter_mm": 120,
                "diameter": 156,
                "hub_bolts": 5,
                "scan_height": 420,
            },
        )
        with ZipFile(io.BytesIO(self.store.assembly(self.d, archive=True))) as archive:
            model = load_model(json.loads(archive.read("vehicle.json")))
            self.assertEqual(model, load_model(self.store.vehicle(self.d)))
            self.assertEqual(model.design.grip_count, 4)
            self.assertFalse(model.design.optical_windows)
            self.assertEqual(model.design.caster_diameter_mm, 120)
            self.assertAlmostEqual(model.scan_height, 0.42)
            self.assertEqual(archive.read("vehicle.glb")[:4], b"glTF")
            self.assertIn(b"156.0", archive.read("interfaces.csv"))
        self.d.structure = None
        self.assertNotIn("design", self.store.vehicle(self.d))

    def test_invalid_or_wrong_chassis_parameters_rejected(self):
        self.assertNotIn("caster_track_mm", controls("dual_steer")["controls"])
        for values in (
            {"roller_angle": 45},
            {"caster_track_mm": 490},
            {"vent_count": 5.1},
            {"unknown": 1},
            {"loaded": 1},
            {"diameter": True},
            {"diameter": -1},
            {"track": 10},
        ):
            with self.subTest(values=values), self.assertRaises(ValueError):
                self.d.structure = Structure(model="differential", values=values)
                self.store.vehicle(self.d)
        self.d.structure = Structure(model="mecanum")
        with self.assertRaisesRegex(ValueError, "不匹配"):
            self.store.vehicle(self.d)
        self.d.model = "original"
        with self.assertRaisesRegex(ValueError, "只读"):
            self.store.vehicle(self.d)


class AssemblyApi(unittest.IsolatedAsyncioTestCase):
    async def test_native_part_meshes_match_export_geometry(self):
        with tempfile.TemporaryDirectory(dir="/tmp") as tmp:
            home = Path(tmp)
            app = create_app(home, home / "runs")
            async with httpx.AsyncClient(
                transport=httpx.ASGITransport(app=app),
                base_url="http://localhost",
                headers={"X-MRP-Studio": "1"},
            ) as client:
                template = (await client.get("/api/start")).json()["templates"][0]
                self.assertEqual(set(template["structures"]), set(MODELS))
                d = template["draft"]
                d["structure"] = {"model": "differential", "values": {"grip_count": 3, "diameter": 156}}
                native = (await client.post("/api/assembly/parts", json=d)).raise_for_status().json()
                self.assertEqual(sum(p["name"].startswith("Grip") for p in native["parts"]), 3)
                self.assertLess(len(native["meshes"]), len(native["parts"]))
                for mesh in native["meshes"]:
                    self.assertEqual(len(mesh["indices"]) % 3, 0)
                    self.assertLess(max(mesh["indices"]), len(mesh["vertices"]) // 3)
                d["structure"]["values"]["grip_count"] = 15
                self.assertEqual((await client.post("/api/assembly/parts", json=d)).status_code, 422)
