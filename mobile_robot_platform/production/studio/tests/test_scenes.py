import math
import tempfile
import unittest
from pathlib import Path

from studio.projects import FAB, Draft, Projects
from studio.scenes import Layout, Pair, Stop, geometry, registration, scene_info
from vehicle_core.course import digest, read_json, verify_run, write_json
from vehicle_core.model import Pose


def anchors():
    return [
        Pair(prim="/Site/P" + str(i), world=[x, y], map_xy=[2 - y, 3 + x])
        for i, (x, y) in enumerate([(0, 0), (0, 2), (2, 0), (3, 2)])
    ]


class RegistrationTests(unittest.TestCase):
    def test_rotated_fit_uses_world_to_map(self):
        result = registration(anchors())
        self.assertTrue(result["ok"])
        for value, expected in zip(result["transform"], [2.0, 3.0, math.pi / 2], strict=True):
            self.assertAlmostEqual(value, expected)
        self.assertLess(max(result["errors"]), 1e-9)

    def test_rejects_bad_geometry_and_duplicate_prims(self):
        rows = anchors()
        with self.assertRaises(ValueError):
            registration(rows[:2])
        with self.assertRaises(ValueError):
            registration([*rows, rows[0]])
        for i, pair in enumerate(rows):
            pair.world = (i, 2 * i)
        with self.assertRaisesRegex(ValueError, "共线"):
            registration(rows)

    def test_outlier_and_reflection_not_accepted(self):
        pairs = anchors()
        pairs[-1].map_xy = (0.01, 6.0)
        self.assertFalse(registration(pairs)["ok"])
        for p in pairs:
            p.map_xy = (p.world[0], -p.world[1])
        self.assertFalse(registration(pairs)["ok"])


class Scenes(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(dir="/tmp")
        self.addCleanup(tmp.cleanup)
        self.home = Path(tmp.name).resolve()
        self.site = self.home / "site.json"
        site = read_json(FAB)
        for key in ["usd", "map_image", "map_yaml"]:
            site[key] = str(FAB.parent / site[key])
        write_json(self.site, site)
        self.store = Projects(self.home, self.home / "r", [FAB, self.site])
        self.fab_key, self.site_key = self.store.sources
        self.d = self.store.template(self.fab_key)["draft"]
        self.scene = scene_info(True, {}, None)
        self.layout = Layout.model_validate(self.scene["defaults"])

    def freeze(self):
        p = self.store.save(self.d)
        restored = Draft.model_validate(self.store.list()[0]["draft"])
        self.assertEqual(restored, self.d)
        return Path(self.store.prepare(p["id"], p["revision"])["path"])

    def test_blocks_and_usd_correspond_without_source_mutation(self):
        before = digest(FAB.parent / "FAB.usda")
        self.d.layout = Layout.model_validate(
            {**self.scene["defaults"], "blocks": [{"x": 1200, "y": 1000, "w": 500, "h": 340, "yaw": 33}]}
        )
        folder = self.freeze()
        c = verify_run(folder)
        self.assertEqual(c.grid.at(*c.grid.coordinates(1.2, 1.0)), 100)
        self.assertIn("Block01", c.assets["usd"].read_text())
        self.assertIn("/FAB/Block01", c.settings["coverage"]["obstacle_roots"])
        self.assertEqual(c.assets["usd"].parent.name, folder.name)
        self.assertEqual(digest(FAB.parent / "FAB.usda"), before)

    def test_station_follows_machine_and_is_recomputed_for_size(self):
        self.d.layout = self.layout
        self.d.stops = [Stop(id="A", face="P01A", gap_mm=120)]
        center = self.store.check(self.d)["stations"][0]["center"]
        self.layout.offsets[0] = (150, 0, 0)
        shifted = self.store.check(self.d)["stations"][0]["center"]
        self.assertAlmostEqual(shifted[0] - center[0], 0.15)
        self.d.size = (845, 510, 650)
        longer = self.store.check(self.d)["stations"][0]["center"]
        self.assertAlmostEqual(math.dist(shifted[:2], longer[:2]), 0.0025)
        self.layout.offsets[0] = (150, 0, 5)
        self.assertAlmostEqual(
            geometry(self.layout)[4][0]["station_map"][2] - center[2], math.radians(5)
        )

    def test_station_route_and_map_goal_keep_library(self):
        from studio.projects import Route
        self.d.layout = self.layout
        self.d.stops = [Stop(id=k, face=k, gap_mm=120) for k in ("P01A", "P03A")]
        self.d.route = Route(ids=["P03A", "P01A"], cycles=2)
        self.d.entry_mm = 250
        root = self.freeze()
        state = read_json(root / "mission.json")
        self.assertEqual(len(state["tasks"]), 4)
        first = verify_run(root / "leg0001")
        comp = first.settings["comparison"]
        self.assertEqual(comp["target"]["id"], "P03A")
        self.assertIn("machine_root", comp["target"])
        self.assertNotIn("entry_distance_m", comp)
        self.d.route = None
        self.d.single_goal = True
        root = self.freeze()
        self.assertNotIn("comparison", verify_run(root).settings)
        self.assertEqual(len(read_json(root / "studio.json")["draft"]["stops"]), 2)

    def test_adaptive_multi_station_batch(self):
        self.d.stops = [Stop(id=k, face=k, gap_mm=120) for k in ("P01A", "P03A")]
        self.d.entry_mm = 250
        self.d.layout = self.layout
        expected = self.store.check(self.d)["stations"]
        root = self.freeze()
        rows = read_json(root / "batch.json")
        self.assertEqual(len(rows), 2)
        for row, info in zip(rows, expected, strict=True):
            case = verify_run(root / row["run"])
            self.assertEqual(case.settings["comparison"]["target"], info["target"])
            self.assertEqual(case.nav_goal, Pose(*info["gate"]))
            self.assertNotEqual(case.nav_goal, case.goal)
        self.assertFalse((root / "ros.request").exists())

    def test_overlap_and_outside_rejected(self):
        for dx in (4700, -3000):
            self.layout.offsets[0] = (dx, 0, 0)
            with self.assertRaises(ValueError):
                geometry(self.layout)

    def test_site_anchors_are_validated_at_freeze(self):
        self.d = self.store.template(self.site_key)["draft"]
        self.d.anchors = [
            Pair(prim=a["prim"], world=[a["map_xy"][0] - 1, a["map_xy"][1]], map_xy=a["map_xy"])
            for a in self.scene["anchors"]
        ]
        before = digest(self.site)
        case = verify_run(self.freeze())
        self.assertAlmostEqual(case.map_from_world.x, 1.0)
        self.assertEqual(digest(self.site), before)
        self.d.anchors[1].world = (77, 77)
        with self.assertRaisesRegex(ValueError, "残差"):
            self.freeze()

    def test_unaudited_site_target_and_invalid_layout_rejected(self):
        self.d = self.store.template(self.site_key)["draft"]
        self.d.stops = [Stop(id="A", machine_root="/FAB/Ghost", station_map=(4, 5, 0), gap_mm=120)]
        with self.assertRaisesRegex(ValueError, "已审核"):
            self.store.check(self.d)
        self.d.layout = self.layout
        with self.assertRaisesRegex(ValueError, "只读"):
            self.store.check(self.d)

    def test_site_target_uses_surface_not_goal_center(self):
        self.d = self.store.template(self.site_key)["draft"]
        self.d.stops = [Stop(**self.scene["faces"][0])]
        row = self.store.check(self.d)["stations"][0]
        self.assertAlmostEqual(math.dist(row["center"][:2], row["target"]["station_map"][:2]), 0.54)
        self.d.stops[0].gap_mm = 100
        with self.assertRaisesRegex(ValueError, "P01A：机台净距须大于静态净距 100 mm"):
            self.store.check(self.d)

    def test_generated_clear_probe_follows_new_start(self):
        x, y, _ = self.d.start
        self.d.layout = Layout.model_validate(
            {
                **self.scene["defaults"],
                "blocks": [{"x": x * 1000, "y": y * 1000, "w": 400, "h": 400, "yaw": 0}],
            }
        )
        with self.assertRaisesRegex(ValueError, "start vehicle footprint"):
            self.store.check(self.d)
        self.d.start = (2.0, 1.0, 0.0)
        case = verify_run(self.freeze())
        probes = case.settings["coverage"]["overlap_probes"]
        self.assertEqual(
            [p["map_xyz"][:2] for p in probes if p["expected_obstacle_root"] is None], [[2.0, 1.0]]
        )

    def test_reject_replaced_anchor_even_when_fit_is_exact(self):
        self.d = self.store.template(self.site_key)["draft"]
        self.d.anchors = [Pair(**a, world=a["map_xy"]) for a in self.scene["anchors"]]
        self.d.anchors[1].prim = "/FAB/Other"
        with self.assertRaisesRegex(ValueError, "全部配准锚点"):
            self.store.check(self.d)

    def test_station_distance_for_each_chassis(self):
        self.d.stops = [Stop(id="test", face="P01A", gap_mm=150)]
        for model in ("differential", "dual_steer", "mecanum", "orthogonal_omni"):
            with self.subTest(model=model):
                self.d.model = model
                station = self.store.check(self.d)["stations"][0]
                face = station["target"]["station_map"]
                center = station["center"]
                self.assertAlmostEqual(math.dist(center[:2], face[:2]), self.d.size[0] / 2000 + 0.15)
                self.assertAlmostEqual(center[2], face[2])

    def test_old_project_defaults_to_single_goal(self):
        legacy = self.d.model_dump(exclude={"layout", "anchors", "stops", "entry_mm"})
        self.d = Draft.model_validate(legacy)
        self.assertEqual(self.store.check(self.d)["stations"], [])
        self.assertEqual(verify_run(self.freeze()).goal, Pose(*self.d.goal))
