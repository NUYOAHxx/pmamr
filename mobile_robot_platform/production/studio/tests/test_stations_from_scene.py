import json
import math
import unittest
from pathlib import Path
from unittest.mock import patch

from pxr import Usd, UsdGeom, UsdPhysics

from studio.scenes import Stop, targets
from tools import stations_from_scene as generator
from tools.stations_from_scene import stations
from vehicle_core.course import Grid, load_case
from vehicle_core.model import Pose

ROOT = Path(__file__).resolve().parents[2]
FAB = ROOT / "scenes" / "FAB"


class StationsFromScene(unittest.TestCase):
    def test_fab_stations_match_reviewed_faces(self):
        stops, report = stations(FAB / "course.json")
        self.assertEqual(len(stops), 9)
        self.assertEqual(len(report), 9)
        self.assertEqual(len({stop["id"] for stop in stops}), 9)
        reviewed = json.loads((FAB / "faces.json").read_text(encoding="utf-8"))["targets"]
        for stop in stops:
            self.assertEqual(set(stop), {"id", "machine_root", "side", "gap_mm", "station_map"})
            same = [row for row in reviewed if row["machine_root"] == stop["machine_root"]
                    and abs((stop["station_map"][2] - row["station_map"][2] + math.pi) % (2 * math.pi) - math.pi) < 1e-6]
            self.assertTrue(same, stop)
            face = min(same, key=lambda row: math.hypot(stop["station_map"][0] - row["station_map"][0],
                                                        stop["station_map"][1] - row["station_map"][1]))
            self.assertLess(math.hypot(stop["station_map"][0] - face["station_map"][0],
                                       stop["station_map"][1] - face["station_map"][1]), 0.1, stop)
            self.assertEqual(stop["gap_mm"], face["gap_mm"])
        raw = json.loads((FAB / "course.json").read_text(encoding="utf-8"))
        accepted = targets([Stop(**stop) for stop in stops], raw, False, None)
        self.assertEqual([row["id"] for row in accepted], [stop["id"] for stop in stops])

    def test_disconnected_boxes_do_not_offer_a_face_in_the_gap(self):
        case = load_case(FAB / 'course.json')
        model = case.model
        half = model.envelope_pose(Pose(0, 0, 0))[1:]
        shape = [[(x, y) for x in (0, 1) for y in (start, start + 1)] for start in (-2, 1)]
        # An unrelated occupied map cell in the opening cannot authenticate a machine face.
        with patch.object(Grid, 'footprint_free', return_value=True), \
                patch.object(generator, 'face_blocked', return_value=False), \
                patch.object(generator, 'surface_present', side_effect=lambda grid, p, d: abs(p[1]) < 1):
            best, _ = generator.best_station('A', '/A', shape, model, case.planning_grid,
                                             0.05, 120, 0.5, 2, half)
        self.assertIsNone(best)

    def test_mesh_opening_and_overhead_bridge(self):
        stage = Usd.Stage.CreateInMemory()
        mesh = UsdGeom.Mesh.Define(stage, '/machine/front')
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
        # One concave face with a lintel above the vehicle height band.
        mesh.CreatePointsAttr([(0, y, z) for y, z in [(-2, 0), (-1, 0), (-1, 2), (1, 2),
                                                     (1, 0), (2, 0), (2, 3), (-2, 3)]])
        mesh.CreateFaceVertexCountsAttr([8])
        mesh.CreateFaceVertexIndicesAttr(list(range(8)))
        mesh.CreateExtentAttr([(-1, -3, 0), (1, 3, 3)])
        faces = generator.scene_faces(stage, '/machine')
        frame = Pose(0, 0, 0)
        outline = [(0, -2), (1, -2), (1, 2), (0, 2)]
        for height, expected in [(1, [(-2, -1), (1, 2)]), (3, [(-2, 2)])]:
            shape = generator.to_map(faces, frame, 0, height)
            spans = [(lo, hi) for d, _, lo, hi in generator.supported_faces(shape, outline)
                     if d == (1, 0)]
            self.assertEqual(spans, expected)

    def test_bad_roots_do_not_hide_valid_machine(self):
        case = load_case(FAB / 'course.json')
        roots = case.settings['coverage']['machine_roots']
        valid = roots[0]
        roots[:] = ['/missing', '/empty', '/high', valid]
        stage = Usd.Stage.Open(str(case.assets['usd']))
        stage.SetEditTarget(stage.GetSessionLayer())
        UsdGeom.Xform.Define(stage, '/empty')
        cube = UsdGeom.Cube.Define(stage, '/high')
        cube.AddTranslateOp().Set((0, 0, 100))
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        with patch.object(generator, 'load_case', return_value=case), \
                patch.object(Usd.Stage, 'Open', return_value=stage):
            stops, report = stations(FAB / 'course.json')
        self.assertEqual([s['machine_root'] for s in stops], [valid])
        self.assertEqual(len(report), 4)
        for root, line in zip(roots[:3], report[:3], strict=True):
            self.assertIn(root, line)
            self.assertIn('未生成工位', line)

    def test_continuous_corridor_and_partial_last_step(self):
        class TinyModel:
            def base(self, pose):
                return pose

            def envelope_pose(self, pose):
                return pose, 0.003, 0.003

        pose = Pose(0.2, 0.05, 0)
        model = TinyModel()
        data = bytearray([1] * 3000)
        for cell, minimum in [(17, 0.05), (13, 0.075)]:
            with self.subTest(cell=cell):
                blocked = data.copy()
                blocked[5 * 300 + cell] = 101
                grid = Grid(300, 10, 0.01, [0, 0, 0], bytes(blocked))
                self.assertIsNone(generator.corridor(pose, (1, 0), model, grid, 0, minimum, 0.075))
                if cell == 13:
                    length = generator.corridor(pose, (1, 0), model, grid, 0, 0.05, 0.075)
                    self.assertGreaterEqual(length, 0.056)
                    self.assertLess(length, 0.057)
        grid = Grid(300, 10, 0.01, [0, 0, 0], bytes(data))
        self.assertEqual(generator.corridor(pose, (1, 0), model, grid, 0, 0.075, 0.075), 0.075)

    def test_gap_must_clear_static_margin(self):
        with self.assertRaisesRegex(ValueError, "静态安全余量"):
            stations(FAB / "course.json", gap_mm=50)


if __name__ == "__main__":
    unittest.main()
