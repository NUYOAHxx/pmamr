"""Integration checks against the platform's fixture manifests."""
import io
import json
import math
import tempfile
import unittest
from contextlib import redirect_stdout
from dataclasses import replace
from pathlib import Path

from core.config import load_manifest
from core.kinematics import KinematicsError
from core.models import Pose2D
from preview.__main__ import export, main
from preview.trajectory import simulate


DIFF = "config/fixture.json"


class PreviewTests(unittest.TestCase):
    def test_all_chassis(self):
        for drive in ("diff", "mecanum", "omni4", "dual_steer"):
            with self.subTest(drive=drive):
                config = load_manifest(DIFF if drive == "diff" else f"config/fixture_{drive}.json")
                case = simulate(config)
                self.assertEqual(case["drive"], drive)
                self.assertEqual([w["xy_m"] for w in case["wheels"]],
                                 [w.xyz_m[:2] for w in config.vehicle.wheels])
                self.assertGreater(case["summary"]["center_path_m"], .5)
                self.assertGreater(case["summary"]["turn_deg"], 0)
                self.assertEqual(case["summary"]["steering_s"] > 0, drive == "dual_steer")
                for f in case["frames"]:
                    self.assertEqual(len(f["steer_rad"]), len(case["wheels"]))
                    self.assertEqual(len(f["wheel_radps"]), len(case["wheels"]))

    def test_lateral(self):
        with self.assertRaises(KinematicsError):
            simulate(load_manifest(DIFF), motion="lateral")
        dual = simulate(load_manifest("config/fixture_dual_steer.json"), motion="lateral")
        waiting = [f for f in dual["frames"] if f["status"] == "steering"]
        self.assertTrue(waiting)
        self.assertTrue(all(f["center"] == (0, 0, 0) for f in waiting))
        self.assertGreater(dual["frames"][-1]["center"][1], .1)

    def test_offset_padding_and_position(self):
        config = load_manifest(DIFF)
        v = replace(config.vehicle, base_T_center=Pose2D(.1, 0, 0), padding_m=.01)
        case = simulate(replace(config, vehicle=v), 1, "spin")
        self.assertEqual(case["frames"][0]["base"], (-.1, 0, 0))
        self.assertAlmostEqual(case["frames"][0]["left_m"], .245)
        self.assertAlmostEqual(case["frames"][-1]["center"][1], .1*math.sin(3*math.pi/4))

    def test_headless(self):
        stream = io.StringIO()
        with redirect_stdout(stream):
            main(["--manifest", DIFF, "--motion", "straight", "--headless", "--aisle-mm", "600"])
        result = json.loads(stream.getvalue())
        self.assertNotIn("folder", result)
        self.assertAlmostEqual(result["cases"][0]["summary"]["clearance_lower_m"], .045)

    def test_export(self):
        case = simulate(load_manifest(DIFF), motion="straight")
        case["manifest"] = "</script>"
        with tempfile.TemporaryDirectory(prefix="preview fixture ") as folder:
            out = export([case], folder)
            self.assertNotEqual(out, export([case], folder))
            self.assertEqual(out.parent, Path(folder) / "runs")
            html = (out / "index.html").read_text(encoding="utf-8")
            self.assertNotIn("__PREVIEW_DATA__", html)
            self.assertIn(r"\u003c/script>", html)
            data = json.loads((out / "preview.json").read_text(encoding="utf-8"))
            self.assertEqual(data[0]["drive"], "diff")
