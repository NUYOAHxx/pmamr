import json
import os
import tempfile
import unittest
from pathlib import Path

from studio.history import list_runs, read_run

SUMMARY = {"id", "kind", "status", "mtime"}
ROW = {
    "run",
    "model",
    "target",
    "status",
    "reason",
    "position_error_mm",
    "shortest_yaw_error_deg",
    "sim_s",
}
FAB = Path(__file__).resolve().parents[2] / "dist" / "FAB-p01"


class HistoryTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        # The system temp directory on macOS may itself use the /var alias.
        self.parent = Path(temp.name).resolve()

    def folder(self, name, **files):
        root = self.parent / name
        root.mkdir(parents=True)
        for key, value in files.items():
            (root / (key + ".json")).write_text(json.dumps(value), encoding="utf-8")
        return root

    @unittest.skipUnless((FAB / "results.csv").is_file(), "可选的本地 FAB-p01 样本未安装")
    def test_real_screen_export(self):
        run = read_run(FAB)
        self.assertEqual((run["kind"], run["status"]), ("screen", "screened"))
        self.assertEqual(run["counts"], {"screened": 666, "rejected": 534})
        self.assertEqual(run["metrics"]["预筛模式"], "2D")
        self.assertEqual(run["total"], len(run["rows"]))
        self.assertEqual(len(run["rows"]), 1200)
        self.assertTrue(all(set(row) == ROW for row in run["rows"]))
        self.assertEqual(run["rows"][0]["target"], "P01A")
        self.assertEqual(run["rows"][0]["position_error_mm"], "")
        json.dumps(run, allow_nan=False)

    def test_audit_distinguishes_query_and_shape(self):
        from studio.history import trial_audit
        root=self.folder('audit',isaac_preflight_failure=dict(reason='probe failure',
            colliders=dict(obstacles={'/A':['/A/mesh','/A/box']},geometry={
                '/A/mesh':dict(type='Mesh',enabled=True,approximation='none'),
                '/A/box':dict(type='Mesh',enabled=True,approximation='boundingCube'),
                '/A/off':dict(type='Cube',enabled=False)}),
            probes=[dict(probe='overlap',hits=['/A/mesh','/Other'],half_extents_m=[.3,.2,1])]))
        data=trial_audit(root)
        self.assertEqual(data['boxes'],1)
        self.assertEqual(data['missing'],['/A/box'])
        self.assertEqual(data['unexpected'],['/Other'])
        self.assertEqual(data['probes'][0]['size_mm'],[600,400,2000])
        self.assertTrue(data['failure'])

    def test_single_prepared_and_evaluated(self):
        case = {
            "vehicle": {"model": "omni"},
            "comparison": {"target": {"id": "A1"}},
            "usd": "/absent.usd",
        }
        root = self.folder("new", case=case, manifest={})
        old = self.folder(
            "old",
            evaluation={
                "status": "passed",
                "vehicle": "diff",
                "position_error_mm": 0,
                "shortest_yaw_error_deg": 1.25,
                "settled_seconds": 2,
            },
        )
        self.folder("intermediate/nested", evaluation={"status": "passed"})
        os.utime(old, (1, 1))
        before = {f: f.stat().st_mtime_ns for f in self.parent.rglob("*")}
        runs = list_runs(self.parent)
        self.assertEqual([r["id"] for r in runs], ["new", "old"])
        self.assertTrue(all(set(r) == SUMMARY and isinstance(r["mtime"], float) for r in runs))
        self.assertEqual(runs[0]["status"], "prepared")
        self.assertEqual(
            read_run(root)["rows"][0],
            {
                "run": "new",
                "model": "omni",
                "target": "A1",
                "status": "prepared",
                "reason": "",
                "position_error_mm": "",
                "shortest_yaw_error_deg": "",
                "sim_s": "",
            },
        )
        detail = read_run(old)
        self.assertEqual({k: detail[k] for k in SUMMARY}, runs[1])
        self.assertEqual(detail["counts"], {"passed": 1})
        self.assertEqual(detail["rows"][0]["model"], "diff")
        self.assertEqual(detail["rows"][0]["position_error_mm"], 0)
        self.assertEqual(detail["metrics"]["航向误差（°）"], 1.25)
        self.assertEqual(before, {f: f.stat().st_mtime_ns for f in self.parent.rglob("*")})

    def test_parameter_drift_shown_without_granting_verdict(self):
        audit = dict(status='mismatch', checked=42, differences={
            'controller_server.FollowPath.max_vel_x': dict(expected=1.2, actual=.8)})
        root = self.folder('drift', manifest={}, ros_trial={'navigation_readback': audit})
        detail = read_run(root)
        self.assertEqual(detail['status'], 'pending')
        self.assertIn('不一致', detail['metrics']['Nav2 启动参数'])
        self.assertEqual(detail['metrics']['参数偏差 controller_server.FollowPath.max_vel_x'], '冻结 1.2 · 节点 0.8')

    def test_requests_never_count_as_a_verdict(self):
        root = self.folder("changes", manifest={}, ros_trial={"travel_changes": [
            {"controller":"Maneuver","reason":"bend"}, {"controller":"FollowPath","reason":"clear"},
            {"controller":"Maneuver","reason":"obstacle"}]})
        detail = read_run(root)
        self.assertEqual(detail["status"], "pending")
        self.assertEqual(detail["counts"], {"pending":1})
        self.assertIn("弯道 1 次，前方净距不足 1 次",detail["metrics"]["全向机动请求"])

    def test_verdict_requires_evaluation_and_halt_takes_precedence(self):
        pending = self.folder("raw", manifest={}, isaac_result={"status": "done"})
        self.assertEqual(read_run(pending)["status"], "pending")
        failed = self.folder("failed", evaluation={"status": "failed", "ros_fault": "timeout"})
        self.assertEqual(read_run(failed)["rows"][0]["reason"], "timeout")
        invalid = self.folder("invalid", evaluation={"status": "done"})
        self.assertEqual(read_run(invalid)["status"], "invalid")
        stopped = self.folder("stopped", halt={"reason": "stop"})
        self.assertEqual(read_run(stopped)["counts"], {"halted": 1})
        (stopped / "evaluation.json").write_text('{"status":"passed"}')
        result = read_run(stopped)
        self.assertEqual(result["status"], "halted")
        self.assertEqual(result["metrics"]["中止原因"], "stop")

    def test_batch_snapshot_counts_beyond_row_limit(self):
        root = self.folder("batch")
        (root / "results.csv").write_text(
            "\ufeffrun,status,screen_mode,reason,sim_s\r\n"
            + "r,passed,2D,,1.25\r\n" * 5000
            + 'last,failed,2D,"a,b",\r\n'
        )
        detail = read_run(root)
        self.assertEqual((detail["kind"], detail["status"]), ("batch", "failed"))
        self.assertEqual(detail["counts"], {"passed": 5000, "failed": 1})
        self.assertEqual((detail["total"], len(detail["rows"])), (5001, 5000))
        self.assertEqual(detail["rows"][0]["sim_s"], 1.25)
        self.assertEqual(list_runs(self.parent)[0]["status"], "failed")

    def test_export_without_markers_is_not_an_acceptance_verdict(self):
        root = self.folder("snapshot")
        csv_file = root / "results.csv"
        csv_file.write_text("run,status,screen_mode\na,screened,2D\nb,rejected,2D\n")
        screen = read_run(root)
        self.assertEqual((screen["kind"], screen["status"]), ("screen", "screened"))
        csv_file.write_text("run,status,screen_mode\na,passed,2D\n")
        batch = read_run(root)
        self.assertEqual((batch["kind"], batch["status"]), ("batch", "recorded"))
        self.assertEqual(batch["counts"], {"passed": 1})

    def test_batch_and_screen_markers(self):
        batch = self.folder("batch", batch=[{"run": "x"}, {"run": "y", "rejected": "blocked"}])
        self.assertEqual(read_run(batch)["status"], "prepared")
        (batch / "results.csv").write_text("run,status\nx,pending\ny,rejected\n")
        self.assertEqual(read_run(batch)["status"], "prepared")
        screen = self.folder("screen", screen=[{"run": "z", "screened": True}])
        self.assertEqual(read_run(screen)["counts"], {"screened": 1})
        (screen / "results.csv").write_text("run,status\nz,passed\n")
        with self.assertRaises(ValueError):
            read_run(screen)

    def test_fleet_mission_and_physics(self):
        fleet = self.folder(
            "fleet",
            fleet={"r1": "hash", "r2": "hash"},
            evaluation={"status": "passed", "robots": {"r1": {"status": "passed", "vehicle": "diff"}}},
        )
        result = read_run(fleet)
        self.assertEqual((result["kind"], result["status"]), ("fleet", "invalid"))
        self.assertEqual(result["counts"], {"passed": 1, "pending": 1})
        mission = self.folder(
            "jobs",
            mission={
                "tasks": [{}],
                "done": ["a"],
                "rounds": [{"run": "../../other", "evaluation_sha256": "hash"}],
            },
            complete={"done": ["a"]},
        )
        self.assertEqual(read_run(mission)["status"], "recorded")
        physics = self.folder(
            "bench",
            dynamics={"run": "/not/loaded"},
            bench_result={"status": "recorded", "travel_m": 2.5},
        )
        result = read_run(physics)
        self.assertEqual((result["kind"], result["status"]), ("physics", "recorded"))
        self.assertEqual(result["metrics"]["行程（m）"], 2.5)

    def test_bad_files_are_isolated(self):
        self.folder("ok", manifest={})
        for i, data in enumerate(
            [
                b"{",
                b"[]",
                b"\xff",
                b'{"status":"passed","x":NaN}',
                b'{"x":1e999}',
                b'{"x":' + b"9" * 1000 + b"}",
                b"[" * 2000 + b"]" * 2000,
                b" " * 3000000,
            ]
        ):
            root = self.folder("bad" + str(i))
            (root / "evaluation.json").write_bytes(data)
            with self.assertRaises(ValueError):
                read_run(root)
        for i, text in enumerate(["other\n", 'run,status\n"bad', "run,status,sim_s\na,passed,inf\n"]):
            root = self.folder("csv" + str(i))
            (root / "results.csv").write_text(text)
            with self.assertRaises(ValueError):
                read_run(root)
        self.assertEqual([r["id"] for r in list_runs(self.parent)], ["ok"])

    def test_links_special_files_and_traversal(self):
        root = self.folder("real", evaluation={"status": "passed"})
        linked = self.parent / "linked"
        linked.symlink_to(root, target_is_directory=True)
        entry = self.folder("entry")
        (entry / "evaluation.json").symlink_to(root / "evaluation.json")
        os.mkfifo(entry / "results.csv")
        self.assertEqual([r["id"] for r in list_runs(self.parent)], ["real"])
        for path in (linked, entry, entry / ".." / "real", self.parent / "absent"):
            with self.assertRaises(ValueError):
                read_run(path)
        with self.assertRaises(ValueError):
            list_runs(linked)
