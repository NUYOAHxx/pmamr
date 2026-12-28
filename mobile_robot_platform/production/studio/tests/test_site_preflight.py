"""Formal Studio preflight with temporary frozen runs and an in-process fake station."""
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import time
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

from studio.bridge import KitBridge, station
from studio.preflight import check_navigation, inspect_run
from studio.projects import FAB
from vehicle_core.course import digest, prepare, read_json, write_json
from vehicle_core.fleet import prepare_fleet
from vehicle_core.mission import prepare_mission
from vehicle_core.station import heartbeat


TERMINAL = dict(terminal_range_m=.85, goal_stopped=1, navfn_final_heading=0)


class SitePreflight(TestCase):
    def setUp(self):
        tmp = TemporaryDirectory(dir="/tmp")
        self.addCleanup(tmp.cleanup)
        self.parent = Path(tmp.name).resolve()
        self.env = self.enterContext(patch.dict(os.environ, ROS_DOMAIN_ID="0", ROS_DISTRO="jazzy"))
        self.beat = self.parent / ".mrp-station.json"

    def freeze(self, folder, model, planner, controller, tuning):
        settings = dict(read_json(FAB), vehicle=dict(model=model), nav_tuning=tuning,
                        navigation=dict(planner=planner, controller=controller))
        prepare(FAB, folder, settings)

    def service(self, **fields):
        data = dict(parent=str(self.parent), time=time.time(), ros="jazzy", packages=["mrp_bringup"])
        write_json(self.beat, {**data, **fields})
        return station(self.parent)

    def test_generated_plugins_required_before_attach_and_play(self):
        for index, (model, planner, controller, tuning, marker, dependency) in enumerate((
            ("differential", "navfn", "dwb", TERMINAL, "mrp_terminal::Controller", "mrp_terminal"),
            ("differential", "smac", "rpp", TERMINAL, "mrp_terminal::Controller", "mrp_terminal"),
            ("dual_steer", "navfn", "nmpc", {}, 'cruise_plugin: "nav2_mppi_controller::MPPIController"',
             "nav2_mppi_controller"),
            ("mecanum", "lattice", "mppi", {"travel_mode": 0}, "MrpAxisCritic", "mrp_terminal"),
            ("orthogonal_omni", "smac", "dwb", {}, "mrp_terminal::DwbAxisCritic", "mrp_terminal"),
        )):
            with self.subTest(model=model, controller=controller):
                folder = self.parent / str(index)
                self.freeze(folder, model, planner, controller, tuning)
                self.assertIn(marker, (folder / "nav2.yaml").read_text())
                before = {p: p.read_bytes() for p in folder.iterdir()}
                for attached in (False, True):
                    report = inspect_run(self.parent, folder.name, attached=attached)
                    required = report["packages"]
                    self.assertIn(dependency, required)
                    check_navigation(report, self.service(ros_domain_id=0, packages=required))
                    missing = [p for p in required if p != dependency]
                    with self.assertRaisesRegex(ValueError, dependency + ".*robot01"):
                        check_navigation(report, self.service(ros_domain_id=0, packages=missing))
                self.assertEqual(before, {p: p.read_bytes() for p in folder.iterdir()})

    def test_no_optional_plugins_for_plain_controllers(self):
        for model, controller, tuning in (("differential", "dwb", {}),
                                          ("mecanum", "mppi", {"travel_mode": 1}),
                                          ("orthogonal_omni", "dwb", {"travel_mode": 2})):
            with self.subTest(model=model):
                self.freeze(self.parent / model, model, "navfn", controller, tuning)
                packages = inspect_run(self.parent, model)["packages"]
                self.assertNotIn("mrp_terminal", packages)
                self.assertEqual("nav2_mppi_controller" in packages, controller == "mppi")

    def test_batch_includes_later_accepted_members(self):
        root = self.parent / "batch"
        root.mkdir()
        rows = []
        for i, tuning in enumerate(({}, TERMINAL, None), 1):
            folder = root / f"r{i:05d}"
            row = dict(run=folder.name, variant=str(i), target="a")
            if tuning is None:
                row["rejected"] = "screened out"
            else:
                self.freeze(folder, "differential", "navfn", "dwb", tuning)
                row["manifest"] = digest(folder / "manifest.json")
            rows.append(row)
        write_json(root / "batch.json", rows)
        report = inspect_run(self.parent, root.name)
        self.assertEqual(report["count"], 2)
        self.assertEqual(report["package_robots"]["mrp_terminal"], ["robot01"])

    def test_missing_cruise_package_identifies_only_the_affected_fleet_member(self):
        robots = [
            dict(robot="one", vehicle=dict(model="differential"), start_center_map=[3, 1.6, 0]),
            dict(robot="two", vehicle=dict(model="dual_steer"), start_center_map=[8, 1.6, 0],
                 navigation=dict(planner="navfn", controller="nmpc")),
        ]
        tasks = [dict(id="a", eligible=["one"], goal_center_map=[5, 1.6, 0], resources=[], priority=1),
                 dict(id="b", eligible=["two"], goal_center_map=[10, 1.6, 0], resources=[], priority=1)]
        plan = self.parent / "fleet-plan.json"
        write_json(plan, dict(course=str(FAB), robots=robots, tasks=tasks))
        prepare_fleet(plan, self.parent / "fleet")
        report = inspect_run(self.parent, "fleet")
        self.assertEqual(report["count"], 2)
        packages = [p for p in report["packages"] if p != "nav2_mppi_controller"]
        with self.assertRaisesRegex(ValueError, "nav2_mppi_controller（two）"):
            check_navigation(report, self.service(ros_domain_id=0, packages=packages))

    def test_later_mission_vehicle_inherits_course_but_first_overrides_it(self):
        course = dict(read_json(FAB), navigation=dict(planner="smac", controller="mppi"), nav_tuning=TERMINAL)
        for key in ("usd", "map_yaml", "map_image"):
            course[key] = str(FAB.parent / course[key])
        source = self.parent / "course.json"
        write_json(source, course)
        robots = [
            dict(robot="one", vehicle=dict(model="differential"), start_center_map=[3, 1.6, 0],
                 navigation=dict(planner="navfn", controller="dwb"), nav_tuning={}),
            dict(robot="two", vehicle=dict(model="differential"), start_center_map=[8, 1.6, 0]),
        ]
        tasks = [dict(id="a", eligible=["one"], goal_center_map=[5, 1.6, 0], resources=[], priority=1),
                 dict(id="b", eligible=["two"], goal_center_map=[10, 1.6, 0], resources=[], priority=1, after=["a"])]
        plan = self.parent / "plan.json"
        write_json(plan, dict(course=source.name, robots=robots, tasks=tasks))
        prepare_mission(plan, self.parent / "mission")
        report = inspect_run(self.parent, "mission")
        self.assertEqual(report["count"], 1)
        self.assertEqual(report["package_robots"]["dwb_core"], ["one"])
        for package in ("mrp_terminal", "nav2_mppi_controller", "nav2_smac_planner"):
            self.assertEqual(report["package_robots"][package], ["two"])
        write_json(source, dict(course, nav_tuning={}))
        with self.assertRaisesRegex(ValueError, "公共配置"):
            inspect_run(self.parent, "mission")

    def test_heartbeat_reports_explicit_zero_and_available_plugins(self):
        packages = ["mrp_terminal", "nav2_mppi_controller", "dwb_core"]
        index = SimpleNamespace(get_packages_with_prefixes=lambda: dict.fromkeys(packages))
        with patch.dict(sys.modules, {"ament_index_python.packages": index}):
            for domain, status in (("0", "matched"), (None, "unknown")):
                if domain is None:
                    self.env.pop("ROS_DOMAIN_ID")
                stop = Mock()
                stop.is_set.side_effect = [False, True]
                heartbeat(self.parent, False, stop)
                info = station(self.parent)
                self.assertEqual(info["ros_domain_id"], domain)
                self.assertEqual(info["domain_status"], status)
                self.assertEqual(info["packages"], sorted(packages))

    def test_legacy_or_unset_domain_warns_without_guessing(self):
        for local, fields in (("87", {}), ("0", {"ros_domain_id": ""}), ("", {"ros_domain_id": 98}),
                              (None, {"ros_domain_id": "87"}), (None, {})):
            with self.subTest(local=local, fields=fields):
                if local is None:
                    self.env.pop("ROS_DOMAIN_ID", None)
                else:
                    self.env["ROS_DOMAIN_ID"] = local
                info = self.service(**fields)
                self.assertTrue(info["online"])
                self.assertEqual(info["domain_status"], "unknown")
                self.assertIn("未核验 ROS_DOMAIN_ID", info["reason"])
                with self.assertLogs("studio.bridge", level="WARNING") as log:
                    check_navigation({"packages": ["mrp_bringup"]}, info)
                self.assertIn("未核验 ROS_DOMAIN_ID", log.output[0])

    def test_mismatch_and_malformed_values_are_distinct_from_missing(self):
        for value in (0, "0", "00"):
            self.assertEqual(self.service(ros_domain_id=value)["domain_status"], "matched")
        for value in (False, 0.0, -1, "abc"):
            info = self.service(ros_domain_id=value)
            self.assertFalse(info["online"])
            self.assertEqual(info["domain_status"], "invalid")
        info = self.service(ros_domain_id="98")
        self.assertEqual(info["domain_status"], "mismatch")
        with self.assertRaisesRegex(ValueError, "ROS_DOMAIN_ID.*0.*98"):
            check_navigation({"packages": ["mrp_bringup"]}, info)
        check_navigation({"packages": []}, info)
        self.assertIn("过期", self.service(time=0, ros_domain_id=98)["reason"])

    def test_kit_rechecks_its_own_domain_before_setup_attach_and_play(self):
        folder = self.parent / "run"
        prepare(FAB, folder)
        panel = Mock(_run=None, _preparing=False, _preview=False, _scene_wait=None, _scene_pending=None,
                     _status=SimpleNamespace(text="idle"))
        panel._attach.side_effect = lambda _: setattr(panel, "_run", SimpleNamespace(steps=0))
        clock = Mock()
        clock.is_stopped.return_value = True
        kit = KitBridge(self.parent, panel, clock, Mock(), lambda: False, Mock)
        self.addCleanup(kit.close)
        self.assertEqual(kit.status()["ros_domain_id"], "0")
        self.service(ros_domain_id="87")
        for action in ("setup", "attach"):
            with self.assertRaisesRegex(ValueError, "ROS_DOMAIN_ID"):
                kit.command(action, folder.name, kit.token)
        panel._open_if_ready.assert_not_called()
        panel._attach.assert_not_called()
        self.service(ros_domain_id=0)
        kit.command("attach", folder.name, kit.token)
        self.service(ros_domain_id=87)
        with self.assertRaisesRegex(ValueError, "ROS_DOMAIN_ID"):
            kit.command("play", folder.name, kit.token)
        clock.play.assert_not_called()
        self.service(ros_domain_id=0)
        kit.command("play", folder.name, kit.token)
        clock.play.assert_called_once()
