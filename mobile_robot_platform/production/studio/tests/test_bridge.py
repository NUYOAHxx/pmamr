"""Real local socket, real frozen FAB case; Kit UI, timeline and physics are test doubles."""

import importlib.util
import json
import os
import select
import socket
import sys
import tempfile
import time
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import MagicMock, Mock, patch

from studio.bridge import ENDPOINT, KitBridge, rpc, scene_timeout, station
from studio.projects import FAB
from vehicle_core.course import prepare, verify_run, write_json
from vehicle_core.model import Pose


class ExtensionTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(dir="/tmp")
        self.addCleanup(self.temp.cleanup)
        self.parent = Path(self.temp.name).resolve()
        root = Path(__file__).resolve().parents[2]
        spec = importlib.util.spec_from_file_location(
            "test_web_extension", root / "exts/mrp.fullkit/mrp_fullkit/__init__.py"
        )
        module = importlib.util.module_from_spec(spec)
        modules = {
            name: MagicMock()
            for name in (
                "carb",
                "omni",
                "omni.ext",
                "omni.kit",
                "omni.kit.app",
                "omni.physx",
                "omni.timeline",
                "omni.ui",
                "omni.usd",
                "isaacsim.core.simulation_manager",
                "isaacsim.core.utils.stage",
                "isaacsim.core.version",
                "pxr",
                "isaac_runtime.hosted",
            )
        }
        modules["omni"].ext.IExt = object
        modules["isaacsim.core.utils.stage"].is_stage_loading.return_value = False
        modules[spec.name] = module
        self.enterContext(patch.dict(sys.modules, modules))
        spec.loader.exec_module(module)
        self.ext = module.Extension()
        self.ui = module.ui
        self.ext._panels = Mock()
        self.ext._dock = Mock()
        self.env = self.enterContext(
            patch.dict(os.environ, MRP_STUDIO="1", MRP_RUNS=str(self.parent), MRP_USD="/ignored.usda")
        )

    def test_web_no_window_auto_open_or_docking(self):
        self.ext.on_startup("test")
        self.addCleanup(self.ext.on_shutdown)
        self.ext._update(None)
        self.ext._panels.assert_not_called()
        self.ext._dock.assert_not_called()
        self.ui.Window.assert_not_called()
        self.assertIsNotNone(self.ext._studio)
        self.assertIsNone(self.ext._scene_pending)
        self.assertTrue(self.ext._studio.status()["auto_ros"])
        self.ext._finish(None)

    def test_web_setup_and_abort_without_ui_models(self):
        self.ext.on_startup("test")
        self.addCleanup(self.ext.on_shutdown)
        bridge = self.ext._studio
        bridge.timeline.is_stopped.return_value = True
        bridge.timeline.is_playing.return_value = False
        folder = self.parent / "r-browser"
        prepare(FAB, folder)
        stage = bridge.context.get_stage.return_value
        stage.GetRootLayer.return_value.realPath = str(verify_run(folder).assets["usd"])
        stage.GetRootLayer.return_value.dirty = False
        write_json(
            self.parent / ".mrp-station.json",
            {"time": time.time(), "parent": str(self.parent), "ros": "jazzy", "packages": []},
        )
        run = sys.modules["isaac_runtime.hosted"].HostedRun.return_value
        run.arm.side_effect = lambda root: (root / "isaac.started").touch(exist_ok=False)
        run.fault = None
        run.channels = {}
        run.closed = False
        bridge.command("setup", folder.name, bridge.token)
        self.ext._update(None)
        run.arm.assert_called_once_with(folder)
        self.assertTrue((folder / "ros.request").exists())
        self.assertEqual(self.ext._camera_index(), 3)
        bridge.command("abort", folder.name, bridge.token)
        self.assertFalse((folder / "ros.request").exists())
        self.assertTrue((folder / "halt.json").exists())
        self.ui.Window.assert_not_called()

    def test_web_open_uses_configured_timeout_and_protects_other_stage(self):
        self.env["MRP_SCENE_TIMEOUT"] = "1200"
        self.ext.on_startup("test")
        self.addCleanup(self.ext.on_shutdown)
        bridge = self.ext._studio
        bridge.timeline.is_stopped.return_value = True
        folder = self.parent / "r-open"
        prepare(FAB, folder)
        target = verify_run(folder).assets["usd"]
        stage = bridge.context.get_stage.return_value
        root = stage.GetRootLayer.return_value
        root.realPath, root.anonymous = "/other.usda", False
        with self.assertRaisesRegex(ValueError, "protected"):
            bridge.command("open", folder.name, bridge.token)
        bridge.context.open_stage.assert_not_called()
        root.realPath, root.anonymous = "", True
        before = time.monotonic()
        bridge.command("open", folder.name, bridge.token)
        bridge.context.open_stage.assert_not_called()
        call = bridge.context.open_stage_with_callback.call_args
        self.assertEqual(call.args[0], str(target))
        self.assertGreaterEqual(self.ext._scene_wait[1], before + 1200)
        self.assertIsNone(bridge.status()["scene_progress"])
        root.realPath = str(target)
        bridge.poll()
        self.assertTrue(bridge.status()['loading'])
        call.args[1](True, '')
        bridge.poll()
        self.assertEqual(bridge.status()["scene_progress"], 100)
        root.realPath = ''
        bridge.command('open', folder.name, bridge.token)
        bridge.context.open_stage_with_callback.call_args.args[1](False, 'broken asset')
        bridge.poll()
        self.assertIn('broken asset', self.ext._status.text)
        self.assertIsNone(self.ext._scene_wait)

    def test_invalid_parent_does_not_reenable_legacy_controls(self):
        self.env["MRP_RUNS"] = "relative"
        self.ext.on_startup("test")
        self.addCleanup(self.ext.on_shutdown)
        self.ext._update(None)
        self.assertIsNone(self.ext._studio)
        self.ext._panels.assert_not_called()
        self.ext._dock.assert_not_called()

    def test_legacy_mode_still_restores_panels(self):
        self.env.pop("MRP_STUDIO")
        self.ext._window = Mock()
        self.ext._monitor = Mock()
        self.ext.on_startup("test")
        self.ext._update(None)
        self.ext.on_shutdown()
        self.ext._panels.assert_called_once()
        self.ext._dock.assert_called_once()
        self.ext._monitor.destroy.assert_called_once()
        self.assertIsNone(self.ext._window)


class Batch:
    def __init__(self):
        self.channels = {}
        self.pause_requested = False


class KitTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(dir="/tmp")
        self.addCleanup(tmp.cleanup)
        self.parent = Path(tmp.name).resolve()
        self.root = self.parent / "r-one"
        prepare(FAB, self.root)
        self.case = verify_run(self.root)
        self.clock = Mock()
        self.clock.is_stopped.return_value = True
        self.clock.is_playing.return_value = False
        self.context = Mock()
        self.stage = self.context.get_stage.return_value
        self.stage.GetRootLayer.return_value.realPath = str(self.case.assets["usd"])
        self.stage.GetRootLayer.return_value.dirty = False
        self.stage.GetUsedLayers.return_value = []
        self.p = NS(
            _run=None,
            _preparing=None,
            _preview=None,
            _scene_wait=None,
            _scene_pending=None,
            _status=NS(text="idle"),
            _web=True,
            _abort=Mock(),
            _open_if_ready=Mock(),
            _pause=Mock(),
        )
        self.p._attach = Mock(
            side_effect=lambda folder: setattr(self.p, "_run", NS(channels={}, steps=0, host=Mock()))
        )
        self.bridge = self.create()
        self.addCleanup(self.bridge.close)
        self.heartbeat()

    def heartbeat(self, stamp=None):
        write_json(
            self.parent / ".mrp-station.json",
            {
                "parent": str(self.parent),
                "time": time.time() if stamp is None else stamp,
                "ros": "jazzy",
                "packages": [],
            },
        )

    def create(self):
        return KitBridge(self.parent, self.p, self.clock, self.context, lambda: False, Batch)

    def command(self, action):
        self.bridge.command(action, self.root.name, self.bridge.token)

    def request(self, action="status", token=""):
        with ThreadPoolExecutor(max_workers=1) as worker:
            result = worker.submit(rpc, self.parent, action, self.root.name, token)
            self.assertTrue(select.select([self.bridge.socket], [], [], 1)[0])
            self.bridge.poll()
            return result.result(timeout=2)

    def test_viewport_uses_kit_without_consuming_control_token(self):
        utility = MagicMock()
        ticket = "a" * 32
        folder = self.parent / (".view-" + ticket)
        folder.mkdir()
        token = self.bridge.token
        with patch.dict(sys.modules, {"omni.kit.viewport.utility": utility}):
            self.request("frame", ticket)
        utility.capture_viewport_to_file.assert_called_once_with(
            utility.get_active_viewport.return_value, str(folder / "frame.png"))
        self.assertEqual(self.bridge.token, token)

    def test_bench_resolves_shared_reference_without_ros(self):
        source = self.root
        self.root = self.parent / "bench"
        self.root.mkdir()
        write_json(self.root / "dynamics.json", {"run": str(source)})
        (self.parent / ".mrp-station.json").unlink()
        self.p._open_if_ready.side_effect = lambda now: setattr(self.p, "_scene_pending", None)
        self.command("setup")
        self.assertTrue(self.bridge.status()["bench"])
        self.command("play")
        self.clock.play.assert_called_once()

    def test_fault_before_play_blocks_start_but_allows_abort(self):
        self.command("attach")
        self.p._run.fault = "scene changed"
        with self.assertRaisesRegex(ValueError,"故障"):
            self.command("play")
        self.clock.play.assert_not_called()
        self.command("abort")
        self.p._abort.assert_called_once()

    def test_socket_control_and_delayed_replay(self):
        status = self.request()
        self.assertTrue(status["online"])
        status = self.request("attach", status["token"])
        self.assertTrue(status["controlled"])
        self.p._attach.assert_called_once_with(self.root)
        self.request("play", status["token"])
        with self.assertRaisesRegex(ValueError, "已改变"):
            self.request("play", status["token"])
        with self.assertRaisesRegex(ValueError, "初始停止"):
            self.command("play")
        self.clock.play.assert_called_once()
        self.command("abort")
        self.p._abort.assert_called_once()

    def test_expired_datagram_does_not_attach(self):
        import json

        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as client:
            client.bind(str(self.parent / "client"))
            client.settimeout(1)
            client.sendto(
                json.dumps(
                    {
                        "action": "attach",
                        "run": self.root.name,
                        "token": self.bridge.token,
                        "deadline": 0,
                    }
                ).encode(),
                str(self.parent / ENDPOINT),
            )
            self.bridge.poll()
            self.assertIn("过期", json.loads(client.recv(4096))["error"])
            self.p._attach.assert_not_called()

    def test_panel_ownership_mismatch_and_stage_replacement(self):
        self.command("attach")
        self.context.get_stage.return_value = Mock()
        with self.assertRaisesRegex(ValueError, "场景已更换"):
            self.command("play")
        self.p._run = Batch()
        for command in ["abort", "play", "pause_after", "open", "attach"]:
            with self.assertRaises(ValueError):
                self.command(command)
        self.clock.play.assert_not_called()
        self.p._abort.assert_not_called()

    def test_protected_stage_and_folder(self):
        self.p._open_if_ready.side_effect = ValueError("dirty")
        with self.assertRaisesRegex(ValueError, "dirty"):
            self.command("open")
        self.assertIsNone(self.p._scene_pending)
        (self.parent / "alias").symlink_to(self.root)
        for name in ("../r-one", "alias", str(self.root), "."):
            with self.assertRaises(ValueError):
                self.bridge.command("attach", name, self.bridge.token)
        (self.root / "isaac.started").touch()
        with self.assertRaisesRegex(ValueError, "已使用"):
            self.command("attach")
        self.p._attach.assert_not_called()

    def test_stale_station_and_bad_snapshot(self):
        self.heartbeat(0)
        with self.assertRaisesRegex(ValueError, "心跳"):
            self.command("attach")
        self.heartbeat()
        (self.root / "case.json").write_text("{}")
        with self.assertRaisesRegex(ValueError, "snapshot"):
            self.command("open")
        self.p._open_if_ready.assert_not_called()

    def test_only_batch_pause_without_pausing_physics(self):
        self.command("attach")
        self.clock.is_playing.return_value = True
        with self.assertRaises(ValueError):
            self.command("pause_after")
        self.bridge.owned = self.p._run = Batch()
        self.command("pause_after")
        self.p._pause.assert_called_with(True)
        self.command("resume")
        self.p._pause.assert_called_with(False)
        self.clock.pause.assert_not_called()

    def test_feedback_uses_actual_center_and_measured_velocity(self):
        self.command("attach")
        self.assertEqual(self.bridge.status()["vehicles"], [])
        sample = {
            "phase": "fine",
            "model": "differential",
            "actuation": "tracking",
            "measured_vxyw": [0.2, 0.0, 0.0],
            "wheel_rad_s": [1.0, 2.0],
            "steer_rad": [],
            "stamp_ns": 3000000000,
        }
        self.p._run.channels["robot01"] = NS(
            sample=sample,
            model=self.case.model,
            scene=NS(case=self.case),
            pose=Pose(2, 3, 0),
            control=NS(connected=True),
        )
        row = self.request()["vehicles"][0]
        self.assertEqual(row["center"], [1.88, 3, 0])
        self.assertEqual(row["seconds"], 3)
        self.assertEqual(row["measured"], [0.2, 0.0, 0.0])
        self.assertGreater(row["error_mm"], 0)
        self.assertIsNone(row["rtf"])
        with patch("studio.bridge.time.monotonic", side_effect=[1, 2]):
            self.bridge.observe(self.p._run)
            sample["stamp_ns"] += 250000000
            self.bridge.observe(self.p._run)
        self.assertAlmostEqual(self.request()["vehicles"][0]["rtf"], 0.25)
        self.bridge.release()
        self.assertFalse(self.bridge.status()["controlled"])

    def test_setup_reuses_only_clean_matching_stage(self):
        self.stage.GetUsedLayers.return_value = [NS(realPath="/child.usda", dirty=True)]
        with self.assertRaisesRegex(ValueError, "未保存"):
            self.command("setup")
        self.stage.GetUsedLayers.return_value = []
        self.stage.GetRootLayer.return_value.dirty = True
        with self.assertRaisesRegex(ValueError, "未保存"):
            self.command("setup")
        self.p._attach.assert_not_called()
        self.stage.GetRootLayer.return_value.dirty = False
        status = self.request("setup", self.bridge.token)
        self.assertEqual(status["scene_phase"], "试验已挂载")
        self.assertEqual(status["scene_progress"], 100)
        self.p._open_if_ready.assert_not_called()
        self.p._attach.assert_called_once_with(self.root)
        self.clock.play.assert_not_called()

    def test_loading_status_reports_only_native_counts(self):
        self.context.get_stage.return_value = None
        self.assertIsNone(self.request()["scene_progress"])
        self.p._scene_pending = self.case.assets["usd"]
        self.assertEqual(self.request()["scene_phase"], "等待打开场景")
        self.bridge.loading = lambda: True
        counts = self.context.get_stage_loading_status
        for value, expected in [
            (("", 1, 4), 25), (("", 0, 5), 0), (("", 5, 5), 100), (("", 0, 0), None),
            (("", -1, 5), None), (("", 6, 5), None), (None, None),
        ]:
            counts.return_value = value
            status = self.request()
            self.assertTrue(status["loading"])
            self.assertEqual(status["scene_progress"], expected)
        counts.side_effect = RuntimeError("not supported")
        self.assertIsNone(self.request()["scene_progress"])

    def test_long_scene_commands_sent_once_with_long_deadline(self):
        with patch.dict(os.environ, MRP_SCENE_TIMEOUT="900"), patch("studio.bridge.socket.socket") as factory:
            for action, wait in [("setup", 900), ("open", 900), ("attach", 900), ("status", 2), ("play", 2)]:
                sock = factory.return_value.__enter__.return_value
                sock.reset_mock()
                sock.recv.return_value = b'{}'
                before = time.monotonic()
                rpc(self.parent, action)
                sock.send.assert_called_once()
                deadline = json.loads(sock.send.call_args.args[0])["deadline"]
                self.assertTrue(before + wait <= deadline <= time.monotonic() + wait)
                sock.settimeout.assert_called_once_with(wait if action == "status" else wait + 10)
        with patch.dict(os.environ, MRP_SCENE_TIMEOUT="invalid"):
            self.assertEqual(scene_timeout(), 600)

    def test_station_requires_boolean_rviz_control(self):
        path = self.parent / ".mrp-station.json"
        data = json.loads(path.read_text())
        self.assertFalse(station(self.parent)["rviz_control"])
        for flag in (True, "true", False):
            write_json(path, dict(data, rviz_control=flag))
            self.assertIs(station(self.parent)["rviz_control"], flag is True)

    def start_setup(self):
        self.stage.GetRootLayer.return_value.realPath = ""

        def scene(now):
            if self.p._scene_pending:
                self.p._scene_wait = (self.p._scene_pending, now + 180)
                self.p._scene_pending = None
            else:
                self.p._scene_wait = None

        self.p._open_if_ready.side_effect = scene
        status = self.request("setup", self.bridge.token)
        self.assertEqual(status["pending"], self.root.name)
        self.assertTrue(status["loading"])
        self.p._attach.assert_not_called()

    def test_setup_waits_then_attaches_once_without_play(self):
        self.start_setup()
        self.bridge.loading = lambda: True
        self.bridge.poll()
        self.p._attach.assert_not_called()
        self.bridge.loading = lambda: False
        self.bridge.poll()
        self.bridge.poll()
        self.assertTrue(self.request()["controlled"])
        self.p._attach.assert_called_once_with(self.root)
        self.clock.play.assert_not_called()

    def test_pending_setup_cannot_outlive_station_or_be_retried(self):
        self.start_setup()
        self.heartbeat(0)
        self.bridge.poll()
        self.assertIn("心跳", self.p._status.text)
        self.heartbeat()
        self.bridge.poll()
        self.p._attach.assert_not_called()
        self.assertFalse(self.bridge.pending)

    def test_setup_can_be_cancelled_while_loading(self):
        self.start_setup()
        self.bridge.loading = lambda: True
        self.request("abort", self.bridge.token)
        self.bridge.loading = lambda: False
        self.bridge.poll()
        self.p._attach.assert_not_called()
        self.assertFalse(self.bridge.pending)
        self.assertFalse(self.request()["loading"])

    def test_setup_rechecks_run_lock_before_auto_attach(self):
        self.start_setup()
        (self.root / "kit.lock").touch()
        self.bridge.poll()
        self.assertIn("已使用", self.p._status.text)
        self.p._attach.assert_not_called()

    def test_camera_and_timeline_ownership(self):
        self.command("attach")
        self.command("view_top")
        self.p._run.host.set_view.assert_called_once()
        self.assertEqual(self.request()["view"], "view_top")
        self.command("play")
        self.clock.is_playing.return_value = True
        self.bridge.release(self.p._run)
        self.clock.stop.assert_called_once()
        with self.assertRaisesRegex(ValueError, "不能控制"):
            self.command("view_auto")

    def test_external_stage_or_external_play_is_not_stopped(self):
        self.command("attach")
        self.clock.is_playing.return_value = True
        self.bridge.release(self.p._run)
        self.p._run = None
        self.clock.is_playing.return_value = False
        self.command("attach")
        self.command("play")
        self.context.get_stage.return_value = Mock()
        self.clock.is_playing.return_value = True
        self.bridge.release(self.p._run)
        self.clock.stop.assert_not_called()

    def test_batch_monitor_distinguishes_waiting_from_paused(self):
        self.command("attach")
        batch = Batch()
        batch.root = self.root
        batch.folder = self.root / "first"
        batch.current = None
        batch.rows = [
            {"run": "first", "target": "S1", "variant": "A"},
            {"run": "two", "target": "S2", "variant": "A"},
        ]
        self.p._run = self.bridge.owned = batch
        queue = self.request()["queue"]
        self.assertTrue(queue["evaluating"])
        self.assertEqual((queue["number"], queue["total"], queue["upcoming"]), (1, 2, ["S2"]))
        self.assertFalse(queue["paused"])
        (self.root / "paused").touch()
        self.assertTrue(self.request()["queue"]["paused"])

    def test_second_owner_cannot_replace_live_socket(self):
        with self.assertRaises(BlockingIOError):
            self.create()
        self.assertTrue(self.request()["online"])
        self.bridge.close()
        with self.assertRaises(ConnectionError):
            rpc(self.parent)


class StartupGuardTests(unittest.TestCase):
    """startup_only：Kit 启动模板预置内容（裸 /World + session 层 OmniverseKit_*
    相机 + Render/OmniverseKit，实机取证 2026-12-23）放行，其余已创作内容保护。"""

    def load_panels(self):
        root = Path(__file__).resolve().parents[2]
        spec = importlib.util.spec_from_file_location(
            "test_panels_guard", root / "exts/mrp.fullkit/mrp_fullkit/panels.py")
        module = importlib.util.module_from_spec(spec)
        modules = {name: MagicMock() for name in (
            "omni", "omni.timeline", "omni.ui", "omni.usd",
            "isaacsim.core.utils.stage")}
        modules[spec.name] = module
        self.enterContext(patch.dict(sys.modules, modules))
        spec.loader.exec_module(module)
        return module

    @staticmethod
    def prim(name='World', children=(), properties=(), typeName='Xform'):
        return NS(name=name, typeName=typeName, nameChildren=list(children), properties=list(properties))

    @staticmethod
    def stage(*layers):
        return NS(GetUsedLayers=lambda: list(layers))

    def test_bare_startup_world_shell_passes(self):
        panels = self.load_panels()
        self.assertTrue(panels.startup_only(self.stage()))
        world = self.prim()
        self.assertTrue(panels.startup_only(self.stage(NS(realPath='', rootPrims=[world]))))

    def test_kit_session_startup_content_passes(self):
        # 实机结构：session 层预置相机（带大量 properties）与 Render/OmniverseKit
        panels = self.load_panels()
        camera = self.prim('OmniverseKit_Persp_Camera',
                           properties=['focalLength', 'clippingRange', 'xformOpOrder'])
        render = self.prim('Render', typeName='Xform', children=[
            self.prim('OmniverseKit'), self.prim('OmniverseGlobalRenderSettings'),
            self.prim('Vars'), self.prim('OmniverseKit_Persp Camera',
                                         properties=['clippingRange'])])
        world = self.prim()
        layers = (NS(realPath='', rootPrims=[world]),
                  NS(realPath='', rootPrims=[camera, render]))
        self.assertTrue(panels.startup_only(self.stage(*layers)))
        # 用户往 /Render 下加了东西、或在舞台加了新根 prim → 拦
        polluted = self.prim('Render', typeName='Xform',
                             children=[self.prim('OmniverseKit'), self.prim('MyProduct')])
        self.assertFalse(panels.startup_only(self.stage(
            NS(realPath='', rootPrims=[world]),
            NS(realPath='', rootPrims=[camera, polluted]))))
        self.assertFalse(panels.startup_only(self.stage(
            NS(realPath='', rootPrims=[world, self.prim('Foo')]))))


    def test_kit_housekeeping_metadata_passes(self):
        # 2026-12-25 视口预览误报实锤（报错自带诊断点名）：Kit 在 /Render 的
        # ListInfoKeys 里写 hide_in_stage_window/no_delete（props=[]），属启动内容。
        panels = self.load_panels()
        render = NS(name='Render', typeName='Xform', nameChildren=[self.prim('OmniverseKit')],
                    properties=[], ListInfoKeys=lambda: ['specifier', 'hide_in_stage_window', 'no_delete'])
        self.assertTrue(panels.startup_only(self.stage(
            NS(realPath='', rootPrims=[self.prim(), render]))))
        # 同名标记出现在真用户内容（信息键带未知键）仍拦
        polluted = NS(name='Render', typeName='Xform', nameChildren=[],
                      properties=[], ListInfoKeys=lambda: ['specifier', 'myCustomKey'])
        self.assertFalse(panels.startup_only(self.stage(
            NS(realPath='', rootPrims=[self.prim(), polluted]))))

    def test_kit_camera_name_variants_pass(self):
        # 2026-12-25 实锤：根层 OmniverseKit_Persp（无 Camera 后缀）带 customData
        # 与相机属性，也是 Kit 启动内容。
        panels = self.load_panels()
        persp = NS(name='OmniverseKit_Persp', typeName='Camera', nameChildren=[],
                   properties=['clippingRange', 'focalLength'],
                   ListInfoKeys=lambda: ['specifier', 'kind', 'customData',
                                         'hide_in_stage_window', 'no_delete'])
        self.assertTrue(panels.startup_only(self.stage(
            NS(realPath='', rootPrims=[self.prim(), persp]))))

    def test_viewport_product_binding_state_passes(self):
        # 2026-12-25 第三轮实锤：视口 RenderProduct 被预览绑定后带 apiSchemas
        #（OmniRtx* 应用 schema）与 camera 属性——仍是启动/Kit 内容。
        panels = self.load_panels()
        viewport = NS(name='omni_kit_widget_viewport_ViewportTexture_0',
                      typeName='RenderProduct', nameChildren=[],
                      properties=['camera', 'orderedVars'],
                      ListInfoKeys=lambda: ['specifier', 'typeName', 'apiSchemas',
                                            'hide_in_stage_window', 'no_delete'])
        hydra = NS(name='HydraTextures', typeName='Scope', nameChildren=[viewport],
                   properties=[])
        omniverse = NS(name='OmniverseKit', typeName='Scope', nameChildren=[hydra],
                       properties=[])
        render = NS(name='Render', typeName='Xform', nameChildren=[omniverse],
                    properties=[])
        self.assertTrue(panels.startup_only(self.stage(
            NS(realPath='', rootPrims=[self.prim(), render]))))

    def test_authored_content_beyond_startup_shell_is_protected(self):
        panels = self.load_panels()
        with_child = self.prim(children=[self.prim('Foo')])
        extra = self.prim('Cube', properties=['x'])
        renamed = self.prim('MyScene')
        legacy = NS(name='World', typeName='Xform', properties=[])  # 无 nameChildren 旧 API
        for layers in ([NS(realPath='', rootPrims=[with_child])],
                       [NS(realPath='', rootPrims=[self.prim(), extra])],
                       [NS(realPath='', rootPrims=[renamed])],
                       [NS(realPath='', rootPrims=[legacy])]):
            self.assertFalse(panels.startup_only(self.stage(*layers)))
