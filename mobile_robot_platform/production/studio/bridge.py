"""Same-host Kit RPC. No web dependencies in Kit; no Kit imports in the web server."""

import fcntl
import json
import logging
import os
import socket
import tempfile
import time
from pathlib import Path
from uuid import uuid4

from vehicle_core.course import read_json, require, verify_run
from vehicle_core.launcher import destination

ENDPOINT = ".mrp-studio.sock"
VIEWS = ("view_follow", "view_top", "view_original", "view_auto")


def run_folder(parent, name, *, advanced=False):
    require(
        isinstance(name, str) and name and not name.startswith(".") and Path(name).name == name,
        "请选择共享目录直属的试验",
    )
    root = parent / name
    require(not root.is_symlink() and root.is_dir(), "试验不存在或为符号链接")
    require(not any((root / f).is_symlink() for f in ("manifest.json", "batch.json")), "不接受符号链接")
    if advanced and any((root / f).is_file() for f in ("fleet.json", "dynamics.json", "mission.json")):
        kinds = ("manifest.json", "batch.json", "mission.json", "screen.json", "fleet.json", "dynamics.json")
        require(sum((root / f).exists() for f in kinds) == 1, "混合试验目录")
        require(not any((root / f).is_symlink() for f in kinds), "不接受符号链接")
        first_case(root)
        return root
    require(
        not any(
            (root / f).exists() for f in ("fleet.json", "mission.json", "dynamics.json", "screen.json")
        ),
        "只支持准备好的单车或批次",
    )
    require((root / "batch.json").is_file() != (root / "manifest.json").is_file(), "不是单车或批次试验")
    return root


def first_case(root):
    if (root / "mission.json").is_file():
        from vehicle_core.mission import verify_leg

        state = read_json(root / "mission.json")
        require(len(state["rounds"]) == 1 and not state["done"], "仅可挂载未执行的巡回任务")
        leg = root / "leg0001"
        require(not leg.is_symlink() and not any(p.is_symlink() for p in leg.iterdir()), "巡回目录不能使用符号链接")
        require(verify_leg(root, state) == leg, "巡回任务首段不匹配")
        return first_case(leg) if (leg / "fleet.json").is_file() else verify_run(leg)
    if (root / "fleet.json").is_file():
        from vehicle_core.fleet import load_fleet

        require(not any(p.is_symlink() for p in root.iterdir()), "车队目录不能使用符号链接")
        return next(iter(load_fleet(root).values()))
    if (root / "dynamics.json").is_file():
        config = read_json(root / "dynamics.json")
        if "supplier" in config:
            from types import SimpleNamespace
            from isaac_runtime.supplier import verify
            return SimpleNamespace(assets={"usd":Path(verify(root)["usd"])})
        source = Path(config["run"])
        require(source.parent == root.parent and source != root, "动力学来源必须为同一目录下的单车")
        source = run_folder(root.parent, source.name)
        require((source / "manifest.json").is_file(), "需要单车验收记录")
        return verify_run(source)

    if (root / "batch.json").is_file():
        from vehicle_core.batch import next_trial, roster

        member = next_trial(root, roster(root))
        require(member is not None, "批次没有可执行目标")
        return verify_run(member)
    return verify_run(root)


def scene_timeout():
    try:
        seconds = int(os.environ.get("MRP_SCENE_TIMEOUT", "600"))
    except ValueError:
        return 600
    return seconds if 0 < seconds <= 86400 else 600


def rpc(parent, action="status", run="", token=""):
    # One request per ephemeral return address. Never retry ambiguous mutations.
    endpoint = parent / ENDPOINT
    if not endpoint.is_socket() or endpoint.is_symlink():
        raise ConnectionError("仿真引擎未连接，请检查仿真服务和试验目录配置。")
    with (
        tempfile.TemporaryDirectory(dir="/tmp") as tmp,
        socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sock,
    ):
        queue_timeout = scene_timeout() if action in ("open", "setup", "attach") else 2
        sock.settimeout(queue_timeout if action == "status" else queue_timeout + 10)
        sock.bind(str(Path(tmp) / "reply"))
        sock.connect(str(endpoint))
        sock.send(
            json.dumps(
                {"action": action, "run": run, "token": token, "deadline": time.monotonic() + queue_timeout}
            ).encode()
        )
        result = json.loads(sock.recv(65536))
    if "error" in result:
        raise ValueError(result["error"])
    return result


class KitBridge:
    """Sample Kit and act only from the extension update thread, never from PhysX."""

    def __init__(self, parent, panel, timeline, context, loading, batch_type):
        self.parent = parent.resolve(strict=True)
        self.panel, self.timeline, self.context = panel, timeline, context
        self.loading, self.batch_type = loading, batch_type
        self.owned = self.stage = None
        self.started = False
        self.pending = ""
        self.name = ""
        self.view_index = VIEWS.index("view_auto")
        self._sample = self.rtf = None
        self._next_view = 0.0
        self.token = uuid4().hex
        from .native_views import NativeViews
        self.views = NativeViews()
        self.session = uuid4().hex
        self.capture = None
        self.path = self.parent / ENDPOINT
        self.lock = (self.parent / ".mrp-studio.lock").open("a")
        self.socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            if self.path.is_socket() and not self.path.is_symlink():
                self.path.unlink()  # Stale endpoint after a previous owner crashed.
            self.socket.bind(str(self.path))
            self.path.chmod(0o600)
            self.socket.setblocking(False)
        except Exception:
            self.socket.close()
            self.lock.close()
            raise

    def release(self, finished=None):
        self.views.expire()
        # Called only after the host has removed its trial layer and physics subscription.
        stop = self.started and self.owned is not None and finished is self.owned
        stage = self.stage
        self.owned = self.stage = None
        self.started = False
        self.rtf = self._sample = None
        self.token = uuid4().hex
        if stop:
            try:
                if (
                    self.timeline.is_playing()
                    and self.context.get_stage() == stage
                    and not self.loading()
                ):
                    self.timeline.stop()
            except Exception:
                # Cleanup of ros.request and halt evidence must continue even if Kit is shutting down.
                logging.getLogger(__name__).exception("Studio timeline stop failed")

    def observe(self, run):
        """Refresh the Kit camera and RTF independently of browser poll frequency."""
        now = time.monotonic()
        if run is not self.owned or now < self._next_view:
            return
        self._next_view = now + 0.5
        channel = next(iter(run.channels.values()), None)
        sample = getattr(channel, "sample", None)
        if not sample:
            return
        stamp = sample["stamp_ns"] / 1e9
        self.rtf = None
        if self._sample:
            previous, wall, sim = self._sample
            if previous is channel and stamp >= sim and now > wall:
                self.rtf = (stamp - sim) / (now - wall)
        self._sample = channel, now, stamp
        run.host.set_view(sample["phase"])

    def capture_frame(self, ticket):
        import re

        require(re.fullmatch("[0-9a-f]{32}", ticket), "无效预览请求")
        require(not self.loading() and self.context.get_stage() is not None, "请先打开场景")
        folder = self.parent / (".view-" + ticket)
        require(folder.is_dir() and not folder.is_symlink(), "预览请求已取消")
        try:
            from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
        except ImportError as exc:
            raise ValueError("仿真引擎缺少视口捕获扩展") from exc
        viewport = get_active_viewport()
        require(viewport is not None, "仿真引擎没有活动视口")
        self.capture = capture_viewport_to_file(viewport, str(folder / "frame.png"))

    def close(self):
        self.views.expire()
        self.socket.close()
        try:
            if not self.lock.closed and self.path.is_socket():
                self.path.unlink()
        finally:
            self.lock.close()

    def _advance_scene(self):
        # Continue only an explicit Web open/setup, never a remembered project.
        p = self.panel
        if not p._scene_wait:
            require(not self.pending or p._scene_pending, "场景加载已取消，请重新选择试验")
            return
        now = time.monotonic()
        require(now <= p._scene_wait[1], "场景加载超时，已取消自动挂载，请核对 仿真引擎日志。")
        if len(p._scene_wait) == 3:
            result = p._scene_wait[2]
            if not result:
                return
            ok, reason = result[0]
            require(ok, reason or "引擎未能打开 USD")
        if self.loading():
            return
        p._open_if_ready(now)
        if p._scene_wait or not self.pending:
            return
        name, self.pending = self.pending, ""
        self.token = uuid4().hex
        self._attach(self._available(name))

    def poll(self):
        if self.views.stage is not None:
            self.views.expire(None if self.loading() else self.context.get_stage())
        try:
            self._advance_scene()
        except (
            RuntimeError,
            ValueError,
            OSError,
            AttributeError,
            KeyError,
            TypeError,
            IndexError,
        ) as exc:
            self.panel._scene_pending = self.panel._scene_wait = None
            self.pending = ""
            self.token = uuid4().hex
            self.panel._status.text = "打开或挂载未完成：" + str(exc)
        # One datagram per frame; disappearing observers must not break the experiment.
        try:
            data, addr = self.socket.recvfrom(4096)
        except BlockingIOError:
            return
        try:
            query = json.loads(data)
            require(time.monotonic() <= query["deadline"], "指令已过期，请刷新")
            action = query['action']
            if action in ('cameras', 'camera_rgb'):
                stage = self.context.get_stage()
                require(not self.loading() and stage is not None, '请先打开场景')
                if action == 'cameras':
                    paths = getattr(getattr(self.owned, 'host', None), 'monitor_paths', None)
                    preferred = paths if isinstance(paths, list) else []
                    result = {'cameras': self.views.catalog(stage, preferred)}
                else:
                    import re
                    ticket = query['token']
                    require(re.fullmatch('[0-9a-f]{32}', ticket), '无效取帧请求')
                    folder = self.parent / ('.view-' + ticket)
                    require(folder.is_dir() and not folder.is_symlink(), '取帧已取消')
                    result = self.views.frame(stage, query['run'], folder)
            else:
                if action == 'frame':
                    self.capture_frame(query['token'])
                elif action != 'status':
                    self.command(action, query['run'], query['token'])
                result = self.status()
            response = json.dumps(result, ensure_ascii=False, allow_nan=False).encode()
        except (
            ImportError,
            ValueError,
            TypeError,
            KeyError,
            OSError,
            RuntimeError,
            AttributeError,
            IndexError,
        ) as exc:
            response = json.dumps(
                {"error": str(exc)[:400] or type(exc).__name__}, ensure_ascii=False
            ).encode()
        if addr:
            try:
                self.socket.sendto(response, addr)
            except OSError:
                pass

    def _scene_status(self, root, controlled):
        p = self.panel
        if self.loading():
            progress = None
            try:
                # Kit reports files loaded and total files to load, not bytes or elapsed time.
                _, loaded, total = self.context.get_stage_loading_status()
                if type(loaded) is int and type(total) is int and total > 0 and 0 <= loaded <= total:
                    progress = 100 * loaded // total
            except (AttributeError, RuntimeError, TypeError, ValueError):
                pass  # An unavailable counter must not block status or abort.
            return True, "正在加载场景资源", progress
        if p._scene_pending:
            return True, "等待打开场景", None
        if p._scene_wait:
            return True, "等待场景打开完成", None
        if self.pending:
            return True, "等待挂载试验", None
        if controlled:
            return False, "试验已挂载", 100
        if root and root.realPath:
            return False, "场景已打开", 100
        return False, "未打开场景", None

    def status(self):
        p = self.panel
        stage = self.context.get_stage()
        root = stage.GetRootLayer() if stage is not None else None
        run = p._run
        controlled = run is not None and run is self.owned
        loading, scene_phase, scene_progress = self._scene_status(root, controlled)
        playing = self.timeline.is_playing()
        vehicles = []
        fault = str(getattr(run,'fault',None) or '')[:512] if controlled else ''
        diagnosis = None
        if fault:
            from evaluation.diagnosis import classify
            title,page,action=classify(fault,'failed')
            diagnosis=dict(title=title,page=page,action=action,fault=fault)
        if controlled:
            for robot, channel in run.channels.items():
                s = getattr(channel, "sample", None)
                if not s:
                    continue
                from vehicle_core.slot import reference
                from vehicle_core.visual import goal_errors

                case = channel.scene.case
                base = case.map_from_world.compose(channel.pose)
                center = channel.model.center(base)
                distance, yaw = goal_errors(channel.model, base, reference(case, s["phase"]))
                visits = case.settings.get("fleet", {}).get("patrol", [])
                progress = None
                if visits:
                    index = s["visit"]
                    comp = channel.group["standby"]["comparison"] if getattr(channel,"alternate",False) else visits[index]["comparison"]
                    progress = dict(number=index+1, total=len(visits), cycle=comp["repeat"],
                                    target=comp["target"]["id"], waiting=not s["dispatched"])
                vehicles.append(
                    {
                        "robot": robot, "progress": progress,
                        "phase": s["phase"],
                        "wait": s.get("wait_reason", ""),
                        "retreat": s.get("retreat"),
                        "wait_s": (s["stamp_ns"] - s.get("wait_since_ns", s["stamp_ns"])) / 1e9,
                        "phase_s": (s["stamp_ns"] - s.get("phase_stamp_ns", s["stamp_ns"])) / 1e9,
                        "minimum": s.get("minimum_mm"),
                        "model": s["model"],
                        "supplier_name": Path(case.settings.get("vehicle", {}).get("supplier_asset", {}).get("path","")).name,
                        "mode": s["actuation"],
                        "center": [center.x, center.y, center.yaw],
                        "measured": s["measured_vxyw"],
                        "demand": s.get("demand_vxyw"),
                        "drive": s.get("drive_vxyw"),
                        "error_mm": distance,
                        "error_deg": yaw,
                        "rtf": self.rtf if self._sample and any(self._sample[0] is c for c in run.channels.values()) else None,
                        "physical": "physical" in s,
                        "velocity_gap": s.get("physical",{}).get("velocity_gap_m_s"),
                        "target_rates": s.get("physical",{}).get("target_rates"),
                        "wheels": s["wheel_rad_s"],
                        "steer": s["steer_rad"],
                        "seconds": s["stamp_ns"] / 1e9,
                        "connected": channel.control.connected,
                    }
                )
        member = getattr(run, "folder", None) if controlled else None
        batch = controlled and type(run) is self.batch_type
        queue = None
        if controlled and member and (member.parent / "mission.json").is_file():
            state = read_json(member.parent / "mission.json")
            leg = next((r for r in state["rounds"] if r["run"] == member.name), None)
            if leg:
                tasks = {t["id"]: t for t in state["tasks"]}
                def label(key):
                    comp = tasks[key].get("comparison")
                    return f"第{comp['repeat']}圈 {comp['target']['id']}" if comp else key
                queue = dict(number=len(state["done"]), total=len(tasks), variant="巡回任务",
                             target=" / ".join(f"{n} {label(k)}" for n,k in leg["jobs"].items()),
                             paused=False, evaluating=run.current is None, upcoming=[])
        if batch and member:
            index = next((i for i, r in enumerate(run.rows) if r["run"] == member.name), None)
            if index is not None:
                queue = {
                    "number": index + 1,
                    "total": len(run.rows),
                    "variant": run.rows[index]["variant"][:96],
                    "target": run.rows[index]["target"][:96],
                    "paused": (run.root / "paused").is_file(),
                    "evaluating": run.current is None,
                    "upcoming": [
                        r["target"][:96] for r in run.rows[index + 1 : index + 6] if "rejected" not in r
                    ],
                }
        return {
            "supplier": run.status() if controlled and getattr(run,"supplier_trial",False) else None,
            "supply": run.loop.supply.status() if controlled and getattr(getattr(run,"loop",None),"supply",None) else None,
            "member": member.name if member else "",
            "queue": queue,
            "pending": self.pending,
            "view": VIEWS[self.view_index],
            "camera_available": controlled and bool(getattr(getattr(run, "host", None), "camera", None)),
            "bench": controlled and getattr(self, "bench", False),
            "started": controlled and self.started,
            "online": True,
            "ros_domain_id": os.environ.get("ROS_DOMAIN_ID") or None,
            "session": self.session,
            "token": self.token,
            "run": self.name,
            "controlled": controlled,
            "busy": bool(run is not None or p._preparing or p._preview),
            "loading": loading,
            "scene_phase": scene_phase,
            "scene_progress": scene_progress,
            "usd": root.realPath if root else "",
            "auto_ros": True,
            "timeline": "playing" if playing else "stopped" if self.timeline.is_stopped() else "paused",
            "batch": batch,
            "pause_requested": controlled and getattr(run, "pause_requested", False),
            "vehicles": vehicles, "diagnosis": diagnosis,
            "message": p._status.text[:512],
        }

    def _available(self, name):
        p = self.panel
        require(p._run is None and not p._preparing and not p._preview, "仿真引擎已有任务或预览，请先结束")
        require(
            self.timeline.is_stopped()
            and not self.loading()
            and not p._scene_wait
            and not p._scene_pending,
            "请先在 仿真引擎停止时间线并等待场景加载完毕",
        )
        folder = run_folder(self.parent, name, advanced=True)
        from .preflight import fresh
        fresh(folder)
        return folder

    def _attach(self, folder):
        p = self.panel
        if not (folder / "dynamics.json").is_file():
            require_station(station(self.parent))
        p._attach(folder)  # Existing path verifies stage, creates locks and issues ros.request.
        require(p._run is not None, p._status.text)
        self.bench = (folder / "dynamics.json").is_file()
        self.started = False
        self.owned, self.stage, self.name = p._run, self.context.get_stage(), folder.name

    def command(self, action, name, token):
        require(token == self.token, "控制状态已改变，请刷新后重试")
        self.token = uuid4().hex
        p = self.panel
        if self.pending:
            require(action == "abort" and name == self.pending, "正在等待场景加载，请勿重复挂载")
            self.pending = ""
            p._status.text = "已取消挂载，等待 仿真引擎完成场景加载。"
            return
        if action in ("open", "setup", "attach"):
            folder = self._available(name)
            if action != "attach":
                if action == "setup" and not (folder / "dynamics.json").is_file():
                    require_station(station(self.parent))
                target = first_case(folder).assets["usd"]
                if action == "setup":
                    stage = self.context.get_stage()
                    root = stage.GetRootLayer() if stage is not None else None
                    if root and root.realPath and Path(root.realPath).resolve() == target:
                        # Match Host.check_stage: Kit's anonymous session layer may
                        # carry viewport state. Never discard unsaved file edits.
                        require(not root.dirty and not any(
                            layer.realPath and layer.dirty for layer in stage.GetUsedLayers()
                        ), "场景存在未保存的修改，请保存或还原后重新准备试验")
                        self._attach(self._available(name))
                        return
                p._scene_pending = target
                try:
                    p._open_if_ready(time.monotonic())
                except Exception:
                    p._scene_pending = p._scene_wait = None
                    raise
                if action == "open":
                    return
                if p._scene_wait:
                    self.pending = name
                    return
                folder = self._available(name)
            self._attach(folder)
            return
        require(p._run is not None and p._run is self.owned and self.name == name, "不能控制其他任务")
        if action == "abort":
            p._abort()
            return
        require(self.context.get_stage() == self.stage and not self.loading(), "当前场景已更换")
        if action.startswith("supply_"):
            supply = getattr(getattr(self.owned,"loop", None), "supply", None)
            require(supply and self.started and self.timeline.is_playing() and not self.owned.fault,
                    "补料任务未在运行")
            supply.confirm(action.removeprefix("supply_"))
            return
        if action in VIEWS:
            require(getattr(p._run.host, "camera", None), "当前 仿真引擎视口不可用")
            previous, self.view_index = self.view_index, VIEWS.index(action)
            try:
                p._run.host.set_view()
            except Exception:
                self.view_index = previous
                raise
        elif action == "play":
            require(not getattr(self.owned, "fault", None) and not getattr(self.owned, "closed", False),
                    "试验已结束或发生故障，请核对记录")
            require(
                not self.started and self.timeline.is_stopped() and not getattr(self.owned, "steps", 0),
                "时间线不是初始停止状态",
            )
            require(not (self.parent / name / "halt.json").exists(), "站点不可用或已中止")
            if not getattr(self, "bench", False):
                require_station(station(self.parent))
            self.timeline.play()
            self.started = True
        elif action in ("pause_after", "resume"):
            require(
                type(p._run) is self.batch_type and self.timeline.is_playing(),
                "只有运行中的批次支持目标间暂停",
            )
            p._pause(action == "pause_after")
        else:
            raise ValueError("未知动作")


def _domain_check(remote):
    # Studio and Kit each check their own environment. Never infer a launcher default.
    local = os.environ.get("ROS_DOMAIN_ID")
    if remote in (None, "") or not local:
        missing = "导航服务心跳" if remote in (None, "") else "本进程"
        return "unknown", f"{missing}未提供域，未核验 ROS_DOMAIN_ID"
    for label, value in (("本进程", local), ("导航服务", remote)):
        if type(value) not in (str, int) or not str(value).isascii() or not str(value).isdigit():
            return "invalid", f"{label} ROS_DOMAIN_ID 格式无效"
    if local.lstrip("0") != str(remote).lstrip("0"):
        return "mismatch", f"ROS_DOMAIN_ID 不一致（本进程 {local}，导航服务 {remote}）"
    return "matched", f"ROS_DOMAIN_ID 一致（{local}）"


def require_station(info):
    require(info["online"], info["reason"])
    status, reason = _domain_check(info.get("ros_domain_id"))
    require(status in ("matched", "unknown"), reason)
    if status == "unknown":
        logging.getLogger(__name__).warning(reason)


def station(parent):
    heartbeat = parent / ".mrp-station.json"
    result = {
        "path": str(parent),
        "socket_ok": len(str(destination(parent) / "io.sock").encode()) < 100,
        "online": False,
        "reason": "未检测到导航服务心跳",
        "ros_domain_id": None,
        "domain_status": "unknown",
        "packages": [],
    }
    if heartbeat.is_symlink() or not heartbeat.is_file():
        return result
    try:
        data = read_json(heartbeat)
        if data["parent"] != str(parent) or data["ros"] != "jazzy":
            result["reason"] = "共享目录不一致或不是 ROS 2 Jazzy"
        elif not abs(time.time() - data["time"]) < 6:
            result["reason"] = "导航服务心跳过期，请检查服务状态或时钟"
        elif isinstance(data["packages"], list) and all(isinstance(p, str) for p in data["packages"]):
            domain = data.get("ros_domain_id")
            status, reason = _domain_check(domain)
            result.update(
                online=status in ("matched", "unknown"),
                reason="已收到 Jazzy 导航服务心跳，" + reason,
                ros_domain_id=domain,
                domain_status=status,
                packages=data["packages"],
                rviz=data.get("rviz") is True,
                rviz_control=data.get("rviz_control") is True,
                display=data.get("display") is True,
            )
    except (OSError, ValueError, KeyError, TypeError, OverflowError):
        result["reason"] = "无法读取导航服务心跳"
    return result
