"""Local-only Studio API. The browser can select IDs, never arbitrary host paths."""

import json
import sqlite3
from base64 import b64encode
from contextlib import asynccontextmanager, closing
import asyncio
import logging
from pathlib import Path
from shutil import move
from tempfile import TemporaryDirectory
from threading import Lock
from time import strftime
from uuid import uuid4
from typing import Literal

from fastapi import FastAPI, HTTPException, Request, Response
from fastapi.responses import JSONResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field
from starlette.middleware.trustedhost import TrustedHostMiddleware

from vehicle_core.launcher import destination, prepared_scene, rerun

from . import scenes, usd_library, vendor
from .advanced import Fleet, Matrix
from .engine import Engine
from .scheduler import Scheduler
from .host_usage import HostUsage
from .bridge import ENDPOINT, rpc, run_folder, station
from .preflight import check_navigation, inspect_run
from .history import list_runs, read_run
from .projects import FAB, ROOT, SITE, Draft, Projects, PresetSave

WEB = Path(__file__).parent / "frontend/dist"


class QueueEdit(BaseModel):
    revision: int = Field(ge=0)
    ids: list[str] | None = Field(max_length=500)


class Command(BaseModel):
    chain: bool = False
    revision: int | None = None
    action: Literal[
        "open",
        "attach",
        "play",
        "abort",
        "pause_after",
        "resume",
        "setup",
        "view_auto",
        "view_follow",
        "view_top",
        "view_original",
        "supply_request", "supply_pickup", "supply_ready", "supply_admit",
        "supply_deliver", "supply_receive", "supply_reserve", "supply_alternate",
    ]
    run: str = Field(min_length=1, max_length=255)
    token: str = Field(pattern="^[a-f0-9]{32}$")


class Named(BaseModel):
    name: str = Field(min_length=1, max_length=255)


class RvizSetting(BaseModel):
    enabled: bool = Field(strict=True)


def create_app(home, runs, courses=(), archives=(), usd_files=(), robots=(), *, launcher=None):
    store = Projects(home, runs, [*courses, SITE, FAB])
    # A broken bundled map must not silently select the historical demo.
    site_key = next(key for key, (path, _) in store.sources.items() if path == SITE)
    store.grid(site_key, image=False)
    engine = Engine(store, launcher)
    roots = [store.runs, *(p.resolve(strict=True) for p in archives)]
    sample = ROOT / "dist/FAB-p01"
    if (sample / "results.csv").is_file() and not sample.is_symlink():
        roots.append(sample.parent)
    roots = list(dict.fromkeys(roots))
    scheduler = Scheduler(store)
    from . import planar
    lab = planar.Lab(home)

    def tick():
        if not run_lock.acquire(blocking=False):
            return
        try:
            scheduler.tick(kit, lambda name, token: engine.submit(
                Command(action='setup', run=name, token=token), background_control))
        finally:
            run_lock.release()

    @asynccontextmanager
    async def lifespan(_app):
        done = asyncio.Event()
        async def watch():
            while not done.is_set():
                try:
                    await asyncio.to_thread(tick)
                except Exception:
                    logging.exception('Studio queue check failed')
                try:
                    await asyncio.wait_for(done.wait(), 2)
                except TimeoutError:
                    pass
        task = asyncio.create_task(watch())
        try:
            yield
        finally:
            tours.close()
            await asyncio.to_thread(lab.close)
            done.set()
            await task

    app = FastAPI(docs_url=None, redoc_url=None, openapi_url=None, lifespan=lifespan)

    @app.get('/api/trial-queue')
    def get_queue():
        return scheduler.get()

    @app.post('/api/trial-queue')
    def update_queue(edit: QueueEdit):
        with run_lock:
            return scheduler.edit(edit.revision, edit.ids)
    from . import capacity, acceptance
    planar.mount(app,lab,store)
    from .fleet_tour_api import FleetTours
    tours = FleetTours(app, lab, store)
    from . import manual
    manual.mount(app, store)
    capacity.mount(app,store)
    acceptance.mount(app,store)
    app.add_middleware(TrustedHostMiddleware, allowed_hosts=["localhost", "127.0.0.1"])

    @app.middleware("http")
    async def same_origin(request: Request, call_next):
        origin = request.headers.get("origin")
        if request.url.path.startswith("/api/") and (
            request.headers.get("x-mrp-studio") != "1"
            or (origin and origin != "http://" + request.headers.get("host", ""))
        ):
            return JSONResponse({"detail": "请求来源未通过验证，请从 Studio 页面重试"}, status_code=403)
        response = await call_next(request)
        response.headers["X-Frame-Options"] = "DENY"
        response.headers["X-Content-Type-Options"] = "nosniff"
        response.headers["Cache-Control"] = "no-store"
        return response

    async def invalid(request, exc):
        return JSONResponse({"detail": str(exc) or "输入无效"}, status_code=422)

    for error in (ValueError, KeyError, OSError):
        app.add_exception_handler(error, invalid)

    @app.get("/api/start")
    def start():
        templates, warnings = [], []
        for key in list(store.sources):
            try:
                templates.append(store.template(key))
            except (ValueError, KeyError, OSError, TypeError, AttributeError) as e:
                if key == site_key:
                    raise ValueError(f"默认现场地图不可用，请检查 {SITE.name} 和 maps 目录。{e}") from e
                warnings.append(f"{store.sources[key][0].name}：{e}")

        def paths(items):
            return [str(Path(p).expanduser().resolve()) for p in items]

        return {
            "api_version": 32,
            "templates": templates,
            "projects": store.list(),
            "trash": store.list(True),
            "warnings": warnings,
            "paths": {
                "home": str(store.db.parent),
                "runs": str(store.runs),
                "courses": paths(courses),
                "history": paths(archives),
                "usd": paths(usd_files),
                "robots": paths(robots),
                "launcher": str(engine.launcher) if engine.launcher else None,
            },
        }

    usage = HostUsage()

    @app.get("/api/host-usage")
    def host_usage():
        return usage.sample()

    @app.get("/api/station")
    def health():
        return station(store.runs)

    @app.post("/api/station/rviz")
    def configure_rviz(setting: RvizSetting):
        info = station(store.runs)
        if not info.get('online') or not info.get('rviz_control'):
            raise HTTPException(409, '请连接支持 RViz2 控制的新版导航服务')
        if setting.enabled and (not info.get('display') or 'rviz2' not in info['packages']):
            raise HTTPException(409, '导航服务需要安装 rviz2 并配置图形显示环境')
        with TemporaryDirectory(dir=store.runs, prefix='.rviz-') as temp:
            draft = Path(temp) / 'setting.json'
            draft.write_text(json.dumps({'enabled': setting.enabled}))
            draft.replace(store.runs / '.mrp-rviz.json')
        return {'enabled': setting.enabled}

    capture_lock = asyncio.Lock()

    @app.get('/api/cameras')
    def cameras():
        result = rpc(store.runs, 'cameras')
        if 'cameras' not in result:
            raise ValueError('请更新并重启 Kit 扩展')
        return result['cameras']

    camera_slots = asyncio.Semaphore(4)

    @app.get('/api/cameras/{key}')
    async def camera_image(key: str):
        import io
        import re
        from PIL import Image
        if not re.fullmatch('[0-9a-f]{32}', key):
            raise HTTPException(404)

        def capture():
            ticket = uuid4().hex
            folder = store.runs / ('.view-' + ticket)
            folder.mkdir(mode=0o700)
            raw = folder / 'rgb'
            try:
                frame = rpc(store.runs, 'camera_rgb', key, ticket)
                if frame.get('ready') is False:
                    return Response(status_code=204)
                if not frame.get('ready') or raw.is_symlink() or not raw.is_file() or raw.stat().st_size != 640*360*3:
                    raise ValueError('原生相机没有返回完整画面')
                image = Image.frombytes('RGB', (640,360), raw.read_bytes())
                out = io.BytesIO()
                image.save(out, 'JPEG', quality=85)
                return Response(out.getvalue(), media_type='image/jpeg')
            finally:
                raw.unlink(missing_ok=True)
                folder.rmdir()
        async with camera_slots:
            return await asyncio.to_thread(capture)

    @app.get("/api/viewport")
    async def viewport(request: Request):
        from uuid import uuid4

        if capture_lock.locked():
            raise HTTPException(409, "视口取帧中")
        async with capture_lock:
            ticket = uuid4().hex
            folder = store.runs / (".view-" + ticket)
            folder.mkdir(mode=0o700)
            image = folder / "frame.png"
            try:
                await asyncio.to_thread(rpc, store.runs, "frame", "", ticket)
                for _ in range(100):
                    if await request.is_disconnected():
                        raise HTTPException(499)
                    if image.is_file() and not image.is_symlink():
                        if image.stat().st_size > 32 * 1024**2:
                            raise ValueError("视口过大，请降低分辨率")
                        data = await asyncio.to_thread(image.read_bytes)
                        if data.startswith(b"\x89PNG\r\n\x1a\n") and data.endswith(b"IEND\xaeB`\x82"):
                            return Response(data, media_type="image/png")
                    await asyncio.sleep(.04)
                raise HTTPException(504, "仿真引擎未输出完整画面，请检查视口渲染")
            finally:
                image.unlink(missing_ok=True)
                folder.rmdir()

    @app.post("/api/control-checks")
    def control_checks():
        from evaluation.standard_motion import run
        return run()

    @app.post("/api/comparison-grid")
    def comparison_grid(draft: Draft):
        from vehicle_core.experiments import comparison_grid
        from vehicle_core.model import load_model
        plan = draft.matrix_plan
        if plan is None:
            raise ValueError("缺少试验设计参数")
        if plan.sensor_layouts is not None and draft.structure and draft.structure.values.get('mounted_navigation'):
            raise ValueError('传感器布局对照请切换为三层虚拟基准')
        if plan.sensor_layouts is not None and (draft.vehicle_source!='design' or draft.vendor):
            raise ValueError('传感器布局对比仅支持自研底盘')
        original = load_model(store.source(draft.source)[1]["vehicle"]).name if draft.model=="original" else None
        fixed = draft.vehicle_source=="supplier" and draft.robot_plan and draft.robot_plan.physical
        return comparison_grid(draft.model,draft.size,draft.planner,draft.controller,
                               plan.model_dump(),original=original,fixed=fixed, tuning_values=draft.nav_tuning, slow=draft.low_rtf)

    @app.post("/api/validation/{scenario}")
    def validation(scenario: Literal["chassis", "physical", "docking", "patrol", "async", "shared", "traffic"]):
        from .validation import prepare
        return {"id": prepare(store, scenario)}

    @app.get("/api/preflight/{name}")
    def preflight(name: str):
        try:
            return inspect_run(store.runs, name)
        except (TypeError, IndexError, AttributeError, OverflowError) as exc:
            raise ValueError("试验输入结构异常，请重新准备") from exc

    def probe():
        try:
            return rpc(store.runs)
        except TimeoutError:
            return {"online": False, "waiting": True, "message": "引擎暂未响应，正在等待下一次状态回执"}
        except (OSError, ValueError) as exc:
            return {"online": False, "message": str(exc)}

    @app.get("/api/kit")
    def kit():
        return engine.status(probe)

    @app.post("/api/kit/launch")
    def launch():
        return engine.launch()

    @app.post("/api/kit/load", status_code=202)
    def load_scene(command: Command):
        if command.action not in ('open', 'setup', 'attach'):
            raise HTTPException(422, '仅支持打开场景或挂载试验')
        return engine.submit(command, background_control)

    def background_control(command, sent):
        with run_lock:
            return send_control(command, sent)

    # Do not let a second browser attach a run between the status check and the move.
    run_lock = Lock()

    @app.post("/api/kit")
    def control(command: Command):
        with run_lock:
            state = scheduler.get()
            if command.chain and (command.action != 'play' or state['revision'] != command.revision
                                  or state['ids'][:1] != [command.run] or len(state['ids']) < 2):
                raise HTTPException(409, '接续队列发生变化，未发送启动指令')
            result = send_control(command)
            scheduler.acknowledge(state, command, result)
            return result

    def send_control(command: Command, sent=None):
        try:
            if command.action in ("setup", "attach", "play"):
                if Path(command.run).name != command.run or command.run.startswith("."):
                    raise ValueError("请选择共享目录直属的试验")
                root = store.runs / command.run
                if not root.is_dir() or root.is_symlink():
                    raise HTTPException(503, "试验目录不可用，请检查试验记录和仿真连接")
                if (not (root/"fleet.json").is_symlink()
                        and (root/"fleet.json").is_file() and "supply" not in rpc(store.runs)):
                    from .bridge import first_case
                    if first_case(run_folder(store.runs, command.run, advanced=True)).settings["fleet"].get("supply"):
                        raise ValueError("仿真服务不支持补料条件，已阻止发车。请更新仿真服务。")
            if command.action in ("setup", "attach"):
                check_navigation(preflight(command.run), station(store.runs))
            if command.action == "play":
                # Inputs are already locked after attach. Recheck packages before starting the clock.
                check_navigation(inspect_run(store.runs,command.run,attached=True),station(store.runs))
            if sent:
                sent()
            return rpc(store.runs, command.action, command.run, command.token)
        except OSError as exc:
            raise HTTPException(
                503, "未收到仿真引擎回执，请先核对仿真运行的连接与任务状态，不要重复发送。"
            ) from exc

    @app.post("/api/repeat/{name}")
    def repeat(name: str, subset: Literal["all", "failed", "remaining"] = "all"):
        previous = run_folder(store.runs, name)
        target = destination(store.runs)
        if subset == "all":
            rerun(previous, target)
        else:
            from vehicle_core.batch import retry

            if not (previous / "batch.json").is_file():
                raise ValueError("仅正式批次支持按结果重测")
            retry(previous, target, failed_only=subset == "failed")
        return {
            "id": target.name,
            "path": str(target),
            "usd": str(prepared_scene(target)),
            "status": "prepared",
        }

    @app.post("/api/finalists/{name}")
    def finalists(name: str, limit: int = 3, policy: str = "speed"):
        from vehicle_core import batch, course
        from evaluation.ranking import finalists as shortlist, rank, POLICIES
        course.require(policy in POLICIES,"请选择有效的选型偏好")

        root = run_folder(store.runs, name)
        course.require(1 <= limit <= 10 and (root / "batch.json").is_file()
                       and not (root / "batch.json").is_symlink() and not (root / "halt.json").exists(),
                       "请使用已完成批次，每种载荷选择 1 至 10 个方案")
        rows = batch.roster(root)
        snapshot = read_run(root, comparison=True)
        course.require(snapshot.get("ranking"), "无完整入围记录")
        # Verify evidence again rather than dispatching from a potentially stale CSV.
        records = [batch.summarize(root, row) for row in rows]
        selected = shortlist(records, rows, limit, policy)
        course.require(selected and rank(records,rows,policy)==rank(snapshot["rows"],rows,policy),
                       "验收证据缺失或排名变化，请重新生成结果")
        target = destination(store.runs)
        batch.retry(root, target, repeat_all=True, variants=selected)
        course.write_json(target/"studio-shortlist.json", dict(parent=name, variants=sorted(selected), limit=limit, policy=policy))
        return dict(id=target.name, path=str(target), usd=str(prepared_scene(target)), status="prepared")

    @app.post("/api/registration")
    def registration(pairs: list[scenes.Pair]):
        return scenes.registration(pairs)

    @app.post("/api/scene/{key}")
    def scene(key: str, layout: scenes.Layout | None = None):
        path, raw = store.source(key)
        grid, image = store.grid(key, layout)
        return {"map_from_world": raw.get("map_from_world"), "floor": raw.get("floor_z_m",0),
                "map_only": path == SITE and not (path.parent / raw["usd"]).is_file(),
                **scenes.scene_info(path == FAB, raw, layout), **map_info(key, grid, image)}

    @app.get("/api/map/{key}")
    def grid_image(key: str):
        return map_info(key, *store.grid(key))

    def map_info(key, grid, image):
        return {
            "key": key,
            "width": grid.width * grid.resolution,
            "height": grid.height * grid.resolution,
            "resolution": grid.resolution,
            "origin": grid.origin,
            "png": b64encode(image).decode("ascii"),
        }

    @app.get("/api/projects/{project}/versions")
    def versions(project: str):
        return store.versions(project)

    @app.post("/api/dependencies")
    def dependencies(draft: Draft):
        return store.dependencies(draft)

    @app.post("/api/projects")
    def save(draft: Draft, project: str | None = None, revision: int = 0):
        return store.save(draft, project, revision)

    @app.post("/api/projects/{project}/recycle")
    def recycle(project: str, revision: int, action: Literal["archive","restore","purge"]):
        return store.recycle(project,revision,action)

    @app.post("/api/matrix")
    def matrix(plan: Matrix):
        return plan.prepare(store)

    @app.post("/api/fleet/check")
    def check_fleet(plan: Fleet):
        return plan.check(store)

    @app.post("/api/projects/{project}/prepare-fleet")
    def prepare_fleet(project: str, revision: int):
        return Fleet.from_project(store, project, revision)

    @app.post("/api/fleet")
    def fleet(plan: Fleet):
        return plan.prepare(store)

    @app.post("/api/physics/{name}")
    def physics(name: str, parameters: dict[str, float]):
        with run_lock:
            return prepare_physics(name, parameters)

    def prepare_physics(name, parameters):
        from isaac_runtime.dynamics import prepare
        from vehicle_core.course import write_json

        source = run_folder(store.runs, name)
        if not (source / "manifest.json").is_file():
            raise ValueError("仅支持已通过的单车试验")
        record = read_run(source)
        if record["kind"] != "single" or record["status"] != "passed":
            raise ValueError("仅支持已通过的单车试验")
        target = destination(store.runs)
        with TemporaryDirectory(dir=store.runs, prefix=".physics-") as temp:
            config = Path(temp) / "physics.json"
            staged = Path(temp) / target.name
            write_json(config, dict(run=str(source), physics=parameters))
            prepare(config, staged)
            staged.rename(target)
        return str(target)

    @app.post("/api/navigation-presets/list")
    def presets(draft: Draft):
        return store.presets(draft)

    @app.post("/api/navigation-presets/save")
    def save_preset(request: PresetSave):
        return store.save_preset(request)

    @app.post("/api/navigation-presets/compare")
    def compare_preset(draft: Draft, name: str, revision: int):
        return store.compare_preset(draft, name, revision)

    @app.post("/api/navigation-safety")
    def navigation_safety(draft: Draft):
        return store.navigation_preview(draft, safety_only=True)

    @app.post("/api/navigation-preview")
    def navigation_preview(draft: Draft):
        return store.navigation_preview(draft, explain=True)

    @app.post("/api/vehicle-check")
    def check_vehicle(draft: Draft):
        return store.check_vehicle(draft)

    @app.post("/api/check")
    def check(draft: Draft):
        return store.check(draft)

    @app.post("/api/projects/{project}/prepare")
    def prepare(project: str, revision: int):
        return store.prepare(project, revision)

    @app.post("/api/vendor/spec")
    def spec(body: vendor.SpecRequest):
        return body.specification.patch()

    @app.get("/api/vendor/template/{model}")
    def supplier_template(model: Literal["differential","mecanum","orthogonal_omni","dual_steer"]):
        return vendor.template(model)

    @app.get("/api/vendor/guide")
    def supplier_guide():
        return Response(Path(__file__).with_name("SUPPLIER.md").read_bytes(), media_type="text/markdown")

    @app.post("/api/site-stations")
    def search_site_stations(draft: Draft, closest: bool = False, robust: bool = True):
        from .site_stations import site_stations
        return site_stations(store, draft, closest=closest, robust=closest and robust, reserve_gate=False)

    @app.post("/api/station-fit")
    def station_fit(draft: Draft):
        from .station_fit import review_stations
        return review_stations(store, draft)

    @app.post("/api/layout-review")
    def layout_review(draft: Draft):
        return store.inspect_layout(draft)

    @app.post("/api/assembly/parts")
    def parts(draft: Draft):
        return store.assembly_parts(draft)

    @app.post("/api/assembly")
    def model(draft: Draft, archive: bool = False):
        return Response(
            store.assembly(draft, archive), media_type="application/zip" if archive else "text/plain"
        )

    @app.get("/api/costmaps/{name}/{layer}")
    def costmap(name: str, layer: Literal["local", "global", "scans"], member: str = "", robot: str = ""):
        from .costmaps import read_costmap
        return read_costmap(store.runs, name, layer, member, robot)

    @app.get("/api/runs")
    def index():
        entries = []
        for i, parent in enumerate(roots):
            for row in list_runs(parent):
                if parent == sample.parent and row["id"] != sample.name:
                    continue
                entries.append(dict(row, source=i))
        return sorted(entries, key=lambda r: -r["mtime"])

    @app.post("/api/runs/delete")
    def delete_run(body: Named):
        with run_lock:
            state = scheduler.get()
            if body.name in state['ids'] and state['phase'] in ('watching', 'evaluating', 'mounting'):
                raise HTTPException(409, '请先停止后台接续，再移除队列中的试验')
            result = recycle_run(body.name)
            if body.name in state['ids']:
                scheduler.edit(state['revision'], [name for name in state['ids'] if name != body.name])
            return result

    def recycle_run(name: str):
        if Path(name).name != name or name.startswith("."):
            raise HTTPException(404)
        folder = store.runs / name
        if folder.is_symlink() or not folder.is_dir() or folder == sample:
            raise HTTPException(404)
        markers = ("manifest.json", "batch.json", "fleet.json", "mission.json", "dynamics.json", "screen.json")
        if not any((folder / f).is_file() and not (folder / f).is_symlink() for f in markers):
            raise ValueError("不是可回收的试验目录")
        record = read_run(folder)
        with closing(sqlite3.connect(store.db)) as db:
            if db.execute("SELECT 1 FROM acceptance_runs WHERE id=? UNION ALL SELECT 1 FROM study_runs WHERE run=?",
                          (name, name)).fetchone():
                raise ValueError("该记录属于联合验收或规模试验，需保留原始证据")
        if record["kind"] == "single":
            # PhysX trials reference their original single-run directory by absolute path.
            for other in store.runs.iterdir():
                config = other / "dynamics.json"
                if (other.name.startswith(".") or other.is_symlink() or config.is_symlink()
                        or not config.is_file() or config.stat().st_size > 2 * 1024 * 1024):
                    continue
                try:
                    params = json.loads(config.read_bytes())
                except ValueError:
                    continue
                if isinstance(params, dict) and params.get("run") == str(folder):
                    raise ValueError(f"动力学试验 {other.name} 仍引用该记录，请先处理关联试验")
        try:
            state = rpc(store.runs)
        except ConnectionError as exc:
            endpoint = store.runs / ENDPOINT
            if endpoint.exists() or endpoint.is_symlink():
                raise HTTPException(503, "无法确认引擎占用状态，未删除记录") from exc
            state = {}
        except (OSError, ValueError) as exc:
            raise HTTPException(503, "无法确认引擎占用状态，未删除记录") from exc
        # Kit retains the last run name after unloading it.
        if (state.get("pending") == name or (state.get("controlled", True) and state.get("run") == name)
                or (state.get("busy") and not state.get("controlled"))):
            raise ValueError("仿真引擎仍在使用试验目录，请先卸载再删除")
        if record["status"] == "pending":
            raise ValueError("试验仍在运行或等待结果，请确认结束后再删除")
        trash = store.db.parent / "trash-runs"
        if trash.is_symlink() or trash.resolve() == store.runs or trash.resolve().is_relative_to(folder):
            raise ValueError("回收目录不能与运行目录重叠或使用符号链接")
        trash.mkdir(mode=0o700, parents=True, exist_ok=True)
        target = trash / (strftime("%Y%m%d-%H%M%S-") + uuid4().hex[:12] + "-" + name)
        move(str(folder), str(target))
        return {"id": name, "trash": str(target)}

    @app.get("/api/runs/{source}/{name}")
    def detail(source: int, name: str, trajectory: bool = False, geometry: bool = False, member: str = "",
               timeline: bool = False, audit: bool = False, sensitivity: bool = False):
        if not 0 <= source < len(roots) or Path(name).name != name or name in (".", ".."):
            raise HTTPException(404)
        parent = roots[source]
        folder = parent / name
        if folder.is_symlink() or not folder.is_dir() or (parent == sample.parent and folder != sample):
            raise HTTPException(404)
        if sensitivity:
            from .sensitivity import analyze
            from vehicle_core.nav_config import NAV_FIELDS
            return dict(analyze(folder), labels={k: (v['label']+' '+v['unit']).strip()
                                                  for k,v in NAV_FIELDS.items() if v['sweep']})
        if timeline:
            from .history import replay_member, timeline as intervals
            if not member or not (folder / 'fleet.json').is_file():
                raise ValueError('请选择车队成员')
            return intervals(replay_member(folder, member))
        if member and (geometry or trajectory or audit):
            from .history import replay_member
            folder = replay_member(folder, member)
        if audit:
            from .history import trial_audit
            try:
                return trial_audit(folder)
            except (OSError, TypeError, ValueError, KeyError, OverflowError, RecursionError) as exc:
                raise ValueError('取证记录缺失、过大或格式不正确') from exc
        if geometry:
            from .history import replay_model
            return replay_model(folder, store, parent / name if source == 0 else None)
        if trajectory:
            from .history import replay
            return replay(folder)
        result = dict(read_run(folder, comparison=True), source=source, path=str(folder))
        if result.get("ranking"):
            from evaluation.ranking import POLICIES,prioritize
            result["preferences"]={key:prioritize(result["ranking"],key) for key in POLICIES}
        if source == 0 and result["kind"] == "single":
            file = folder/"studio.json"
            if file.is_file() and not file.is_symlink() and file.stat().st_size<=2097152:
                try:
                    draft = Draft.model_validate(json.loads(file.read_bytes())["draft"])
                    if draft.vendor and draft.vendor.physics:
                        result["physics"] = draft.vendor.physics.model_dump(exclude_none=True)
                except (OSError, ValueError, TypeError, KeyError):
                    pass
        return result

    from . import robot_trials
    robot_trials.mount(app,store,robots)
    usd_library.mount(app, store, usd_files)
    if WEB.is_dir():
        app.mount("/", StaticFiles(directory=WEB, html=True))
    return app
