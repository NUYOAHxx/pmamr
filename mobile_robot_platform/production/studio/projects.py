"""Studio drafts are not RUNs. Only startup-approved courses can supply asset paths."""

import json
import sqlite3
import tempfile
from contextlib import closing
from hashlib import sha256
from io import BytesIO
from pathlib import Path
from typing import Literal
from uuid import uuid4
from zipfile import ZIP_DEFLATED, ZipFile

from PIL import Image
from pydantic import BaseModel, ConfigDict, Field, StrictBool, StrictFloat, field_validator, model_validator

from vehicle_core import batch, course, design, fab, launcher, viewer
from vehicle_core.model import MODELS, load_model
from vehicle_core.physics import DEFAULTS
from vehicle_core.nav_config import NATIVE_TARGET, graceful_profile, navigation_selection, strategy_catalog, vehicle_profile, tuning, editor_profile, TUNING_LIMITS, NAV_FIELDS, DIRECT_APPROACH, NATIVE_TARGET, NATIVE_RPP_STRAIGHT, NATIVE_RPP_TURN
from vehicle_core.workbench import dimensions

from . import mechanics, scenes
from .vendor import Product

ROOT = Path(__file__).resolve().parents[1]
FAB = ROOT / "scenes/FAB/course.json"


class NavigationSweep(BaseModel):
    model_config = ConfigDict(extra='forbid', allow_inf_nan=False)
    key: str
    values: list[StrictFloat] = Field(min_length=2, max_length=16)


class MatrixDraft(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)
    all: bool
    nav: bool
    loads: bool = False
    sensor_layouts: dict[str, StrictBool] | None = None
    sweep: NavigationSweep | None = None
    secondary: NavigationSweep | None = None

    @model_validator(mode='after')
    def require_primary(self):
        if self.secondary and not self.sweep:
            raise ValueError('第二个扫描轴需要主参数')
        return self
    models: list[str] | None = Field(default=None,min_length=1,max_length=4)
    planners: list[str] | None = Field(default=None,min_length=1,max_length=4)
    controllers: list[str] | None = Field(default=None,min_length=1,max_length=4)
    axes: list[tuple[float,float,float]] = Field(min_length=3,max_length=3)


class JointBinding(BaseModel):
    model_config = ConfigDict(extra="forbid")
    name: str = Field(default="", max_length=128)
    sign: Literal[-1,1] = 1


class RobotPlan(BaseModel):
    physical: bool = False
    joints: dict[str,JointBinding] = Field(default_factory=dict,max_length=8)
    body: str = Field(default="",max_length=128)
    model_config = ConfigDict(extra="forbid")
    key: str = Field(default="", pattern=r"^([a-f0-9]{64})?$")
    name: str = Field(default="",max_length=512)
    rotation: Literal[0,90,180,270] = 0
    drive: bool = False
    duration: str = Field(default="3",max_length=32)
    rows: list[tuple[str,str]] = Field(default_factory=lambda:[("","1"),("","1")],min_length=1,max_length=32)


class VehicleProfile(BaseModel):
    design_physics: dict[str,float] | None = Field(default=None,max_length=16)
    vehicle_source: Literal["design","supplier"] = "design"
    robot_plan: RobotPlan | None = None
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)
    model: Literal["original", "differential", "mecanum", "orthogonal_omni", "dual_steer"]
    size: tuple[float, float, float]
    speed: float = Field(gt=0, le=3)
    structure: mechanics.Structure | None = None
    vendor: Product | None = None
    planner: Literal["navfn", "smac", "smac2d", "lattice"]
    controller: Literal["dwb", "mppi", "rpp", "graceful", "nmpc"]
    motion: dict[Literal["reverse","lateral","yaw_rate","linear_accel","angular_accel","fine_speed"], float] = Field(default_factory=dict)
    nav_tuning: dict[str, StrictFloat] = Field(default_factory=dict,max_length=len(TUNING_LIMITS))


class Route(BaseModel):
    model_config = ConfigDict(extra="forbid")
    ids: list[str] = Field(min_length=1, max_length=24)
    cycles: int = Field(default=1, ge=1, le=10)
    return_home: bool = False


class FleetDraft(BaseModel):
    missing_starts: list[int] = Field(default_factory=list,max_length=9)
    missing_goals: list[int] = Field(default_factory=list,max_length=9)
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)
    jobs: list[tuple[float,float,float,float,float,float,int]] = Field(max_length=9)
    zones: list[dict] = Field(max_length=32)
    bays: list[tuple[float,float,float]] = Field(default_factory=list, max_length=16)
    auto: bool
    supply: bool = False
    standby: str | None = Field(default=None,max_length=48)
    dispatch: Literal["rounds", "async"] = "rounds"
    routes: list[Route | None] | None = Field(default=None, max_length=9)
    profiles: list[VehicleProfile] | None = Field(default=None, max_length=9)

    @model_validator(mode="after")
    def match_jobs(self):
        if any(not 0<=i<len(self.jobs) for i in self.missing_starts+self.missing_goals):
            raise ValueError('已删除的点不属于当前车队')
        if self.routes is not None and len(self.routes) != len(self.jobs):
            raise ValueError("巡回路线与车辆数不一致")
        if self.profiles is not None and len(self.profiles) != len(self.jobs):
            raise ValueError("车辆配置与任务数不一致")
        return self


class Draft(VehicleProfile):
    # Retain the last pose for editing, never execute it while unplaced.
    missing_start: bool = False
    missing_goal: bool = False
    keepouts: list[tuple[float,float,float,float]] = Field(default_factory=list,max_length=32)
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False, str_strip_whitespace=True)
    name: str = Field(min_length=1, max_length=80)
    source: str
    start: tuple[float, float, float]
    goal: tuple[float, float, float]
    low_rtf: bool = False
    mode: Literal["single","matrix","fleet"] = "single"
    matrix_plan: MatrixDraft | None = None
    single_goal: bool = False
    route: Route | None = None
    fleet_plan: FleetDraft | None = None
    layout: scenes.Layout | None = None
    anchors: list[scenes.Pair] | None = Field(default=None, min_length=3, max_length=64)
    stops: list[scenes.Stop] = Field(default_factory=list, max_length=24)
    station_repeats: int = Field(default=1, ge=1, le=10)
    entry_mm: int | None = Field(default=None, ge=80, le=600, multiple_of=10)
    # None keeps legacy automatic behaviour (docking stations / adaptive gates only).
    # True or False explicitly runs or skips the post-navigation precision stage for every segment.
    precision_stop: bool | None = None

    def arrival_defaults(self):
        # Project arrival checks use the same configurable final tolerance for
        # navigation and post-navigation precision, including point targets.
        return {}

    def navigation_options(self):
        return {**self.arrival_defaults(), **self.nav_tuning}

    @field_validator('low_rtf')
    @classmethod
    def retire_budget_override(cls, value: bool) -> bool:
        # Accept saved v1 drafts without silently capping a new run's Nav2 parameters.
        return False


class PresetSave(BaseModel):
    model_config = ConfigDict(extra='forbid', str_strip_whitespace=True)
    draft: Draft
    name: str = Field(min_length=1, max_length=64)
    note: str = Field(max_length=200, default='')
    revision: int = Field(ge=0, strict=True)


class Projects:
    def __init__(self, home, runs, sources):
        self.runs = runs.resolve()
        self.db = home / "studio.sqlite3"
        self.sources = {}
        self.robots = {}
        for file in sources:
            path = file.resolve(strict=True)
            fingerprint = course.digest(path)
            key = sha256((str(path) + ":" + fingerprint).encode()).hexdigest()[:20]
            self.sources[key] = (path, fingerprint)
        for folder in (home, self.runs):
            folder.mkdir(mode=0o700, parents=True, exist_ok=True)
        with closing(sqlite3.connect(self.db)) as db, db:
            db.execute(
                "CREATE TABLE IF NOT EXISTS projects (id TEXT PRIMARY KEY, revision INTEGER, draft TEXT)"
            )

            db.execute("""CREATE TABLE IF NOT EXISTS navigation_presets (
                model TEXT, name TEXT, revision INTEGER, note TEXT, policy TEXT, generated TEXT,
                PRIMARY KEY(model,name,revision))""")
            db.execute("CREATE TABLE IF NOT EXISTS robot_files (key TEXT PRIMARY KEY, path TEXT)")
            for key,path in db.execute("SELECT key,path FROM robot_files"):
                if sha256(path.encode()).hexdigest()==key:
                    self.robots[key] = Path(path)
            db.execute("CREATE TABLE IF NOT EXISTS trash (id TEXT PRIMARY KEY, revision INTEGER, draft TEXT)")

            db.execute("CREATE TABLE IF NOT EXISTS revisions (id TEXT, revision INTEGER, draft TEXT, PRIMARY KEY(id,revision))")
            for table in ("projects", "trash"):
                db.execute(f"INSERT OR IGNORE INTO revisions SELECT * FROM {table}")

    def approve_robot(self, path):
        key = sha256(str(path).encode()).hexdigest()
        with closing(sqlite3.connect(self.db)) as db, db:
            db.execute("INSERT OR REPLACE INTO robot_files VALUES (?,?)",(key,str(path)))
        self.robots[key] = path
        return key

    def versions(self, project):
        with closing(sqlite3.connect(self.db)) as db:
            return [dict(id=project, revision=r, draft=json.loads(d)) for r,d in db.execute(
                "SELECT revision,draft FROM revisions WHERE id=? ORDER BY revision DESC", (project,))]

    def recycle(self, project, revision, action):
        origin, target = ("projects","trash") if action == "archive" else ("trash","projects")
        with closing(sqlite3.connect(self.db)) as db, db:
            db.execute("BEGIN IMMEDIATE")
            row = db.execute(f"SELECT draft FROM {origin} WHERE id=? AND revision=?", (project, revision)).fetchone()
            if not row:
                raise ValueError("项目已变更，请刷新后重试")
            if action != "purge":
                db.execute(f"INSERT INTO {target} VALUES (?,?,?)", (project,revision+1,row[0]))
                db.execute("INSERT INTO revisions VALUES (?,?,?)", (project,revision+1,row[0]))
            else:
                db.execute("DELETE FROM revisions WHERE id=?", (project,))
            db.execute(f"DELETE FROM {origin} WHERE id=?", (project,))
        return {"id":project,"revision":revision+1,"draft":json.loads(row[0])}

    def list(self, archived=False):
        with closing(sqlite3.connect(self.db)) as db:
            return [
                {"id": i, "revision": r, "draft": json.loads(d)}
                for i, r, d in db.execute("SELECT * FROM trash ORDER BY rowid DESC" if archived else "SELECT p.* FROM projects p JOIN revisions r ON p.id=r.id AND p.revision=r.revision ORDER BY r.rowid DESC")
            ]

    def save(self, draft, project=None, revision=0):
        self.source(draft.source)
        raw = draft.model_dump_json()
        with closing(sqlite3.connect(self.db)) as db, db:
            if project is None:
                revision = 0
                project = uuid4().hex
                db.execute("INSERT INTO projects VALUES (?,1,?)", (project, raw))
            else:
                changed = db.execute(
                    "UPDATE projects SET draft=?,revision=revision+1 WHERE id=? AND revision=?",
                    (raw, project, revision),
                )
                if not changed.rowcount:
                    raise ValueError("项目已被其他窗口更新，请刷新或另存为新项目。")
            db.execute("INSERT INTO revisions VALUES (?,?,?)", (project,revision+1,raw))
        return {"id": project, "revision": revision + 1, "draft": draft}

    def source(self, key):
        if key not in self.sources:
            raise ValueError("此场景未加载，请恢复原场景资源后重试。")
        path, fingerprint = self.sources[key]
        data = path.read_bytes()
        if sha256(data).hexdigest() != fingerprint:
            raise ValueError("原配置已改变，请重启 Studio 后基于新配置创建项目。")
        raw = json.loads(data)
        if {"comparison", "fleet", "vehicle_model", "variants", "scan"} & raw.keys():
            raise ValueError("请选择未冻结的单车单点 course 配置。")
        return path, raw

    def template(self, key):
        path, raw = self.source(key)
        try:
            course.map_assets(raw, path.parent)
        except (OSError, ValueError) as exc:
            raise ValueError(f"场景地图不可用：{exc}") from exc
        usd = (path.parent / raw["usd"]).resolve()
        course.require(usd.is_file(), "场景文件缺失")
        v = load_model(raw["vehicle"])
        nav = navigation_selection(raw, v)
        is_fab = path == FAB
        name = "FAB · 三机台验证场" if is_fab else f"{path.parent.name} / {path.stem}"
        draft = Draft(
            name=name,
            source=key,
            model=v.name if is_fab else "original",
            size=[840, 510, 612] if is_fab else [d * 1000 for d in (v.length, v.width, v.height)],
            speed=v.forward,
            start=raw["start_center_map"],
            goal=raw["goal_center_map"],
            nav_tuning=raw.get("nav_tuning", {}),
            low_rtf=False,
            **nav,
        )
        if is_fab:
            # The FAB template's original center is for the baseline 810 mm body.
            from vehicle_core.workbench import target_center
            draft.goal = tuple(target_center(load_model(self.vehicle(draft)), scenes.geometry(None)[4][0]))
        return {
            "name": name,
            "draft": draft,
            "original": v.name,
            "physics_defaults": DEFAULTS,
            "usd": str(usd),
            "synthetic": is_fab,
            "nav_limits": TUNING_LIMITS, "nav_fields": NAV_FIELDS, "direct_approach": DIRECT_APPROACH, "native_target": NATIVE_TARGET,
            "native_rpp_straight": NATIVE_RPP_STRAIGHT, "native_rpp_turn": NATIVE_RPP_TURN,
            "base_strategies": {k: graceful_profile(m) for k,m in MODELS.items() if k != "carter"},
            "strategy_catalog": {name: strategy_catalog(m) for name, m in {
                **MODELS,
                **({'carter': v} if v.name == 'carter' else {}),
                **({v.name: v} if v.name not in MODELS else {}),
            }.items()},
            "profiles": {k: dict(editor_profile(m), **{key:getattr(m,key) for key in
                ("forward","reverse","lateral","yaw_rate","linear_accel","angular_accel","fine_speed")})
                for k,m in {**MODELS, **({"carter":v} if v.name=="carter" else {})}.items()},
            "structures": {name: mechanics.controls(name) for name in MODELS},
            "clearance": raw.get("clearance_m", {}).get("static", 0.01),
        }

    def scene(self, key, layout, out):
        path, raw = self.source(key)
        if layout is not None:
            course.require(path == FAB, "正式场景只读，不能应用合成布局")
            raw = fab.write_scene(*self.scene_args(layout, out))
            path = out / "course.json"
        return path, raw

    @staticmethod
    def scene_args(layout, out):
        cfg, w, h, boxes, faces = scenes.geometry(layout)
        return cfg, out, w, h, boxes, faces

    def grid(self, key, layout=None, *, image=True):
        with tempfile.TemporaryDirectory() as tmp:
            path, raw = self.scene(key, layout, Path(tmp) / "preview")
            return self.raster(path, raw, image=image)

    def raster(self, path, raw, *, image=True):
        files = course.map_assets(raw, path.parent)
        grid = course.load_grid(files["map_yaml"], files.get("map_image") or files["map_pgm"])
        if not image:
            return grid, None
        image = Image.frombytes("L", (grid.width, grid.height), grid.data).transpose(
            Image.Transpose.FLIP_TOP_BOTTOM
        )
        palette = [0] * 768
        for i, rgb in [(0, (197, 209, 214)), (1, (244, 248, 249)), (101, (47, 70, 85))]:
            palette[3 * i : 3 * i + 3] = rgb
        image.putpalette(palette)
        buf = BytesIO()
        image.save(buf, format="PNG")
        return grid, buf.getvalue()

    def vehicle_inputs(self, draft):
        """Validate editable parameters without hashing a large asset on every keystroke."""
        spec = self.chassis(draft)
        if draft.vehicle_source != "supplier":
            if draft.design_physics is not None:
                from vehicle_core.physics import parameters
                spec = dict(spec, physics=parameters(load_model(spec), draft.design_physics))
            return spec, None
        plan = draft.robot_plan
        file = self.robots.get(plan.key) if plan else None
        course.require(file and file.is_file() and not file.is_symlink() and file.name == plan.name,
                       "厂商模型文件不可用，请在车辆设计中重新选择")
        course.require(spec["model"] != "carter", "请为厂商车选择对应的等效底盘")
        if plan.physical:
            from vehicle_core.joint_drive import validate_mapping
            course.require(not (draft.structure and draft.structure.values.get("loaded")),
                           "请关闭参数化载荷，使用已装载的厂商模型")
            validate_mapping({k:v.model_dump() for k,v in plan.joints.items()}, load_model(spec))
            course.require(plan.body.strip().isidentifier(), "请填写厂商底盘刚体名称")
        return spec, file

    def vehicle(self, draft):
        spec, file = self.vehicle_inputs(draft)
        if file is None:
            return spec
        plan = draft.robot_plan
        asset = dict(path=str(file), sha256=course.digest(file), rotation=plan.rotation)
        if plan.physical:
            asset.update(joints={k:v.model_dump() for k,v in plan.joints.items()}, body=plan.body.strip())
        return dict(spec, supplier_asset=asset)

    def chassis(self, draft):
        course.require(not draft.vendor or draft.model != "original", "厂商规格需要明确的等效底盘")
        if draft.model == "original":
            course.require(draft.structure is None, "现场标定只读，请切换到自研底盘再编辑结构")
            return self.source(draft.source)[1]["vehicle"]
        if not all(50 <= d <= 5000 for d in draft.size):
            raise ValueError("请检查单位：车身尺寸应在 50–5000 mm 之间。")
        spec = mechanics.selection(draft.model, draft.size, draft.speed, draft.structure)
        if spec.get('design',{}).get('mounted_navigation'):
            course.require(not (draft.mode=='fleet' or draft.vehicle_source=='supplier' or draft.design_physics is not None
                               or draft.entry_mm or (draft.mode=='matrix' and draft.matrix_plan and draft.matrix_plan.sensor_layouts is not None)),
                           '双扫描器闭环仅支持自研单车运动学仿真，不能使用车队、自动切入或传感器布局对照')
        if draft.motion:
            spec.setdefault("overrides", {}).update(draft.motion)
            load_model(spec)
        return spec

    def assembly_parts(self, draft):
        return mechanics.assembly_data(self.chassis(draft))

    def inspect_layout(self,draft):
        from vehicle_core.workspace_plan import inspect
        path, raw = self.source(draft.source)
        grid,_ = self.grid(draft.source,draft.layout,image=False)
        targets = scenes.targets(draft.stops,raw,path==FAB,draft.layout) if draft.stops else []
        plan = draft.fleet_plan
        jobs = []
        if draft.mode=="fleet" and plan and plan.jobs:
            for i,row in enumerate(plan.jobs):
                profile = draft.model_copy(update=plan.profiles[i].model_dump()) if plan.profiles else draft
                route = plan.routes[i] if plan.routes else None
                jobs.append(dict(vehicle=self.chassis(profile),start=row[:3],goal=row[3:6],
                                 route=route.model_dump() if route else None))
        else:
            route = draft.route if draft.mode!="matrix" else None
            jobs.append(dict(vehicle=self.chassis(draft),start=draft.start,goal=draft.goal,
                             reset=not route and (draft.mode=="matrix" or not draft.single_goal),
                             route=route.model_dump() if route else None))
        return inspect(grid,jobs,targets,draft.keepouts,raw.get("clearance_m",dict(static=.01,vehicle=.01)),
                       plan.bays if plan and draft.mode=="fleet" else ())

    def settings(self, draft, out):
        course.require(not draft.missing_start, '起点已删除，请在场景设计重新放置车辆')
        uses_stations = draft.stops and (draft.mode == 'matrix' or draft.route or not draft.single_goal)
        course.require(not draft.missing_goal or uses_stations, '临时终点已删除，请重新放置终点或指定工位')
        path, raw = self.scene(draft.source, draft.layout, out)
        synthetic = self.sources[draft.source][0] == FAB
        if draft.layout is not None:
            # For newly authored scenes, probe free space at the actual start, which
            # must also pass the full footprint check. Keep surveyed site probes intact.
            for probe in raw["coverage"]["overlap_probes"]:
                if probe["expected_obstacle_root"] is None:
                    probe["map_xyz"][:2] = draft.start[:2]
        if draft.anchors is not None:
            course.require(not synthetic, "合成布局的锚点由场景生成器管理")
            scenes.apply_registration(raw, draft.anchors)
        raw.update(
            vehicle=self.vehicle(draft),
            start_center_map=list(draft.start),
            goal_center_map=list(draft.goal),
            navigation={"planner": draft.planner, "controller": draft.controller},
            low_rtf=draft.low_rtf,
        )
        if draft.keepouts:
            from vehicle_core.workspace_plan import apply_keepouts
            apply_keepouts(raw,path.parent,out/"traffic",draft.keepouts)
        raw["nav_tuning"] = draft.navigation_options()
        tuning(raw)
        plan = {}
        if draft.stops and not (draft.mode == "single" and draft.single_goal and not draft.route):
            plan["targets"] = scenes.targets(draft.stops, raw, synthetic, draft.layout)
            if draft.entry_mm is not None and draft.mode != "fleet" and not (draft.mode == "single" and draft.route):
                plan.update(entry_distance_m=draft.entry_mm / 1000, adaptive_entry=True)
        return path, raw, plan

    def presets(self, draft):
        model = load_model(self.vehicle_inputs(draft)[0]).name
        with closing(sqlite3.connect(self.db)) as db:
            rows = db.execute('SELECT name,revision,note,policy FROM navigation_presets '
                              'WHERE model=? ORDER BY name,revision DESC', (model,))
            return [dict(name=name, revision=revision, note=note, policy=json.loads(policy))
                    for name,revision,note,policy in rows]

    def save_preset(self, request):
        draft = request.draft
        model = load_model(self.vehicle_inputs(draft)[0]).name
        generated = self.navigation_preview(draft)
        policy = draft.model_dump(include={'planner','controller','nav_tuning'})
        with closing(sqlite3.connect(self.db)) as db, db:
            db.execute('BEGIN IMMEDIATE')
            current = db.execute('SELECT COALESCE(MAX(revision),0) FROM navigation_presets '
                                 'WHERE model=? AND name=?',(model,request.name)).fetchone()[0]
            course.require(request.revision == current, '策略已有新版本，请刷新预设库再保存')
            db.execute('INSERT INTO navigation_presets VALUES (?,?,?,?,?,?)',
                       (model,request.name,current+1,request.note,json.dumps(policy),json.dumps(generated)))
        return dict(name=request.name,revision=current+1)

    def compare_preset(self, draft, name, revision):
        model = load_model(self.vehicle_inputs(draft)[0]).name
        with closing(sqlite3.connect(self.db)) as db:
            row = db.execute('SELECT policy,generated FROM navigation_presets WHERE model=? AND name=? AND revision=?',
                             (model,name,revision)).fetchone()
        course.require(row is not None, '当前车型没有该预设版本')
        policy = json.loads(row[0])
        updated = self.navigation_preview(draft.model_copy(update=policy))
        def differences(before, after, prefix=''):
            for key in sorted(before.keys() | after.keys()):
                left, right = before.get(key), after.get(key)
                if isinstance(left,dict) and isinstance(right,dict):
                    yield from differences(left,right,prefix+key+'.')
                elif left != right:
                    yield dict(key=prefix+key,before=left,after=right)
        return dict(policy=policy, changes=list(differences(self.navigation_preview(draft),updated)),
                    drift=list(differences(json.loads(row[1]),updated)))

    def navigation_preview(self, draft, *, safety_only=False, explain=False):
        from types import SimpleNamespace
        from vehicle_core.nav_config import nav_parameters
        model = load_model(self.vehicle_inputs(draft)[0])
        source = self.source(draft.source)[1]
        settings = {k: source[k] for k in ('clearance_m', 'inflation_m', 'parked') if k in source}
        settings.update(navigation=dict(planner=draft.planner, controller=draft.controller),
                        nav_tuning=draft.navigation_options(), low_rtf=draft.low_rtf)
        if safety_only:
            from vehicle_core.nav_config import safety_configuration
            return safety_configuration(model,settings,vehicle_profile(model,settings))
        params = nav_parameters(SimpleNamespace(model=model, settings=settings, frame=lambda name: 'robot01/'+name))
        server = params['controller_server']['ros__parameters']
        preview = dict(control_hz=server['controller_frequency'], forward=model.forward, planner=params['planner_server']['ros__parameters']['GridBased'],
                    controllers={name: server[name] for name in server['controller_plugins']},
                    progress=server['progress_checker'], goal=server['goal_checker'],
                    costmaps={scope:params[scope+'_costmap'][scope+'_costmap']['ros__parameters']
                              for scope in ('local','global')},
                    monitor=params['collision_monitor']['ros__parameters'],
                    smoother=params['velocity_smoother']['ros__parameters'])

        if explain:
            from .nav_review import review
            preview['arrival_defaults'] = draft.arrival_defaults()
            preview['review'] = review(draft, model, preview)
            from vehicle_core.nav_config import safety_configuration
            safety = safety_configuration(model, settings, vehicle_profile(model, settings))
            preview['safety'] = dict(warnings=safety['warnings'], stopping_m=safety['stopping_m'],
                                     scan_hz=safety['scan']['hz'])
        return preview

    def check_vehicle(self, draft):
        spec, _ = self.vehicle_inputs(draft)
        model = load_model(spec)
        navigation_selection({"navigation": dict(planner=draft.planner, controller=draft.controller)}, model)
        safety = self.navigation_preview(draft, safety_only=True)
        course.require(not safety["errors"], "；".join(safety["errors"]))
        return {"model": model.name}

    def dependencies(self, draft):
        issues = []
        try:
            path, raw = self.source(draft.source)
            course.require((path.parent/raw["usd"]).is_file(), "场景文件缺失")
            self.grid(draft.source, draft.layout)
        except (OSError, ValueError, KeyError):
            issues.append("场景配置、根文件或地图不可用，请核对场景资源")
        profiles = draft.fleet_plan.profiles if draft.fleet_plan else None
        for i, profile in enumerate([draft, *(profiles or [])]):
            try:
                member = draft.model_copy(update=profile.model_dump()) if i else draft
                self.check_vehicle(member)
            except (OSError, ValueError, KeyError) as exc:
                issues.append((f"车 {i}" if i else "默认车") + " · " + str(exc))
        ids = {stop.id for stop in draft.stops}
        routes = draft.fleet_plan.routes if draft.fleet_plan else None
        needed = {key for route in [draft.route, *(routes or [])] if route for key in route.ids}
        if draft.fleet_plan and draft.fleet_plan.standby:
            needed.add(draft.fleet_plan.standby)
        if needed - ids:
            issues.append("缺少工位 · " + "、".join(sorted(needed-ids)))
        return issues

    def check(self, draft):
        stations = []
        with tempfile.TemporaryDirectory() as tmp:
            path, raw, plan = self.settings(draft, Path(tmp) / "preview")
            if draft.route and draft.mode == "single":
                from .routes import single
                case, stations = single(path, raw, draft, plan, None)
            elif plan:
                specs = plan.pop("targets")
                for case in scenes.station_cases(path, raw, specs, plan):
                    gate = case.nav_goal
                    comp = case.settings["comparison"]
                    stations.append(
                        {
                            "target": comp["target"],
                            "center": case.settings["goal_center_map"],
                            "gate": [gate.x, gate.y, gate.yaw] if plan else None,
                        }
                    )
            else:
                case = course.load_case(path, raw)
        from vehicle_core.sensor_coverage import coverage
        from vehicle_core.nav_config import nav_parameters, safety_configuration
        safety = safety_configuration(case.model,case.settings,vehicle_profile(case.model,case.settings))
        path_controller = nav_parameters(case)['controller_server']['ros__parameters']['FollowPath']
        speed = next(path_controller[k] for k in ('desired_linear_vel', 'vx_max', 'max_vel_x') if k in path_controller)
        v = case.model
        return dict(
            **dimensions(v),
            controller_speed=speed,
            sensor_coverage={k:coverage(v)[k] for k in ("roof_blocked_deg","directions")},
            estimated_stop_m=safety['stopping_m'],
            safety_warnings=safety['warnings'],
            safety_limits=safety['effective'],
            stopping_m=v.forward**2 / (2 * v.linear_accel),
            model=v.name,
            speed=v.forward,
            wheels=len(v.wheels),
            stations=stations,
        )

    def saved_draft(self, project, revision):
        with closing(sqlite3.connect(self.db)) as db:
            row = db.execute(
                "SELECT draft FROM projects WHERE id=? AND revision=?", (project, revision)
            ).fetchone()
        if not row:
            raise ValueError("请保存最新项目后重新准备。")
        return Draft.model_validate_json(row[0])

    def prepare(self, project, revision):
        draft = self.saved_draft(project, revision)
        course.require(draft.mode == "single", "当前项目不是单车任务，请在试验与选型中按任务类型准备")
        target = launcher.destination(self.runs)
        assets = self.runs / ".studio-scenes" / target.name
        path, raw, plan = self.settings(draft, assets)
        if draft.route and draft.mode == "single":
            from .routes import single
            case, _ = single(path, raw, draft, plan, target)
            plan = {}
        elif plan:
            approach = {k: v for k, v in plan.items() if k != "targets"}
            # Check every target before writing a batch. Move only resolved references into the new recipe.
            for case in scenes.station_cases(path, raw, plan["targets"], approach):
                pass
            for key, file in case.assets.items():
                if key == "carter_usd":
                    raw["vehicle"]["official_asset"]["usd"] = str(file)
                else:
                    raw[key] = str(file)
            if not draft.layout and not draft.keepouts:
                assets.mkdir(mode=0o700, parents=True, exist_ok=False)
            course.write_json(assets / "course.json", raw)
            plan.update(
                course="course.json",
                repeats=draft.station_repeats,
                variants=[{"id": "studio", "vehicle": raw["vehicle"]}],
            )
            course.write_json(assets / "stations.json", plan)
            rows = batch.prepare_batch(assets / "stations.json", target)
            valid = [r for r in rows if "rejected" not in r]
            course.require(bool(valid), "全部工位被通行性预检拒绝，请查看运行记录：" + target.name)
            for r in valid:
                case = course.verify_run(target / r["run"])
        else:
            if draft.layout:
                course.write_json(assets / "course.json", raw)
            course.prepare(path, target, raw)
            case = course.verify_run(target)
        course.write_json(
            target / "studio.json",
            {"project": project, "revision": revision, "draft": draft.model_dump()},
        )
        return {
            "id": target.name,
            "path": str(target),
            "usd": str(case.assets["usd"]),
            "status": "prepared",
            "skipped": len(rows) - len(valid) if plan else 0,
        }

    def assembly(self, draft, archive=False):
        selection = self.vehicle(draft)
        with tempfile.TemporaryDirectory() as t:
            folder = Path(t) / "model"
            data = design.export(selection, folder)
            viewer.write_viewer(folder / "index.html", [data])
            if not archive:
                return (folder / "index.html").read_bytes()
            buf = BytesIO()
            with ZipFile(buf, "w", ZIP_DEFLATED) as out:
                for file in sorted(folder.iterdir()):
                    out.write(file, file.name)
            return buf.getvalue()
