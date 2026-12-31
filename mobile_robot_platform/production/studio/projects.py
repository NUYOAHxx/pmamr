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
from vehicle_core.nav_config import POINT_ARRIVAL, POINT_XY_M, POINT_YAW_RAD, HANDOFF_XY_M, HANDOFF_YAW_RAD
from vehicle_core.nav_config import point_strategies, station_strategies, graceful_profile, navigation_selection, strategy_catalog, vehicle_profile, tuning, editor_profile, TUNING_LIMITS, NAV_FIELDS, DIRECT_APPROACH, NATIVE_TARGET, NATIVE_RPP_STRAIGHT, NATIVE_RPP_TURN
from vehicle_core.workbench import dimensions

from . import mechanics, scenes
from .strategy_evidence import with_samples
from .vendor import Product

ROOT = Path(__file__).resolve().parents[1]
FAB = ROOT / "scenes/FAB/course.json"
SITE = course.SITE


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
    # Preview only. Never inherit a parked single-vehicle setting.
    precision_stop: bool = False
    missing_starts: list[int] = Field(default_factory=list,max_length=9)
    missing_goals: list[int] = Field(default_factory=list,max_length=9)
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)
    jobs: list[tuple[float,float,float,float,float,float,int]] = Field(max_length=9)
    zones: list[dict] = Field(max_length=32)
    bays: list[tuple[float,float,float]] = Field(default_factory=list, max_length=16)
    auto: bool
    park_finished: bool = Field(default=False, strict=True, exclude_if=lambda value: not value)
    supply: bool = False
    receipt_source: Literal["simulated", "operator"] = "simulated"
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


class DirectionZone(BaseModel):
    model_config = ConfigDict(extra='forbid', allow_inf_nan=False)
    axis: Literal['x', 'y']
    sign: int = Field(strict=True)
    bounds: tuple[StrictFloat, StrictFloat, StrictFloat, StrictFloat]

    @model_validator(mode='after')
    def valid(self):
        x, y, u, v = self.bounds
        if self.sign not in (-1, 1) or x >= u or y >= v:
            raise ValueError('单向区方向或边界无效')
        return self


class Draft(VehicleProfile):
    direction_checks: list[DirectionZone] = Field(default_factory=list, max_length=32)
    direction_detour: bool = Field(default=False, strict=True)
    link_grid_goal: bool = Field(default=False, strict=True)
    align_before_goal: bool = Field(default=False, strict=True)
    straighten_pivot: bool = Field(default=False, strict=True)
    hybrid_approach: Literal['handoff', 'corridor', 'turn', 'reserve'] | None = None
    drive_rise_ms: int = Field(default=0, strict=True, ge=0, le=300)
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
    platform_continuous: bool = Field(default=True, strict=True)
    # Optional per-project override of the site static clearance / expanded outline (m).
    # None keeps the course.json clearance_m.static value.
    static_clearance_m: StrictFloat | None = Field(default=None, ge=0.0, le=1.0)

    def rehearsal_scope(self):
        """Keep inactive point and station options in the draft only."""
        if self.mode == 'fleet' or (self.mode == 'single' and self.route):
            options = dict(hybrid_approach=None, align_before_goal=False,
                           straighten_pivot=False, link_grid_goal=False)
            if self.mode == 'fleet':
                options.update(precision_stop=False, entry_mm=None)
            return self.model_copy(update=options)
        if self.mode == 'single' and self.entry_mm and not self.station_entry_mm():
            return self.model_copy(update=dict(entry_mm=None))
        return self

    def arrival_profile(self):
        # Gates, station insertions and fleet jobs keep their original contracts.
        if (self.mode == 'single' and not self.precision_stop and not self.route
                and (self.single_goal or not self.stops)):
            return POINT_ARRIVAL
        return None

    def simulation_arrival(self):
        if self.mode == 'fleet':
            return {'precision_stop': True} if self.fleet_plan and self.fleet_plan.precision_stop else {}
        if self.mode == 'single':
            if self.precision_stop or self.station_entry_mm():
                return {'precision_stop': True}
            if self.arrival_profile():
                return {'arrival_profile': POINT_ARRIVAL}
        return {}

    def fleet_options(self, model, resolution, precision):
        if not precision:
            return dict(self.nav_tuning)
        member = self.model_copy(update=dict(mode='single', single_goal=True, stops=[], route=None,
                                             fleet_plan=None, entry_mm=None, precision_stop=True))
        return member.planar_options(model, resolution=resolution)

    def station_entry_mm(self):
        """Preferred approach length. The swept-footprint search chooses the safe gate."""
        if self.mode != 'single' or not self.stops or (self.single_goal and not self.route):
            return None
        if self.entry_mm is not None:
            return self.entry_mm
        # A single free destination has no departure. On a tour this is the
        # search ceiling for free stops and the preferred stroke for machines.
        machine = any(s.goal_center_map is None and
                      (not self.route or s.id in self.route.ids) for s in self.stops)
        tour = self.route and (len(self.route.ids) > 1 or self.route.return_home or self.route.cycles > 1)
        if self.precision_stop and (machine or tour):
            return 250
        return None

    def continuous_arrival_options(self, model, *, resolution=None):
        """Continuous control to the point checker or to a precision handoff.

        This is deliberately limited to a free single destination. Station, route,
        and fleet jobs have their own entry, occupancy, and release contracts.
        """
        if (self.mode != 'single' or self.route or not self.single_goal
                or (self.precision_stop and self.controller not in ('dwb', 'mppi'))
                or self.nav_tuning.get('terminal_range_m') is not None
                or self.nav_tuning.get('goal_xy_m', 0) >= course.FINE_CAPTURE_M
                or not getattr(self, 'platform_continuous', True)
                or self.hybrid_approach or self.align_before_goal
                or self.controller not in ('rpp', 'dwb', 'mppi')):
            return {}
        from vehicle_core.nav_config import continuous_options
        return continuous_options(self.controller)


    def arrival_defaults(self, model, *, resolution=None):
        """Handoff and point checker defaults. Explicit overrides take precedence."""
        if (self.mode == 'single' and self.precision_stop and self.controller == 'nmpc'
                and not self.nav_tuning.get('terminal_range_m')):
            return dict(goal_xy_m=HANDOFF_XY_M, goal_yaw_rad=HANDOFF_YAW_RAD)
        if (self.station_entry_mm() and self.precision_stop is not False
                and self.controller != 'nmpc'
                and not self.nav_tuning.get('terminal_range_m') and not self.nav_tuning.get('rpp_center_budget')):
            return self.handoff_budget(model, resolution, .05, .08)
        if self.arrival_profile():
            if self.controller == 'graceful' and not self.hybrid_approach and not any(
                    key in self.nav_tuning for key in ('goal_xy_m', 'goal_yaw_rad',
                                                       'path_xy_reserve_m', 'path_yaw_reserve_rad')):
                # Reserve the centre's rotation around the drive axle. The
                # public acceptance limits still apply to the original pose.
                from math import hypot
                offset = hypot(model.center_x, model.center_y)
                if offset:
                    return dict(goal_xy_m=POINT_XY_M * .75,
                                goal_yaw_rad=min(POINT_YAW_RAD, POINT_XY_M * .25 / offset))
            return dict(goal_xy_m=POINT_XY_M, goal_yaw_rad=POINT_YAW_RAD)
        if (self.mode == 'single' and self.precision_stop and model.name in MODELS
                and self.controller != 'nmpc' and not self.route and (self.single_goal or not self.stops)
                and not self.nav_tuning.get('terminal_range_m') and not self.nav_tuning.get('rpp_center_budget')):
            if model.holonomic or (self.controller == 'graceful' and self.planner != 'smac'):
                return self.handoff_budget(model, resolution, .08, .12)
            if self.planner == 'smac2d' and self.controller in ('dwb', 'rpp'):
                # The checker follows the grid endpoint, the handoff checks
                # the requested body centre. Keep the full cell diagonal.
                return self.handoff_budget(model, resolution, .10, .15)
            return dict(goal_xy_m=.10, goal_yaw_rad=.15)
        return {}

    def handoff_budget(self, model, resolution, xy, yaw):
        from math import ceil, sqrt, tau
        from vehicle_core.nav_config import lattice_filepath, uses_smac_hybrid
        result = dict(goal_xy_m=xy, goal_yaw_rad=yaw)
        point_lattice = resolution and self.planner == 'lattice' and self.single_goal and not self.route
        point_rpp = (self.planner == 'smac2d' and self.controller == 'rpp'
                     and (self.single_goal or not self.stops) and not self.route)
        if not resolution or (self.controller not in ('graceful', 'dwb') and not (point_lattice or point_rpp)) or self.hybrid_approach:
            return result
        grid_planner = self.planner == 'smac2d' or (self.planner == 'smac' and not uses_smac_hybrid(
            model, dict(planner=self.planner, controller=self.controller)))
        if grid_planner and 'path_xy_reserve_m' not in self.nav_tuning:
            reserve = ceil(1000 * resolution * sqrt(2)) / 1000
            if reserve < self.nav_tuning.get('goal_xy_m', xy) - .001:
                result['path_xy_reserve_m'] = reserve
        if self.planner == 'lattice' and 'path_yaw_reserve_rad' not in self.nav_tuning:
            from .nav_inventory import lattice_metadata
            angles = sorted(angle % tau for angle in lattice_metadata(lattice_filepath(model, resolution))['heading_angles'])
            if point_lattice:
                from math import remainder
                reserve = ceil(1000 * min(abs(remainder(self.goal[2]-angle, tau)) for angle in angles)) / 1000
            else:
                reserve = ceil(500 * max(right-left for left, right in zip(angles, angles[1:] + [angles[0]+tau]))) / 1000
            if 0 < reserve < self.nav_tuning.get('goal_yaw_rad', yaw) - .001:
                result['path_yaw_reserve_rad'] = reserve
        return result

    def precision_handoff(self, model):
        """Use the point handoff for the stock direct-arrival preset only."""
        from vehicle_core.nav_config import MAP_LIMITS, SAFETY_FIELDS
        if (self.mode != 'single' or (self.stops and not self.single_goal) or self.route or not self.precision_stop
                or self.hybrid_approach or self.planner != 'smac' or self.controller != 'graceful'
                or model.name not in MODELS):
            return {}
        preset = next((s['nav_tuning'] for s in point_strategies(model)
                       if s['planner'] == self.planner and s['controller'] == self.controller), None)
        # Catalogues may recommend different cruise speeds and slowdown radii.
        requested = {k:v for k,v in self.nav_tuning.items() if k not in MAP_LIMITS and k not in SAFETY_FIELDS}
        if not preset or requested not in (preset, graceful_profile(model)['nav_tuning']):
            return {}
        return dict(goal_xy_m=HANDOFF_XY_M, goal_yaw_rad=HANDOFF_YAW_RAD)

    def planar_options(self, model, *, resolution=None):
        # Resolve site settings only when building a run. Never persist a
        # derived cell size as a user override. Frozen packets stay numeric.
        options = self.arrival_defaults(model, resolution=resolution) | self.navigation_options(resolution=resolution)
        if not any(options.get(k) for k in ('path_xy_reserve_m', 'path_yaw_reserve_rad', 'rpp_center_budget')):
            options.update(self.continuous_arrival_options(model, resolution=resolution))
        # Explicit controller limits and path reserves are independent of
        # the final, versioned body-centre check. Presets inherit defaults.
        options.update(self.precision_handoff(model))
        if self.hybrid_approach == 'reserve':
            from .point_goals import point_candidate
            candidate = point_candidate(model, self.planner, self.controller, False, self.nav_tuning)
            if (not self.arrival_profile() or self.link_grid_goal or self.align_before_goal
                    or (model.name, self.planner, self.controller) != ('differential', 'smac', 'graceful')
                    or not candidate):
                raise ValueError('航向预留仅适用于关闭精停的差速单点推荐组合，请核对进场设置')
            options.update(candidate['changes'])
        elif self.hybrid_approach:
            if (self.mode != 'single' or self.route or (not self.precision_stop and self.hybrid_approach == 'handoff')
                    or (self.stops and not self.single_goal) or self.align_before_goal or self.link_grid_goal
                    or (model.name, self.planner, self.controller) != ('differential', 'smac', 'graceful')):
                raise ValueError('进场实验仅适用于差速 Smac Hybrid + Graceful 单车单点，近点交接还需开启精停')
            # Require the preset checker before applying preview-only overrides.
            # The project values remain untouched when the option is switched off.
            if (options.get('angle_quantization_bins') != 360 or options.get('hybrid_forward') != 1
                    or (self.nav_tuning.get('goal_xy_m'), self.nav_tuning.get('goal_yaw_rad'))
                       not in ((None, None), (.000005, .00004))
                    or options.get('graceful_final_rotation') != 1
                    or any(options.get(k) for k in ('path_xy_reserve_m', 'path_yaw_reserve_rad',
                                                    'terminal_range_m', 'rpp_center_budget'))):
                raise ValueError('进场实验需要差速单点推荐的原始交接和朝向参数，请先恢复推荐参数')
            if not self.precision_stop:
                # Graceful owns the last turn. Leave room for coasting and the
                # displacement of the centre relative to the drive axle.
                from math import ceil
                speed = min(model.forward, options.get('graceful_speed_mps', .5))
                # At the start of a linear velocity ramp v(d)=vmax*d/R,
                # peak deceleration is vmax²/R. Round up to whole centimetres.
                radius = ceil(100 * speed**2 / model.linear_accel) / 100
                if radius > 3.:
                    raise ValueError('进场实验所需减速半径超过 3 m，请降低 Graceful 巡航速度')
                # A milliradian moves the nominal centre only 0.12 mm.
                # Keep the same 1 mm location check for axle and centre.
                options.update(goal_xy_m=.001, goal_yaw_rad=.001, graceful_final_rotation=1,
                               graceful_slowdown_m=max(options.get('graceful_slowdown_m', .18), radius))
            elif self.hybrid_approach in ('handoff', 'turn'):
                options.update(goal_xy_m=.015, goal_yaw_rad=.025)
                if self.hybrid_approach == 'turn':
                    options['graceful_final_rotation'] = 1
            else:
                options.update(self.arrival_defaults(model), graceful_final_rotation=1)
        return options

    def navigation_options(self, *, resolution=None):
        # Resolve site settings only when building a run. Never persist a
        # derived cell size as a user override. Frozen packets stay numeric.
        options = dict(self.nav_tuning)
        if resolution is not None and 'local_resolution_m' not in options:
            options['local_resolution_m'] = resolution
        return options

    @field_validator('low_rtf')
    @classmethod
    def retire_budget_override(cls, value: bool) -> bool:
        # Accept saved v1 drafts without silently capping a new run's Nav2 parameters.
        return False


def site_fleet_plan(template, *, precision=False):
    """Bind the shipped two-robot example to this template, in declared order."""
    recipe = course.read_json(SITE.parent / 'fleet.example.json')
    course.require((SITE.parent / recipe['course']).resolve() == SITE, '车队示例与现场地图不一致')
    jobs, profiles = [], []
    for robot, task in zip(recipe['robots'], recipe['tasks'], strict=True):
        course.require(robot['robot'] in task['eligible'], '车队示例与任务分配不匹配')
        jobs.append([*robot['start_center_map'], *task['goal_center_map'], task['priority']])
        profiles.append(VehicleProfile(model=robot['vehicle']['model'], size=template.size,
                                       speed=template.speed, **robot['navigation']))
    return FleetDraft(jobs=jobs, profiles=profiles, precision_stop=precision,
                      auto=False, zones=[], dispatch='async')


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
        self.slices = home.resolve()/'slices'
        self.robots = {}
        for file in sources:
            path = file.resolve(strict=True)
            fingerprint = course.digest(path)
            key = sha256((str(path) + ":" + fingerprint).encode()).hexdigest()[:20]
            self.sources[key] = (path, fingerprint)
        from .usd_slice import register
        for path in sorted(self.slices.glob('*/source.json')):
            if len(path.parent.name) == 32 and path.resolve() == path and path.is_file():
                register(self, path)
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
            rows = [
                {"id": i, "revision": r, "draft": json.loads(d)}
                for i, r, d in db.execute("SELECT * FROM trash ORDER BY rowid DESC" if archived else "SELECT p.* FROM projects p JOIN revisions r ON p.id=r.id AND p.revision=r.revision ORDER BY r.rowid DESC")
            ]
        if archived or len(rows) < 2:
            return rows

        # List-only metadata. Keep the source, nested names and older draft
        # fields exactly as saved, without loading assets or applying defaults.
        for row in rows:
            draft = row["draft"]
            if not draft.get("source"):
                continue
            config = {k: v for k, v in draft.items() if k != "name"}
            encoded = json.dumps(config, sort_keys=True, separators=(",", ":")).encode()
            row["group_id"] = sha256(encoded).hexdigest()
        return rows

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
        if raw.get('mode') == 'slice':
            course.require(path.parent.parent == self.slices and key.startswith('slice-'), '无效的切片来源')
            for file in ('map.yaml','map.png'):
                course.require(course.digest(path.parent/file) == raw['map_hashes'][file], '切片已变更，请重新制图')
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
        is_site = path == SITE
        course.require(is_site or usd.is_file(), "场景文件缺失")
        v = load_model(raw["vehicle"])
        nav = navigation_selection(raw, v)
        is_fab = path == FAB
        name = "历史示例 · FAB 三机台合成场" if is_fab else f"{path.parent.name} / {path.stem}"
        if is_site:
            name = "FAB 现场 · fab_map_true · 25 mm"
        sliced = raw.get('mode') == 'slice'
        if sliced:
            name = f"切片 · {usd.name[:45]} · {raw['slice']['config']['grid_mm']} mm · {key[-6:]}"
        draft = Draft(
            name=name,
            single_goal=sliced or is_site, missing_start=raw.get('missing_start', False), missing_goal=raw.get('missing_goal', False),
            source=key,
            model=v.name if is_fab or is_site or sliced else "original",
            size=[840, 510, 612] if is_fab else [d * 1000 for d in (v.length, v.width, v.height)],
            speed=v.forward,
            start=raw["start_center_map"],
            goal=raw["goal_center_map"],
            nav_tuning=raw.get("nav_tuning", {}),
            low_rtf=False,
            **nav,
        )
        new_project = None
        if is_fab:
            # The FAB template's original center is for the baseline 810 mm body.
            from vehicle_core.workbench import target_center
            model = load_model(self.vehicle(draft))
            draft.goal = tuple(target_center(model, scenes.geometry(None)[4][0]))
            # Keep the surveyed fixture and saved projects stable. New Studio projects
            # get more room to turn and a raster-aware docking gap.
            layout = scenes.new_fab_layout()
            _, width, _, _, faces = scenes.geometry(layout)
            new_project = draft.model_copy(update=dict(layout=layout, start=(width/2000, 1.6, draft.start[2]),
                goal=tuple(target_center(model, faces[0]))))
        return {
            "new_project": new_project,
            "new_fleet": site_fleet_plan(draft) if is_site else None,
            "name": name,
            "draft": draft,
            "original": v.name,
            "physics_defaults": DEFAULTS,
            "usd": str(usd),
            "synthetic": is_fab,
            "site": is_site,
            "map_only": is_site and not usd.is_file(),
            "slice": raw.get('slice'),
            "nav_limits": TUNING_LIMITS, "nav_fields": NAV_FIELDS, "direct_approach": DIRECT_APPROACH, "native_target": NATIVE_TARGET,
            "native_rpp_straight": NATIVE_RPP_STRAIGHT, "native_rpp_turn": NATIVE_RPP_TURN,
            "point_strategies": {k: with_samples(k, point_strategies(m)) for k,m in MODELS.items()},
            "station_strategies": {k: with_samples(k, station_strategies(m), station=True) for k,m in MODELS.items()},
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
        spec = mechanics.selection(draft.model, draft.size, draft.speed, draft.structure, motion=draft.motion)
        if spec.get('design',{}).get('mounted_navigation'):
            course.require(not (draft.mode=='fleet' or draft.vehicle_source=='supplier' or draft.design_physics is not None
                               or draft.entry_mm or (draft.mode=='matrix' and draft.matrix_plan and draft.matrix_plan.sensor_layouts is not None)),
                           '双扫描器闭环仅支持自研单车运动学仿真，不能使用车队、自动切入或传感器布局对照')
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
        gaps = dict(raw.get("clearance_m", dict(static=.01, vehicle=.01)))
        if draft.static_clearance_m is not None:
            gaps["static"] = draft.static_clearance_m
        return inspect(grid,jobs,targets,draft.keepouts,gaps,
                       plan.bays if plan and draft.mode=="fleet" else ())

    def settings(self, draft, out):
        course.require(not draft.missing_start, '起点已删除，请在场景设计重新放置车辆')
        uses_stations = draft.stops and (draft.mode == 'matrix' or draft.route or not draft.single_goal)
        course.require(not draft.missing_goal or uses_stations, '临时终点已删除，请重新放置终点或指定工位')
        path, raw = self.scene(draft.source, draft.layout, out)
        if raw.get('mode') == 'slice':
            course.require(draft.mode == 'single' and not draft.route and not uses_stations and not draft.anchors,
                           'USD 切片仅用于单车二维单点预演，未标定工位、车队或正式运行')
        if draft.static_clearance_m is not None:
            raw.setdefault("clearance_m", {})["static"] = draft.static_clearance_m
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
        raw["nav_tuning"] = draft.navigation_options(resolution=self.map_resolution(draft))
        tuning(raw)
        plan = {}
        if draft.stops and not (draft.mode == "single" and draft.single_goal and not draft.route):
            plan["targets"] = scenes.targets(draft.stops, raw, synthetic, draft.layout)
            if draft.entry_mm is not None and draft.mode != "fleet" and not (draft.mode == "single" and draft.route):
                plan.update(entry_distance_m=draft.entry_mm / 1000, adaptive_entry=True)
        return path, raw, plan

    def simulation_settings(self, draft, out):
        path, raw, plan = self.settings(draft, out)
        if self.sources[draft.source][0] == SITE and draft.mode == 'single':
            stroke = draft.station_entry_mm()
            if stroke:
                plan.update(entry_distance_m=stroke / 1000, adaptive_entry=True)
            intent = draft.simulation_arrival()
            if intent:
                raw.update(intent)
                raw['nav_tuning'] = draft.planar_options(load_model(raw['vehicle']),
                                                         resolution=self.map_resolution(draft))
                tuning(raw)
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

    def map_resolution(self, draft):
        if draft.layout:
            return draft.layout.grid_mm / 1000
        path, raw = self.source(draft.source)
        return float(course.map_yaml(course.map_assets(raw, path.parent)['map_yaml'])['resolution'])

    def navigation_preview(self, draft, *, safety_only=False, explain=False):
        from types import SimpleNamespace
        from vehicle_core.nav_config import nav_parameters
        draft = draft.rehearsal_scope()
        fleet = draft.mode == 'fleet'
        if fleet and draft.fleet_plan and draft.fleet_plan.precision_stop:
            draft = draft.model_copy(update=dict(mode='single', single_goal=True, stops=[], route=None,
                                                 entry_mm=None, precision_stop=True, fleet_plan=None))
        model = load_model(self.vehicle_inputs(draft)[0])
        source = self.source(draft.source)[1]
        settings = {k: source[k] for k in ('clearance_m', 'inflation_m', 'parked') if k in source}
        if draft.static_clearance_m is not None:
            settings.setdefault('clearance_m', {})['static'] = draft.static_clearance_m
        grid = SimpleNamespace(resolution=self.map_resolution(draft))
        settings.update(navigation=dict(planner=draft.planner, controller=draft.controller),
                        nav_tuning=draft.planar_options(model, resolution=grid.resolution), low_rtf=draft.low_rtf)

        def safety_report():
            from vehicle_core.nav_config import safety_configuration
            safety = safety_configuration(model, settings, vehicle_profile(model, settings), resolution=grid.resolution)
            return safety

        if safety_only:
            return safety_report()
        def generate(options):
            return nav_parameters(SimpleNamespace(model=model, settings=options, planning_grid=grid,
                                                   frame=lambda name: 'robot01/'+name))

        params = generate(settings)
        from .nav_review import preview_values
        preview = preview_values(model, params)

        if explain:
            from .nav_review import review
            preview['arrival_defaults'] = draft.arrival_defaults(model, resolution=grid.resolution)
            if draft.hybrid_approach:
                preview['planar_overrides'] = {k: v for k, v in settings['nav_tuning'].items()
                                               if k != 'local_resolution_m' and draft.nav_tuning.get(k) != v}
            elif handoff := draft.precision_handoff(model):
                preview['planar_overrides'] = handoff
            preview['arrival_profile'] = draft.arrival_profile()
            from vehicle_core.nav_config import arrival_limits
            _a_xy, _a_yaw = arrival_limits(preview['arrival_profile'])
            preview['arrival_mm'], preview['arrival_yaw_rad'] = _a_xy * 1000, _a_yaw
            # Compare only when the frozen checker can differ.
            # generated checker values, never present either as live ROS readback.
            formal_options = settings['nav_tuning'] if draft.simulation_arrival() else draft.navigation_options(resolution=grid.resolution)
            if (not fleet and draft.mode == 'single' and not draft.source.startswith('slice-')
                    and formal_options != settings['nav_tuning']):
                try:
                    formal = generate(dict(settings, nav_tuning=formal_options))
                except ValueError as exc:
                    preview['formal_goal_error'] = str(exc)
                else:
                    goal = formal['controller_server']['ros__parameters']['goal_checker']
                    if goal != preview['goal']:
                        preview['formal_goal'] = goal
            if fleet and model.name == 'differential':
                # The forward-only controller cannot reverse after overshoot.
                # Offer a feasible straight-line slope in the preset preview.
                # Never change a stored or explicitly supplied runtime value.
                from math import ceil
                from vehicle_core.nav_config import graceful_controller
                speed = graceful_controller(model)['v_linear_max']
                radius = ceil(100 * speed**2 / model.linear_accel) / 100
                preview['fleet_graceful_slowdown_m'] = radius
            if not fleet and not draft.hybrid_approach and draft.mode == 'single' and not draft.route and (draft.single_goal or not draft.stops):
                from .point_goals import point_candidate
                preview['point_candidate'] = point_candidate(
                    model, draft.planner, draft.controller, bool(draft.precision_stop), draft.nav_tuning,
                    resolution=grid.resolution, link_grid_goal=draft.link_grid_goal)
            preview['review'] = review(draft, model, preview)
            safety = safety_report()
            from .nav_inventory import inventory
            preview['inventory'] = inventory(draft, model, settings, params, preview, safety)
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
            if path == SITE and not (path.parent/raw["usd"]).is_file():
                issues.append("可使用二维预演。正式仿真还需 assets/pm_demo_ze_v6_mrp.usd")
            else:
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
                for case in scenes.station_cases(path, raw, specs, plan, planar=True, reset_free=draft.mode == 'single'):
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
                from .usd_slice import point_case
                case = point_case(path, raw)
        if draft.arrival_profile() and draft.single_goal:
            case.settings['nav_tuning'] = draft.planar_options(case.model, resolution=case.planning_grid.resolution)
        from vehicle_core.sensor_coverage import coverage
        from vehicle_core.nav_config import nav_parameters, safety_configuration
        safety = safety_configuration(case.model,case.settings,vehicle_profile(case.model,case.settings))
        path_controller = nav_parameters(case)['controller_server']['ros__parameters']['FollowPath']
        # NMPC reads terminal_speed throughout the run. vx_max belongs to its MPPI fallback.
        if path_controller['plugin'] == 'mrp_terminal::NmpcController':
            speed = path_controller['terminal_speed']
        else:
            speed = next((path_controller[k] for k in
                          ('v_linear_max', 'desired_linear_vel', 'vx_max', 'max_vel_x') if k in path_controller), None)
            if speed is None:
                raise ValueError(f"无法核对控制器前进速度 · {path_controller['plugin']}")
        v = case.model
        sensors = coverage(v)
        return dict(
            **dimensions(v),
            controller_speed=speed,
            sensor_coverage={k:sensors[k] for k in ("roof_blocked_deg","directions")},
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
        course.require(not draft.source.startswith('slice-'),
                       'USD 切片仅供二维试路，正式运行需现场标定与物理覆盖核验')
        course.require(draft.mode == "single", "当前项目不是单车任务，请在试验与选型中按任务类型准备")
        target = launcher.destination(self.runs)
        assets = self.runs / ".studio-scenes" / target.name
        path, raw, plan = self.simulation_settings(draft, assets)
        if draft.route and draft.mode == "single":
            from .routes import single
            case, _ = single(path, raw, draft, plan, target)
            plan = {}
        elif plan:
            approach = {k: v for k, v in plan.items() if k != "targets"}
            # Check every target before writing a batch. Move only resolved references into the new recipe.
            resolved = None
            for station_case in scenes.station_cases(path, raw, plan["targets"], approach):
                resolved = station_case.assets
            course.require(resolved is not None, "工位列表为空，无法准备批次")
            for key, file in resolved.items():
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
