"""Editable FAB geometry, rigid XY registration and measured machine-face targets."""

from copy import deepcopy
from dataclasses import asdict, replace
from itertools import combinations
from math import atan2, cos, hypot, radians, sin
from pathlib import Path
from typing import Literal

from pydantic import BaseModel, ConfigDict, Field

from vehicle_core import fab
from vehicle_core.batch import entries
from vehicle_core.course import load_case, prim_path, read_json, require
from vehicle_core.model import Pose, load_model
from vehicle_core.traffic import overlap
from vehicle_core.workbench import target_center


class Form(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False, str_strip_whitespace=True)


class Block(Form):
    x: float
    y: float
    w: float = Field(ge=100, le=4500)
    h: float = Field(ge=100, le=4500)
    yaw: float = Field(ge=-180, le=180)


class Layout(Form):
    grid_mm: Literal[10, 25] = 10
    front_gap_mm: int | None = Field(default=None, ge=1, le=100000)
    opening_deg: float = Field(ge=35, le=80)
    aisle_mm: int = Field(ge=2000, le=6000)
    machine_spacing_mm: int = Field(ge=600, le=6000)
    offsets: list[tuple[float, float, float]] = Field(min_length=3, max_length=3)
    blocks: list[Block] = Field(default_factory=list, max_length=24)


class Pair(Form):
    prim: str
    world: tuple[float, float]
    map_xy: tuple[float, float]


class Interface(Form):
    source: str = Field(min_length=1, max_length=160)
    offset_x_mm: float = Field(ge=-100000, le=100000)
    offset_y_mm: float = Field(ge=-100000, le=100000)
    normal_mm: float = Field(gt=0, le=100000)
    tangent_mm: float = Field(gt=0, le=100000)
    yaw_deg: float = Field(gt=0, le=180)
    gap_error_mm: float = Field(gt=0, le=100000)


class Stop(Form):
    interface: Interface | None = None
    id: str = Field(max_length=48)
    gap_mm: float = Field(gt=0, le=100000)
    goal_center_map: tuple[float, float, float] | None = None
    face: str | None = None
    station_map: tuple[float, float, float] | None = None
    machine_root: str | None = None
    side: Literal["front", "rear", "left", "right"] = "front"


def registration(pairs):
    """Least squares map_from_world with rotation and translation only (no mirror or scaling)."""
    n = len(pairs)
    require(
        3 <= n <= 64 and len({prim_path(p.prim) for p in pairs}) == n, "请提供至少三个不同 Prim 的配准点"
    )

    def centered(points):
        require(
            any(
                abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) > 0.01
                for a, b, c in combinations(points, 3)
            ),
            "锚点共线或分布过窄，请扩大测量范围",
        )
        x, y = [sum(col) / n for col in zip(*points, strict=True)]
        return (x, y), [(u - x, v - y) for u, v in points]

    (wx, wy), world = centered([p.world for p in pairs])
    (mx, my), mapped = centered([p.map_xy for p in pairs])
    cross = sum(x * v - y * u for (x, y), (u, v) in zip(world, mapped, strict=True))
    dot = sum(x * u + y * v for (x, y), (u, v) in zip(world, mapped, strict=True))
    yaw = atan2(cross, dot)
    c, s = cos(yaw), sin(yaw)
    transform = [mx - wx * c + wy * s, my - wx * s - wy * c, yaw]
    errors = [
        1000 * hypot(x * c - y * s - u, x * s + y * c - v) for (x, y), (u, v) in zip(world, mapped, strict=True)
    ]
    return {"transform": transform, "errors": errors, "ok": max(errors) <= 2}


def apply_registration(raw, pairs):
    result = registration(pairs)
    require(result["ok"], "最大配准残差超过 2 mm，请复核锚点")
    require(
        {p.prim for p in pairs} == {a["prim"] for a in raw["registration_anchors"]},
        "必须保留原场景的全部配准锚点",
    )
    raw["map_from_world"] = result["transform"]
    raw["registration_anchors"] = [{"prim": p.prim, "map_xy": list(p.map_xy)} for p in pairs]


def new_fab_layout():
    """Shared by new projects and paired point trials. Existing projects keep their layout."""
    return Layout(grid_mm=25, opening_deg=65, front_gap_mm=150, aisle_mm=3200,
                  machine_spacing_mm=1200, offsets=[(0., 0., 0.)] * 3)


def geometry(layout=None):
    cfg = read_json(Path(__file__).resolve().parents[1] / "scenes/FAB/layout.json")
    if layout:
        cfg.update(layout.model_dump(exclude={"offsets", "blocks"}, exclude_none=True))
    w, h, boxes, faces = fab.layout(cfg)
    if not layout:
        return cfg, w, h, boxes, faces
    for i, (dx, dy, angle) in enumerate(layout.offsets):
        group = f"NXP{i + 1:02d}"
        palm = next(b for b in boxes if b.group == group and b.name == "Palm")
        require(abs(angle) <= 180, "机台转角必须在 ±180° 以内")
        delta = Pose((palm.x + dx) / 1000, (palm.y + dy) / 1000, radians(angle)).compose(
            Pose(-palm.x / 1000, -palm.y / 1000, 0)
        )
        for j, b in enumerate(boxes):
            if b.group == group:
                at = delta.compose(Pose(b.x / 1000, b.y / 1000, 0))
                boxes[j] = replace(b, x=at.x * 1000, y=at.y * 1000, yaw=b.yaw + angle)
        for face in faces:
            if face["machine_root"].split("/")[2] == group:
                at = delta.compose(Pose(*face["station_map"]))
                face["station_map"] = [at.x, at.y, at.yaw]
    for i, b in enumerate(layout.blocks):
        boxes.append(fab.Solid(f"Block{i + 1:02d}", "Body", **b.model_dump()))
    occupied = []
    for b in boxes:
        if b.group == "Walls":
            continue
        a = radians(b.yaw) if not b.round_tip else 0
        rx = (abs(cos(a)) * b.w + abs(sin(a)) * b.h) / 2
        ry = (abs(sin(a)) * b.w + abs(cos(a)) * b.h) / 2
        require(
            100 + rx < b.x < w - 100 - rx and 100 + ry < b.y < h - 100 - ry,
            f"{b.group} 超出厂房或接触边墙",
        )
        bound = (Pose(b.x, b.y, a), b.w / 2, b.h / 2)
        for group, other in occupied:
            require(group == b.group or not overlap(bound, other), f"{group} 与 {b.group} 的包围框相交")
        require(not overlap(bound, (Pose(300, 500, 0), 210, 15)), "遮挡了西墙测距探针")
        occupied.append((b.group, bound))
    return cfg, w, h, boxes, faces


def scene_info(synthetic, raw, layout):
    if synthetic:
        cfg, w, h, boxes, faces = geometry(layout)
        return {
            "solids": [asdict(b) for b in boxes],
            "faces": faces,
            "defaults": {
                **{k: cfg[k] for k in ("opening_deg", "aisle_mm", "machine_spacing_mm")},
                "offsets": [[0, 0, 0] for _ in range(3)],
                "blocks": [],
            },
            "anchors": [
                {"prim": "/FAB/" + k, "map_xy": [x, y]}
                for k, x, y in [("A", 0.5, 0.5), ("B", w / 1000 - 0.5, 0.5), ("C", 0.5, h / 1000 - 0.5)]
            ],
            "roots": sorted({f["machine_root"] for f in faces}),
        }
    return {
        "solids": [],
        "faces": [],
        "anchors": raw["registration_anchors"],
        "roots": raw["coverage"].get("machine_roots", []),
        "defaults": None,
    }


def targets(stops, raw, synthetic, layout):
    faces = {t["id"]: t for t in geometry(layout)[4]} if synthetic else {}
    result = []
    for stop in stops:
        if stop.goal_center_map is not None:
            require(not (stop.face or stop.station_map or stop.machine_root or stop.interface), "自由停车点不能同时绑定机台")
            item = {"id": stop.id, "goal_center_map": list(stop.goal_center_map)}
        elif synthetic:
            require(stop.face in faces and stop.side == "front", "请绑定 FAB 的有效机台面")
            item = {**faces[stop.face], "id": stop.id, "gap_mm": stop.gap_mm}
        else:
            require(
                stop.face is None
                and stop.station_map is not None
                and stop.machine_root in raw["coverage"].get("machine_roots", []),
                "请选择已审核的机台并填写停靠面坐标",
            )
            item = stop.model_dump(mode="json", exclude={"face", "goal_center_map", "interface"})
        if stop.interface:
            item["interface"] = stop.interface.model_dump()
        result.append(item)
    return entries(result, stations=True)


def station_cases(path, raw, specs, approach, *, planar=False, reset_free=False):
    require(not reset_free or planar, '逐站复位的自由点切入只用于二维预演')
    model = load_model(raw["vehicle"])
    grids = {}
    for spec in specs:
        settings = deepcopy(raw)
        try:
            clearance = raw.get("clearance_m", {}).get("static", 0.01)
            limit = raw.get("measurement_range_m", 3.0)
            require(
                "goal_center_map" in spec or clearance < spec["gap_mm"] / 1000 <= limit,
                f"机台净距须大于静态净距 {clearance * 1000:g} mm，且不超过测量范围 {limit * 1000:g} mm",
            )
            settings["goal_center_map"] = target_center(model, spec)
            comparison = {"target": spec, "variant": "studio", "repeat": 1}
            if reset_free and 'goal_center_map' in spec and approach.get('adaptive_entry'):
                # Nothing departs from a reset goal. A machine's mandatory
                # 90-degree exit would reject safe insertions in narrow bays.
                from vehicle_core.course import FINE_CAPTURE_M
                from vehicle_core.slot import search_free
                from vehicle_core.traffic import parked_vehicles
                settings["comparison"] = comparison
                case = load_case(path, settings, grids=grids, planar=True)
                mm = round(approach['entry_distance_m'] * 1000)
                require(80 <= mm <= 600 and mm % 10 == 0 and mm/1000 == approach['entry_distance_m'],
                        '自由点切入距离须在 80–600 mm 内，以 10 mm 为步长')
                parked = [m.envelope_pose(base) for m, base in parked_vehicles(settings).values()]
                entry = search_free(case.planning_grid, model, case.goal, mm, clearance, case.start,
                                    FINE_CAPTURE_M, automatic=False, depart=False, parked=parked,
                                    gap=settings['clearance_m']['vehicle'])
                case.settings['comparison'].update(approach, entry_plan=entry)
                yield case
                continue
            settings["comparison"] = {**comparison, **approach}
            yield load_case(path, settings, grids=grids, planar=planar)
        except ValueError as exc:
            raise ValueError(f"{spec['id']}：{exc}") from exc
