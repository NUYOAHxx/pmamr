from typing import Literal
from pathlib import Path
from tempfile import TemporaryDirectory
from pydantic import BaseModel, ConfigDict, Field
from vehicle_core import course, fleet, launcher
from .projects import Draft
from vehicle_core.nav_config import navigation_selection, tuning
from vehicle_core.model import load_model


class Job(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)
    start: tuple[float, float, float]
    goal: tuple[float, float, float]
    priority: int = 1


class Zone(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)
    kind: Literal["junction", "lane_x", "lane_y"]
    bounds: tuple[float, float, float, float]


class Fleet(BaseModel):
    draft: Draft
    jobs: list[Job] = Field(min_length=2, max_length=9)
    zones: list[Zone] = Field(default_factory=list, max_length=32)
    auto: bool = False

    def check(self, store):
        with TemporaryDirectory(dir="/tmp") as tmp:
            target = Path(tmp).resolve() / "preview"
            self.prepare(store, target)
            if (target / "mission.json").exists():
                from vehicle_core.mission import verify_leg
                state = course.read_json(target / "mission.json")
                verify_leg(target, state)
                return [dict(robot=name, model=r["vehicle"]["model"], **r["navigation"], wait_for=[],
                             visits=sum(t["eligible"] == [name] for t in state["tasks"]))
                        for name, r in state["robots"].items()]
            cases = fleet.load_fleet(target)
            return [{"robot": name, "model": c.model.name, **c.settings["navigation"],
                     "visits": len(c.settings["fleet"].get("patrol", [])),
                     "wait_for": [] if "patrol" in c.settings["fleet"] else c.settings["fleet"]["conflicts"]} for name, c in cases.items()]

    @classmethod
    def from_project(cls, store, project, revision):
        draft = store.saved_draft(project, revision)
        plan = draft.fleet_plan
        course.require(draft.mode == "fleet" and plan and len(plan.jobs) >= 2,
                       "请在场景设计中布置至少两台车，再准备车队试验。")
        jobs = [Job(start=r[:3], goal=r[3:6], priority=r[6]) for r in plan.jobs]
        return cls(draft=draft, jobs=jobs, zones=plan.zones, auto=plan.auto).prepare(
            store, project=project, revision=revision)

    def prepare(self, store, target=None, *, project=None, revision=None):
        target = target or launcher.destination(store.runs)
        folder = target.parent / ".studio-scenes" / target.name
        plan = self.draft.fleet_plan
        profiles = plan.profiles if plan else None
        routes = plan.routes if plan else None
        if plan is not None:
            course.require(plan.auto == self.auto and [Zone.model_validate(z) for z in plan.zones] == self.zones,
                           "交通区或自动通道设置与场景不同步，请刷新后重试")
            course.require(len(plan.jobs) == len(self.jobs), "车辆数量与任务数不一致")
            for i in range(len(plan.jobs)):
                course.require(i not in plan.missing_starts, f'车 {i+1} 缺少起点，请重新放置')
                course.require(i not in plan.missing_goals or (routes and routes[i]), f'车 {i+1} 缺少终点，请重新放置或指定工位')
            for saved, job in zip(plan.jobs, self.jobs, strict=True):
                course.require(saved == (*job.start, *job.goal, job.priority), "任务与车辆配置不同步，请刷新后重试")
        def member(i, job):
            update = profiles[i].model_dump() if profiles is not None else {}
            return Draft.model_validate({**self.draft.model_dump(), **update,
                                         "missing_start":False, "missing_goal":False, "start": job.start, "goal": job.goal, "fleet_plan": None, "route": None, "mode": "fleet",
                                         "stops": self.draft.stops if routes and any(routes) else []})

        rows = []
        for i, job in enumerate(self.jobs):
            try:
                draft = member(i, job)
                vehicle = store.vehicle(draft)
                tuning({"nav_tuning": draft.nav_tuning})
                nav = navigation_selection({"navigation": {"planner": draft.planner,
                                            "controller": draft.controller}}, load_model(vehicle))
                rows.append((draft, vehicle, nav))
            except (ValueError, OSError) as exc:
                raise ValueError(f"车辆 {i+1}：{exc}") from exc
        path, raw, stations = store.settings(rows[0][0], folder)
        precision = bool(plan and plan.precision_stop and store.sources[self.draft.source][0] == course.SITE)
        if precision:
            raw['precision_stop'] = True
        from vehicle_core.routes import prepare_jobs
        jobs = []
        for i,(job,(draft,vehicle,nav)) in enumerate(zip(self.jobs,rows,strict=True)):
            route = routes[i] if routes else None
            jobs.append(dict(job.model_dump(),vehicle=vehicle,navigation=nav,nav_tuning=draft.fleet_options(
                             load_model(vehicle), store.map_resolution(draft), precision),
                             route=route.model_dump(mode="json") if route else None))
        robots = prepare_jobs(path,raw,stations,jobs,target,folder=folder,auto=self.auto,
                              zones={f"Z{i}":z.model_dump(mode="json") for i,z in enumerate(self.zones)},
                              bays=plan.bays if plan else (), independent=bool(plan and plan.dispatch=="async"),supply=bool(plan and plan.supply),
                              standby=plan.standby if plan and plan.supply else None)
        meta = self.model_dump(mode="json")
        if "patrol" in robots[0]:
            meta["patrols"] = {r["robot"]: [dict(target=v["comparison"]["target"]["id"],
                               cycle=v["comparison"]["repeat"]) for v in r["patrol"]] for r in robots}
        meta["members"] = {robot["robot"]: dict(model=robot["vehicle"]["model"], **robot["navigation"])
                           for robot in robots}
        if project is not None:
            meta.update(project=project, revision=revision)
        course.write_json(target / "studio.json", meta)
        if project is not None:
            return dict(id=target.name, path=str(target), usd=str((path.parent / raw["usd"]).resolve()), status="prepared")
        return str(target)


class Matrix(BaseModel):
    drafts: list[Draft] = Field(min_length=1, max_length=96)
    screen: bool = True

    def sensor_labels(self):
        from vehicle_core.experiments import SENSOR_FLAGS, comparison_grid

        first = self.drafts[0]
        plan = first.matrix_plan
        if not plan or plan.sensor_layouts is None:
            return {}
        grid = comparison_grid(first.model, first.size, first.planner, first.controller, plan.model_dump())
        labels = {}
        seen = set()
        reference = None
        loaded_mass = None
        for i, draft in enumerate(self.drafts):
            course.require(draft.vehicle_source == 'design' and not draft.vendor, '传感器布局对比仅支持自研底盘')
            values = dict(draft.structure.values if draft.structure else {})
            flags = {k: values.pop(k, False) for k in SENSOR_FLAGS}
            loaded = values.get('loaded', False)
            if plan.loads:
                values.pop('loaded', None)
            label = next((row['sensor_label'] for row in grid['rows'] if row['sensor_values'] == flags
                          and (not plan.loads or row['loaded'] == loaded)), None)
            course.require(label, '传感器布局不在所选方案中')
            course.require((label, loaded) not in seen, '传感器布局与载荷组合重复')
            seen.add((label, loaded))
            fixed = draft.model_dump(exclude={'structure'})
            if plan.loads and fixed['design_physics'] is not None:
                cargo = fixed['design_physics'].pop('cargo_kg', 0)
                course.require(loaded or cargo == 0, '空载货物质量必须为零')
                if loaded:
                    course.require(loaded_mass in (None, cargo), '带载方案须使用相同的货物质量')
                    loaded_mass = cargo
            if reference is None:
                reference = (fixed, values)
            course.require((fixed, values) == reference, '传感器布局对比只能改变布局和所选载荷')
            labels[f'V{i+1:03}'] = label + (' · 带载' if loaded else ' · 空载')
        return labels

    def prepare(self, store):
        from vehicle_core import batch

        first = self.drafts[0]
        sensor_labels = self.sensor_labels()
        shared = {"design_physics","vehicle_source", "robot_plan", "motion","model", "size", "structure", "vendor", "speed", "planner", "controller", "nav_tuning"}
        common = first.model_dump(exclude=shared)
        variants = []
        for i, d in enumerate(self.drafts):
            course.require(d.model_dump(exclude=shared) == common, "对比试验必须共用场景与任务")
            tuning({'nav_tuning': d.nav_tuning})
            variants.append(dict(id=f"V{i+1:03}", vehicle=store.vehicle(d), nav_tuning=d.nav_tuning,
                                 navigation=dict(planner=d.planner, controller=d.controller)))
        if first.matrix_plan and first.matrix_plan.sweep:
            from vehicle_core.experiments import comparison_grid
            keys = [axis.key for axis in (first.matrix_plan.sweep, first.matrix_plan.secondary) if axis]
            base = first.model_dump(exclude={'nav_tuning'})
            grid = comparison_grid(first.model, first.size, first.planner, first.controller,
                                   first.matrix_plan.model_dump(), tuning_values=first.nav_tuning, slow=first.low_rtf)
            permitted = [row['nav_tuning'] for row in grid['rows']]
            seen = set()
            for d in self.drafts:
                course.require(d.model_dump(exclude={'nav_tuning'}) == base and d.nav_tuning in permitted,
                               '只能修改已选择的扫描项')
                value = tuple(d.nav_tuning[key] for key in keys)
                course.require(value not in seen, '扫描参数组合重复')
                seen.add(value)
                if 'rpp_speed_mps' in keys:
                    value = d.nav_tuning['rpp_speed_mps']
                    actual = store.navigation_preview(d)['controllers']['FollowPath']['desired_linear_vel']
                    course.require(actual == value, f'巡航上限 {value:g} 超过车辆可用上限 {actual:g} m/s，请降低扫描值')
        root = launcher.destination(store.runs)
        folder = store.runs / ".studio-scenes" / root.name
        path, raw, plan = store.settings(first, folder)
        if first.layout is not None:
            course.write_json(path, raw)
        folder.mkdir(parents=True, exist_ok=True)
        plan.setdefault("targets", [dict(id="goal", goal_center_map=list(first.goal))])
        plan.update(course=str(path.resolve()), variants=variants,
                    repeats=1 if self.screen or not first.stops else first.station_repeats)
        if first.layout is None:
            # Preserve relative asset resolution by resolving through a checked case.
            if first.stops:
                from .scenes import station_cases
                case = next(iter(station_cases(path, raw, plan["targets"],
                                  {k: v for k, v in plan.items() if k in ("adaptive_entry", "entry_distance_m")})))
            else:
                case = course.load_case(path, raw)
            for key, file in case.assets.items():
                if key != "carter_usd":
                    raw[key] = str(file)
            for item in variants:
                if "official_asset" in item["vehicle"]:
                    asset = item["vehicle"]["official_asset"]
                    asset["usd"] = str((path.parent / asset["usd"]).resolve())
            plan["course"] = "course.json"
            course.write_json(folder / "course.json", raw)
        config = folder / "matrix.json"
        course.write_json(config, plan)
        rows = batch.prepare_batch(config, root, screen=self.screen)
        metadata = self.model_dump(mode='json')
        if sensor_labels:
            metadata['sensor_layout_labels'] = sensor_labels
            from vehicle_core.sensor_coverage import coverage as estimate
            from vehicle_core.model import load_model as mounted_model
            study = []
            for item in variants:
                model = mounted_model(item['vehicle'])
                audit = estimate(model)
                study.append(dict(variant=item['id'], label=sensor_labels[item['id']],
                    height_mm=round(model.envelope_height*1000,2),
                    roof_blocked_deg=audit['roof_blocked_deg'] if model.design.roof_lidar else None,
                    directions=audit['directions']))
            course.write_json(root/'sensor_layouts.json',study)
        course.write_json(root / "studio.json", metadata)
        from vehicle_core.experiments import coverage
        return dict(id=root.name, total=len(rows), coverage=coverage(rows), eligible=[r["variant"] for r in rows if not r.get("rejected")],
                    rejected=[dict(variant=r["variant"], target=r["target"], reason=r["rejected"])
                              for r in rows if r.get("rejected")])
