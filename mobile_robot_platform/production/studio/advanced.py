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
            for saved, job in zip(plan.jobs, self.jobs):
                course.require(saved == (*job.start, *job.goal, job.priority), "任务与车辆配置不同步，请刷新后重试")
        def member(i, job):
            update = profiles[i].model_dump() if profiles is not None else {}
            return Draft.model_validate({**self.draft.model_dump(), **update,
                                         "start": job.start, "goal": job.goal, "fleet_plan": None, "route": None, "mode": "fleet",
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
        from vehicle_core.routes import prepare_jobs
        jobs = []
        for i,(job,(draft,vehicle,nav)) in enumerate(zip(self.jobs,rows,strict=True)):
            route = routes[i] if routes else None
            jobs.append(dict(job.model_dump(),vehicle=vehicle,navigation=nav,nav_tuning=draft.nav_tuning,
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

    def prepare(self, store):
        from vehicle_core import batch

        first = self.drafts[0]
        shared = {"design_physics","vehicle_source", "robot_plan", "motion","model", "size", "structure", "vendor", "speed", "planner", "controller"}
        common = first.model_dump(exclude=shared)
        variants = []
        for i, d in enumerate(self.drafts):
            course.require(d.model_dump(exclude=shared) == common, "对比试验必须共用场景与任务")
            variants.append(dict(id=f"V{i+1:03}", vehicle=store.vehicle(d),
                                 navigation=dict(planner=d.planner, controller=d.controller)))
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
        course.write_json(root / "studio.json", self.model_dump(mode="json"))
        from vehicle_core.experiments import coverage
        return dict(id=root.name, total=len(rows), coverage=coverage(rows), eligible=[r["variant"] for r in rows if not r.get("rejected")],
                    rejected=[dict(variant=r["variant"], target=r["target"], reason=r["rejected"])
                              for r in rows if r.get("rejected")])
