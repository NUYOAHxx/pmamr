"""Reproducible FAB checks. Prepare normal runs without changing the active project."""
from pathlib import Path

from vehicle_core import course, launcher
from .advanced import Fleet, Matrix
from .projects import Draft, FAB
from .routes import single


def prepare(store, scenario):
    source = next(key for key, (path, _) in store.sources.items() if path == FAB)
    template = store.template(source)["draft"].model_dump()
    template.update(name="FAB · 标准验证", speed=.8, planner="navfn", controller="dwb")
    if scenario in ("chassis", "physical", "docking"):
        if scenario=="physical":
            from vehicle_core.physics import DEFAULTS
            template.update(design_physics=DEFAULTS)
        docking = scenario == "docking"
        template.update(stops=[dict(id="P01A", face="P01A", gap_mm=120)],
                        station_repeats=3 if docking else 1, entry_mm=200 if docking else None)
        variants = [dict(template, model=m) for m in
                    ("differential", "mecanum", "orthogonal_omni", "dual_steer")]
        result = Matrix(drafts=variants, screen=False).prepare(store)
        course.require(not result["rejected"] and result["total"] == 4*template["station_repeats"],
                       f'部分底盘无法通过预检，请查看记录 {result["id"]} · {result["rejected"][:1]}')
        return result["id"]

    stops = [dict(id=k, goal_center_map=[x, 1.6, 0], gap_mm=120)
             for k, x in zip("ABCD", [5, 7, 11, 13], strict=True)]
    template.update(stops=stops, start=[3, 1.6, 0])
    if scenario == "patrol":
        draft = Draft(**dict(template, model="dual_steer",
                             route=dict(ids=["A", "B"], cycles=2, return_home=True)))
        root = launcher.destination(store.runs)
        path, raw, plan = store.settings(draft, store.runs / ".studio-scenes" / root.name)
        single(path, raw, draft, plan, root)
        course.write_json(root / "studio.json", dict(draft=draft.model_dump()))
        return root.name

    course.require(scenario in ("async", "shared", "traffic"), "未知验证方案")
    profiles = [dict(model=m, size=template["size"], speed=.8, planner=p, controller=c)
                for m, p, c in [("differential", "navfn", "rpp"), ("mecanum", "smac", "mppi")]]
    shared = scenario == "shared"
    jobs = [[3, 1.6, 0, 5, 1.6, 0, 2], [9, 1.6, 0, 5 if shared else 11, 1.6, 0, 1]]
    plan = dict(jobs=jobs, zones=[], auto=False, profiles=profiles, dispatch="async",
                routes=[dict(ids=["A", "B"], cycles=2), dict(ids=["A", "C"] if shared else ["C", "D"])])
    if scenario=="traffic":
        # Opposing tasks in the main aisle, with off-axis pullouts and disjoint final poses.
        jobs[0][3:6]=[10,1.6,0]
        jobs[1][3:6]=[2,1.6,0]
        plan.update(routes=[None,None],zones=[dict(kind='lane_x',bounds=[4,1.15,8,2.05])],
                    bays=[[4,.65,0],[8,.65,0]])
    draft = Draft(**dict(template, mode="fleet", fleet_plan=plan))
    fleet = Fleet(draft=draft, zones=plan["zones"], jobs=[dict(start=j[:3], goal=j[3:6], priority=j[6]) for j in jobs])
    return Path(fleet.prepare(store)).name
