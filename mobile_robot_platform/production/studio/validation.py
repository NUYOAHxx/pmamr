"""Site acceptance checks. Keep historical synthetic rounds on their own map."""
from pathlib import Path

from vehicle_core import course, launcher
from .advanced import Fleet, Matrix
from .projects import Draft, FAB, SITE
from .routes import single


def validation_map(store):
    # Explicit fixture stores can put the historical scene first.
    return next(p for p, _ in store.sources.values() if p in (SITE, FAB))


def prepare(store, scenario, *, scene=None):
    scene = scene or validation_map(store)
    site = scene == SITE
    source = next(key for key, (path, _) in store.sources.items() if path == scene)
    if site:
        path, raw = store.source(source)
        course.require((path.parent / raw['usd']).is_file(), '正式验收需要现场 USD，请先安装 assets/pm_demo_ze_v6_mrp.usd')
    template = store.template(source)["draft"].model_dump()
    template.update(name="fab_map_true · 标准验证" if site else "FAB · 标准验证",
                    single_goal=False, speed=.8, planner="navfn", controller="dwb")
    if scenario in ("chassis", "physical", "docking"):
        if scenario=="physical":
            from vehicle_core.physics import DEFAULTS
            template.update(design_physics=DEFAULTS)
        docking = scenario == "docking"
        stop = (dict(id="P01", goal_center_map=list(template["goal"]), gap_mm=120) if site
                else dict(id="P01A", face="P01A", gap_mm=120))
        template.update(stops=[stop],
                        station_repeats=3 if docking else 1, entry_mm=200 if docking else None)
        variants = [dict(template, model=m) for m in
                    ("differential", "mecanum", "orthogonal_omni", "dual_steer")]
        result = Matrix(drafts=variants, screen=False).prepare(store)
        course.require(not result["rejected"] and result["total"] == 4*template["station_repeats"],
                       f'部分底盘无法通过预检，请查看记录 {result["id"]} · {result["rejected"][:1]}')
        return result["id"]

    y = 6.5 if site else 1.6
    stops = [dict(id=k, goal_center_map=[x, y, 0], gap_mm=120)
             for k, x in zip("ABCD", [5, 7, 11, 13], strict=True)]
    template.update(stops=stops, start=[3, y, 0])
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
    jobs = [[3, y, 0, 5, y, 0, 2], [9, y, 0, 5 if shared else 11, y, 0, 1]]
    plan = dict(jobs=jobs, zones=[], auto=False, profiles=profiles, dispatch="async",
                routes=[dict(ids=["A", "B"], cycles=2), dict(ids=["A", "C"] if shared else ["C", "D"])])
    if scenario=="traffic":
        # Opposing tasks in the main aisle, with off-axis pullouts and disjoint final poses.
        jobs[0][3:6]=[10,y,0]
        jobs[1][3:6]=[2,y,0]
        plan.update(routes=[None,None],zones=[dict(kind='lane_x',bounds=[4,y-.45,8,y+.45])],
                    bays=[[5.5,4.,0],[5.5,8.,0]] if site else [[4,.65,0],[8,.65,0]])
    draft = Draft(**dict(template, mode="fleet", fleet_plan=plan))
    fleet = Fleet(draft=draft, zones=plan["zones"], jobs=[dict(start=j[:3], goal=j[3:6], priority=j[6]) for j in jobs])
    return Path(fleet.prepare(store)).name
