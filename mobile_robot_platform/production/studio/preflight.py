"""Check frozen inputs in a web worker, outside the Kit update thread."""
from pathlib import Path

from vehicle_core.course import digest, read_json, require, verify_run
from vehicle_core.model import load_model
from vehicle_core.nav_config import (
    ARRIVAL, CONTROLLER_PACKAGES, PLANNER_PACKAGES, navigation_selection, travel_policy, tuning,
)
from vehicle_core.physics import physical as physical_mode

USED = (
    "bench.started", "physx.jsonl", "bench_result.json", "isaac.started", "kit.lock",
    "runner.lock", "ros.request", "complete.json", "halt.json", "evaluation.json",
    "isaac_result.json", "ros_trial.started", "ros_trial.json", "evaluated.json", "raw_gt.jsonl",
)


def fresh(folder):
    for marker in USED:
        path = folder / marker
        require(not path.exists() and not path.is_symlink(),
                f"试验已使用，请新建试验（{folder.name}/{marker}）")


def _navigation_packages(settings, model):
    """Mirror FollowPath selection without regenerating a historical parameter file."""
    choice = navigation_selection(settings, model)
    controller = choice["controller"]
    require(controller in CONTROLLER_PACKAGES, "正式试验不支持 Graceful，请切换控制器")
    packages = {PLANNER_PACKAGES[choice["planner"]], CONTROLLER_PACKAGES[controller]}
    # NmpcController always loads MPPI for cruise, even without a terminal override.
    if controller == "nmpc":
        packages.add(CONTROLLER_PACKAGES["mppi"])
    terminal = tuning(settings).get("terminal_range_m", ARRIVAL["terminal_range_m"][2])
    # The terminal wrapper and both axis critics are exported by the same package.
    if terminal or travel_policy(model, settings) == "axis":
        packages.add("mrp_terminal")
    return packages


def inspect_run(parent, name, *, attached=False):
    from .bridge import run_folder
    from vehicle_core.batch import roster
    from vehicle_core.fleet import members

    root = run_folder(parent, name, advanced=True)
    def check_state(folder):
        if not attached:
            fresh(folder)
            return
        # A mounted RUN owns its locks, but a stop or result must still veto Play.
        for marker in ("halt.json", "complete.json", "evaluation.json", "bench_result.json",
                       "isaac_result.json", "ros_trial.json", "evaluated.json"):
            path = folder / marker
            require(not path.exists() and not path.is_symlink(),
                    f"{folder.name} 已中止或产生结果，不能启动，请核对运行记录")

    check_state(root)
    if (root / "dynamics.json").is_file():
        data = read_json(root/"dynamics.json")
        if "supplier" in data:
            return dict(count=1,profiles=[],packages=[],scope="原车文件 · "+Path(data["supplier"]["robot"]).name)
        return dict(count=1, profiles=[], packages=[], scope="动力学来源")
    packages = {}
    profiles = {}
    scope = "试验输入"

    def navigation(robot, settings, model):
        required = _navigation_packages(settings, model)
        required.update(("mrp_bringup", "nav2_bringup", "nav2_collision_monitor"))
        for package in required:
            packages.setdefault(package, set()).add(robot)

    if (root / "mission.json").is_file():
        mission = read_json(root / "mission.json")
        # Later rounds inherit whole navigation/nav_tuning objects from the course.
        common = {}
        if any("navigation" not in row or "nav_tuning" not in row for row in mission["robots"].values()):
            source = Path(mission["course"])
            require(source.is_absolute() and not source.is_symlink() and source.is_file()
                    and mission["assets"].get(str(source)) == digest(source), "巡回任务公共配置缺失或已改变")
            common = read_json(source)
        for robot, row in mission["robots"].items():
            navigation(robot, {**common, **row}, load_model(row["vehicle"]))
        root = root / "leg0001"  # first_case already validated the leg and its roster
        check_state(root)
        scope = "首轮输入及全队导航依赖"
    if (root / "batch.json").is_file():
        folders = [root / r["run"] for r in roster(root) if "rejected" not in r]
        require(folders, "没有通过预筛的试验")
        scope = "可执行批次成员"
    elif (root / "fleet.json").is_file():
        folders = [root / n for n in members(root)]
        scope = "车队成员"
    else:
        folders = [root]
    # Limit raster reuse to this request. Each member's frozen hashes are still verified.
    grids = {}
    for folder in folders:
        check_state(folder)
        require(len(str(folder / "io.sock").encode()) < 100, f"{folder.name} 通信路径过长，请缩短试验目录")
        require(not any(p.is_symlink() for p in folder.iterdir()), "试验输入不能包含符号链接")
        try:
            case = verify_run(folder, grids=grids)
            nav = case.settings.get("navigation", {})
            navigation(case.robot, case.settings, case.model)
            requested = case.settings.get("comparison", {}).get("entry_distance_m", 0)
            asset = case.settings["vehicle"].get("supplier_asset")
            key = (case.robot, case.model.name, physical_mode(case.settings["vehicle"]), Path(asset["path"]).name if asset else "", nav.get("planner", "navfn"),
                   nav.get("controller", "dwb"), case.settings.get("travel_policy", "legacy"),
                   round(requested * 1000), round(case.entry_distance * 1000))
            profiles[key] = profiles.get(key, 0) + 1
        except (KeyError, ValueError, OSError, TypeError) as exc:
            raise ValueError(f"{folder.name} 输入校验失败，请核对场景、地图和车辆并重新准备。{exc}") from exc
    return dict(scope=scope, count=len(folders), packages=sorted(packages),
                package_robots={p: sorted(packages[p]) for p in sorted(packages)},
                profiles=[dict(robot=r, model=m, supplier_name=file, physical=physical, planner=p, controller=c, policy=t, count=n, requested_mm=req, planned_mm=plan)
                          for (r, m, physical, file, p, c, t, req, plan), n in profiles.items()])


def check_navigation(report, service):
    if not report["packages"]:
        return
    from .bridge import require_station
    require_station(service)
    missing = set(report["packages"]).difference(service["packages"])
    if missing:
        owners = report.get("package_robots", {})
        details = [p + ("（" + "、".join(owners[p]) + "）" if owners.get(p) else "") for p in sorted(missing)]
        raise ValueError("缺少导航组件 " + "、".join(details))
