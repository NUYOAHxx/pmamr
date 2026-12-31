"""Compile ordered visits into the existing measured-arrival mission runner."""
from collections import deque
from copy import deepcopy
from itertools import combinations

from vehicle_core import course, mission
from vehicle_core.model import Pose, load_model
from vehicle_core.traffic import overlap
from vehicle_core.workbench import target_center


def compile_visits(path, raw, plan, robots, routes, jobs, root, zones=None, auto=False, independent=False, supply=False, standby=None, *, folder=None, pullouts=None, visits_out=None):
    if root is not None:
        folder = folder or root.parent / ".courses" / root.name
        folder.mkdir(parents=True,exist_ok=True)
    stations = {s["id"]: s for s in plan.get("targets", [])}
    course.require(len(stations) == len(plan.get("targets", [])) and
                   all(isinstance(k, str) and k.strip() for k in stations), "工位名称不能为空或重复")
    tasks, grids, markers = [], {}, {}
    first = None
    for robot, route, job in zip(robots, routes, jobs, strict=True):
        name = robot["robot"]
        model = load_model(robot["vehicle"])
        start = robot["start_center_map"]
        previous = start
        last = None
        checked = set()
        if route is not None:
            course.require(isinstance(route,dict) and isinstance(route.get("ids"),list) and route["ids"]
                           and type(route.get("cycles",1)) is int and 1<=route.get("cycles",1)<=10
                           and type(route.get("return_home",False)) is bool,"无效的巡回工位或循环次数")
            missing = set(route["ids"]) - stations.keys()
            course.require(not missing, f"{name} 工位不存在：{', '.join(sorted(missing))}")
            visits = [stations[k] for k in route["ids"]]
            if route.get("return_home", False):
                visits.append(dict(id="返回起点", goal_center_map=start))
        else:
            visits = [dict(id="地图目标", goal_center_map=job["goal_center_map"])]
        for cycle in range(1, (route.get("cycles", 1) if route else 1) + 1):
            for number, spec in enumerate(visits, 1):
                key = f"{name}_{cycle:02}_{number:02}"
                label = spec["id"]
                comparison = dict(target=spec, variant=name, repeat=cycle)
                if plan.get('adaptive_entry') and stations.get(label) is spec:
                    course.require(len(robots) == 1, '车队切入需要独立扫掠校验')
                    comparison.update(adaptive_entry=True, entry_distance_m=plan['entry_distance_m'])
                try:
                    goal = target_center(model, spec)
                    edge = (tuple(previous), label, tuple(goal))
                    if edge not in checked or comparison.get('adaptive_entry'):
                        settings = dict(raw, **robot)
                        settings.update(start_center_map=previous, goal_center_map=goal, comparison=dict(comparison))
                        case = course.load_case(path, settings, grids=grids, planar=root is None)
                        first = first or case
                        checked.add(edge)
                    if stations.get(label) is spec:
                        markers[label] = dict(target=spec, center=goal, gate=None)
                except ValueError as exc:
                    reason = str(exc).replace("formal trial needs a navigation leg", "相邻目标须相距超过 0.2 m，单工位循环请勾选每圈返回起点")
                    raise ValueError(f"{name} 第 {cycle} 圈第 {number} 站 {label}：{reason}") from exc
                if root is None and comparison.get('adaptive_entry'):
                    comparison = case.settings['comparison']
                tasks.append(dict(id=key, eligible=[name], resources=[], priority=job["priority"],
                                  after=[last] if last else [], goal_center_map=goal, comparison=comparison))
                previous, last = goal, key
    if visits_out is not None:
        visits_out.extend(tasks)
    if len(robots) > 1:
        preview_rounds(robots, tasks, first.grid, first.settings["clearance_m"], independent)
    if independent:
        from vehicle_core.fleet import prepare_fleet
        if standby is not None:
            course.require(standby in stations and standby not in routes[1]["ids"], "备用待命位必须独立于四个补料工位")
            robot = robots[1]
            robot["standby"] = dict(goal_center_map=target_center(load_model(robot["vehicle"]), stations[standby]),
                                    comparison=dict(target=stations[standby], variant=robot["robot"], repeat=1))
        initial = []
        for robot in robots:
            visits = [t for t in tasks if t["eligible"] == [robot["robot"]]]
            robot["patrol"] = [dict(goal_center_map=t["goal_center_map"], comparison=t["comparison"]) for t in visits]
            initial.append(visits[0])
        config = folder / "fleet-plan.json"
        course.write_json(config, dict(course=str(path.resolve()), robots=robots, tasks=initial, supply=supply,
                                       zones=zones or {}, auto_zones=auto, pullouts=pullouts or {}))
        prepare_fleet(config, root, common_settings=raw)
        return first, list(markers.values())
    if root is not None:
        common = deepcopy(raw)
        for key, file in first.assets.items():
            if key != "carter_usd":
                common[key] = str(file)
        course.write_json(folder / "mission-course.json", common)
        config = folder / "mission-plan.json"
        course.write_json(config, dict(course="mission-course.json", robots=robots, tasks=tasks,
                                       zones=zones or {}, auto_zones=auto, pullouts=pullouts or {}))
        mission.prepare_mission(config, root)
    return first, list(markers.values())


def preview_rounds(robots, tasks, grid, gaps, independent=False):
    """Preview nominal stops. The live scheduler still dispatches from measured poses."""
    rows = {r["robot"]: dict(r) for r in robots}
    queues = {n: deque() for n in rows}
    for task in tasks:
        queues[task["eligible"][0]].append(dict(task, after=[]))
    for final in (False, True):
        boxes = {}
        for name, row in rows.items():
            vehicle = load_model(row["vehicle"])
            point = queues[name][-1]["goal_center_map"] if final else row["start_center_map"]
            boxes[name] = vehicle.envelope_pose(vehicle.base(Pose(*point)))
        for a, b in combinations(rows, 2):
            label = "最终停车位" if final else "起点"
            course.require(not overlap(boxes[a], boxes[b], max(.03, gaps["vehicle"])),
                           f"{a} 和 {b} 的{label}重叠，请调整位置或设置每圈返回起点")
    if independent:
        return
    while any(queues.values()):
        ready = [q[0] for q in queues.values() if q]
        try:
            selected = mission.dispatch(rows, ready, set(), grid, gaps)
        except ValueError as exc:
            blocked = "、".join(f"{n} → {q[0]['comparison']['target']['id']}" for n,q in queues.items() if q)
            raise ValueError(f"后续无法调度，请检查停车占位和工位顺序：{blocked}") from exc
        for name, task in selected.items():
            rows[name]["start_center_map"] = task["goal_center_map"]
            queues[name].popleft()


def prepare_jobs(path, raw, stations, assignments, root, *, zones=None, auto=False, independent=False,
                 supply=False, standby=None, folder=None, bays=()):
    """Compile fixed assignments, round-based missions or independent queues from plain data."""
    from vehicle_core.fleet import prepare_fleet
    course.require(assignments, "车队缺少任务")
    robots, tasks, routes = [], [], []
    for index, job in enumerate(assignments,1):
        name = f"robot{index:02}"
        robots.append(dict(robot=name, start_center_map=list(job["start"]), vehicle=job["vehicle"],
                           navigation=job["navigation"],nav_tuning=job.get("nav_tuning",raw.get("nav_tuning",{}))))
        tasks.append(dict(id=f"T{index}",priority=job["priority"],eligible=[name],
                          goal_center_map=list(job["goal"]),resources=[]))
        routes.append(job.get("route"))
    if supply:
        course.require(independent and len(routes)==2 and not routes[0] and routes[1]
                       and len(set(routes[1]["ids"]))==len(routes[1]["ids"])==4
                       and routes[1].get("cycles",1)==1 and not routes[1].get("return_home",False),
                       "补料需两辆车，A 用地图目标，B 按顺序选择四个不同工位")
    pullouts = {r["robot"]: [list(point) for point in bays] for r in robots} if bays else {}
    if independent or any(routes):
        compile_visits(path,raw,stations,robots,routes,tasks,root,zones,auto,independent,supply,standby,folder=folder,pullouts=pullouts)
    else:
        folder = folder or root.parent / ".courses" / root.name
        folder.mkdir(parents=True,exist_ok=True)
        config = folder/"fleet-plan.json"
        course.write_json(config,dict(course=str(path.resolve()),robots=robots,tasks=tasks,
                                     zones=zones or {},auto_zones=auto,pullouts=pullouts))
        prepare_fleet(config,root,common_settings=raw)
    return robots
