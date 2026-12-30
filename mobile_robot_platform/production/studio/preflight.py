"""Check frozen inputs in a web worker, outside the Kit update thread."""
from hashlib import sha256
from pathlib import Path

from vehicle_core import course
from vehicle_core.course import digest, read_json, require, verify_run
from vehicle_core.model import load_model
from vehicle_core.nav_config import (
    ARRIVAL, CONTROLLER_PACKAGES, PLANNER_PACKAGES, parameter_yaml, travel_policy, tuning,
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
    choice = course.formal_navigation(settings, model)
    controller = choice["controller"]
    packages = {PLANNER_PACKAGES[choice["planner"]],
                ('nav2_graceful_controller' if controller == 'graceful' else CONTROLLER_PACKAGES[controller])}
    if controller == 'graceful':
        packages.add('mrp_resample_goal_bt_node')
    # NmpcController always loads MPPI for cruise, even without a terminal override.
    if controller == "nmpc":
        packages.add(CONTROLLER_PACKAGES["mppi"])
    terminal = tuning(settings).get("terminal_range_m", ARRIVAL["terminal_range_m"][2])
    # The terminal wrapper and both axis critics are exported by the same package.
    if terminal or travel_policy(model, settings) == "axis":
        packages.add("mrp_terminal")
    return packages


# These prevent crediting a rehearsal as a formal result. They must never veto a
# separately frozen trial. The exact per-robot field counts come from execution_review.
ACCEPTANCE_ONLY = {
    'heartbeat': '现场正式反馈与二维步进上限均为 250 ms，时钟来源不同，仍须逐帧核验正式运行记录',
    'auto_channel': '二维自动通道按实际路径预约与退让，正式车队独立生成交通区并调度，二维放行记录不能用于正式签收',
    'fleet_scans': '二维车队使用合并扫描，正式车队分离场景与车辆避障层，需独立核验每车参数和运行证据',
    'arrival_limits': '二维普通点任务判据（新版 1 mm、1°，旧版 3 mm、3°），不能代替正式中心 ≤0.01 mm、航向 ≤0.01°、停稳 ≥0.5 s 的实测',
    'continuous_terminal': '关闭精停的二维连续末段尚未接入正式行为树，不能代替正式运行签收',

}


def execution_blockers(draft, *, matrix=False, for_acceptance=True):
    """Default to rehearsal equivalence. Use for_acceptance=False for a new formal run."""
    draft = draft.rehearsal_scope()
    errors = {}
    if draft.static_clearance_m is not None and draft.static_clearance_m < course.SITE_MIN_STATIC_M:
        errors['reduced_clearance'] = 'fab_map_true 正式运行静态净距不得低于 100 mm'
    for key in ('direction_checks', 'direction_detour', 'drive_rise_ms', 'align_before_goal',
                'straighten_pivot', 'link_grid_goal', 'hybrid_approach'):
        if getattr(draft, key):
            errors[key] = f'正式运行不能执行二维预演选项 {key}'
    if getattr(draft, 'platform_continuous', True) and draft.arrival_profile():
        errors['continuous_terminal'] = '正式行为树尚未接入平台连续末段收敛，不能按二维默认行为签收'
    fleet = draft.fleet_plan if draft.mode == 'fleet' else None
    profiles = fleet.profiles if fleet and fleet.profiles else [draft]
    if draft.mode == 'fleet':
        if for_acceptance and fleet:
            errors['fleet_scans'] = ACCEPTANCE_ONLY['fleet_scans']
            if fleet.auto:
                errors['auto_channel'] = ACCEPTANCE_ONLY['auto_channel']
        if fleet and fleet.precision_stop:
            errors['fleet_precision'] = '正式车队不能执行二维全队追加精停，禁止按普通到达放行'
        if fleet and (fleet.missing_starts or any(not fleet.routes or not fleet.routes[i] for i in fleet.missing_goals)):
            errors['placement'] = '车队起点或终点未放置'
        return errors

    uses_stations = draft.stops and (matrix or draft.route or not draft.single_goal)
    if for_acceptance and not matrix and draft.arrival_profile():
        errors['arrival_limits'] = ACCEPTANCE_ONLY['arrival_limits']
    if draft.missing_start or (draft.missing_goal and not uses_stations):
        errors['placement'] = '项目起点或终点未放置'
    # Matrix has its own formal-only docking experiment (insert AND exit).
    # A Studio single/batch instead resets after each goal or holds at the last stop.
    if draft.station_entry_mm() or (matrix and draft.entry_mm and draft.stops):
        if draft.route:
            errors['route_entry'] = '正式巡回未冻结二维逐站切入和退站动作，禁止仅按中心点运行'
        elif not matrix or draft.precision_stop is not None:
            errors['entry_exit'] = '正式切入后必须退站，不能复现二维独立工位到站后停留或复位'
    if draft.precision_stop and not (uses_stations and draft.entry_mm and not draft.route):
        errors['post_nav_motion'] = '正式自由点只允许导航直接到达并停稳，不能追加二维精停或近点交接'
    return errors


def _site_drafts(root, acceptance):
    # precision_stop and automatic gates do not survive translation to case.json.
    # Always read the outer RUN, including for mission/leg0001 and batch members.
    from .projects import Draft, FleetDraft, SITE
    path = root / 'studio.json'
    require(not path.is_symlink(), '现场项目快照 studio.json 不能为符号链接')
    if not path.exists():
        # Native course.prepare / prepare_fleet runs have no Studio draft.
        # Still check the actual frozen contract, parameters and tree below.
        return {}
    require(path.is_file(), '现场项目快照 studio.json 无效')
    meta = read_json(path)
    require(isinstance(meta, dict) and (('draft' in meta) != ('drafts' in meta)), '现场项目快照无效')
    matrix = 'drafts' in meta
    rows = meta['drafts'] if matrix else [meta['draft']]
    require(isinstance(rows, list) and 1 <= len(rows) <= 96, '现场项目快照为空或过长')
    source = sha256(f'{SITE.resolve()}:{digest(SITE)}'.encode()).hexdigest()[:20]
    drafts = {}
    for i, row in enumerate(rows, 1):
        draft = Draft.model_validate(row)
        require(draft.source == source and draft.layout is None, '现场项目来源与 fab_map_true 不一致')
        if draft.mode == 'fleet' and not draft.fleet_plan:
            # Advanced.Fleet.prepare can receive fixed jobs outside the
            # editable profile. Do not skip member validation in this form.
            jobs = meta.get('jobs')
            require(not matrix and isinstance(jobs, list) and len(jobs) >= 2, '车队快照缺少任务清单')
            plan = FleetDraft(jobs=[(*j['start'], *j['goal'], j['priority']) for j in jobs],
                              zones=meta.get('zones', []), auto=meta.get('auto', False))
            draft = draft.model_copy(update=dict(fleet_plan=plan))
        key = f'V{i:03}' if matrix else 'studio'
        errors = execution_blockers(draft, matrix=matrix, for_acceptance=False)
        require(not errors, f'{key} 正式运行已阻止 · ' + ' · '.join(errors.values()))
        acceptance.update(execution_blockers(draft, matrix=matrix))
        drafts[key] = draft
    return drafts


def _check_visits(stops, route, start, tasks, *, mission_robot=None):
    visits = [(name, stops[name]) for name in route.ids]
    if route.return_home:
        visits.append(('返回起点', start))
    actual = [(t['comparison']['target']['id'], tuple(t['goal_center_map'])) for t in tasks]
    require(actual == visits * route.cycles, '巡回固定目标、航向或站序与冻结不一致')
    if mission_robot:
        # dispatch() consumes dependencies, not JSON array order.
        previous = []
        seen = set()
        for task in tasks:
            comp = task['comparison']
            require(set(comp) <= {'target', 'variant', 'repeat'}
                    and comp['target'].get('goal_center_map') == task['goal_center_map']
                    and 'station_map' not in comp['target'], '巡回中心点不得替换目标或增加切入退站动作')
            require(task.get('eligible') == [mission_robot] and task.get('after') == previous
                    and task.get('id') and task['id'] not in seen, '巡回任务分配或站序依赖与冻结不一致')
            seen.add(task['id'])
            previous = [task['id']]


def _check_fleet_job(case, plan, mission):
    """A matching first pose alone cannot bind a fleet or an async queue."""
    names = [f'robot{i+1:02}' for i in range(len(plan.jobs))]
    require(case.robot in names, '车队成员与项目不一致')
    index = names.index(case.robot)
    group = case.settings.get('fleet', {})
    asynchronous = plan.dispatch == 'async'
    rounds = not asynchronous and any(plan.routes or [])
    # In a round only one robot may be moving. Idle peers are parked
    # obstacles, and the roster belongs to the outer mission.
    require((mission is not None) == rounds and ('patrol' in group) == asynchronous,
            '车队分轮或异步调度与冻结不一致')
    if mission is not None:
        require(sorted(mission['robots']) == names, '车队巡回成员与项目不一致')
        require(all(len(t['eligible']) == 1 and t['eligible'][0] in names for t in mission['tasks']),
                '车队巡回任务分配与冻结不一致')
        assigned = [t for t in mission['tasks'] if t['eligible'] == [case.robot]]
        require(assigned and all(t.get('priority') == plan.jobs[index][6] for t in assigned),
                '车队巡回任务优先级与项目不一致')
        if not plan.routes[index]:
            require(len(assigned) == 1 and not assigned[0].get('after')
                    and tuple(assigned[0]['goal_center_map']) == plan.jobs[index][3:6],
                    '车队固定点不能增删或改派任务')
    else:
        require(group.get('roster') == names, '车队成员缺失或扫描分层未冻结')
        task = group.get('task', {})
        require(task.get('priority') == plan.jobs[index][6] and task.get('eligible') == [case.robot]
                and task.get('goal_center_map') == case.settings['goal_center_map'],
                '车队任务、优先级或分配与项目不一致')
        if asynchronous and not (plan.routes and plan.routes[index]):
            require(len(group['patrol']) == 1, '车队固定点不能增删异步站点')
    return index


def _check_project(folder, case, drafts, mission):
    settings = case.settings
    comp = settings.get('comparison', {})
    key = 'studio' if 'studio' in drafts else comp.get('variant')
    require(key in drafts, '选型变体与项目快照不匹配')
    draft = drafts[key]
    margin = draft.static_clearance_m if draft.static_clearance_m is not None else course.SITE_MIN_STATIC_M
    require(settings['clearance_m']['static'] == margin, '项目静态净距与冻结不一致')
    require(settings.get('keepouts', []) == [list(rect) for rect in draft.keepouts], '禁行区与冻结不一致')
    # Explicit formal matrix experiments may request a frozen insertion and exit.
    # No other admitted SITE draft should acquire motion after a free-point arrival.
    stroke = (draft.entry_mm or 0) / 1000 if key != 'studio' and draft.stops else 0.
    require(comp.get('entry_distance_m', 0.) == stroke and bool(case.entry_distance) == bool(stroke),
            '切入退站动作与项目快照不一致')
    profile = draft
    stops = {s.id: s.goal_center_map for s in draft.stops}
    if draft.mode == 'fleet':
        plan = draft.fleet_plan
        if plan:
            i = _check_fleet_job(case, plan, mission)
            if plan.auto and 'fleet' in settings:
                # prepare_fleet persists the analysis next to fleet.json, including
                # when there are zero detected zones. A planar channel grant is not it.
                path = folder.parent / 'traffic.json'
                require(path.is_file() and not path.is_symlink(), '自动通道缺少正式交通区分析 traffic.json')
                analysis = read_json(path)
                require(isinstance(analysis, dict) and isinstance(analysis.get('zones'), dict)
                        and analysis['zones'] == settings['fleet'].get('zones')
                        and analysis.get('grid_sha256') == sha256(case.planning_grid.data).hexdigest(),
                        '自动通道正式交通区或规划地图与冻结不一致')
            profile = plan.profiles[i] if plan.profiles else draft
            job = plan.jobs[i]
            require(tuple(settings['start_center_map']) == job[:3], '车队起点与冻结不一致')
            if plan.routes and plan.routes[i]:
                tasks = ([t for t in mission['tasks'] if t['eligible'] == [case.robot]] if mission
                         else settings['fleet']['patrol'])
                _check_visits(stops, plan.routes[i], job[:3], tasks, mission_robot=case.robot if mission else None)
            else:
                require(tuple(settings['goal_center_map']) == job[3:6], '车队固定终点与冻结不一致')
    else:
        require(tuple(settings['start_center_map']) == draft.start, '项目起点与冻结不一致')
        if draft.route:
            require(mission is not None, '巡回任务缺少正式站序')
            _check_visits(stops, draft.route, draft.start, mission['tasks'], mission_robot=case.robot)
        elif stops and (key != 'studio' or not draft.single_goal):
            name = comp['target']['id']
            require(name in stops and stops[name] == tuple(settings['goal_center_map']), '工位固定目标与冻结不一致')
        else:
            require(tuple(settings['goal_center_map']) == draft.goal, '项目固定终点与冻结不一致')
    require(profile.model == 'original' or profile.model == case.model.name, '底盘与项目快照不一致')
    require(settings['navigation'] == dict(planner=profile.planner, controller=profile.controller),
            '规划器或控制器与项目快照不一致')
    options = profile.nav_tuning
    if key == 'studio' and draft.mode != 'fleet':
        options = draft.navigation_options(resolution=case.grid.resolution)
    require(settings.get('nav_tuning', {}) == options, '导航参数与项目快照不一致')


def _site_member(folder, case, drafts, mission):
    settings = case.settings
    require(settings.get('arrival_criterion') == course.ARRIVAL_CRITERION,
            '现场冻结缺少当前精停验收标准，请重新准备')
    comp = settings.get('comparison', {})
    if comp.get('adaptive_entry'):
        require(comp.get('entry_options') and comp['entry_options'][0] == comp.get('entry_plan'),
                '现场自适应切入缺少冻结的进退方案')
    if drafts:
        _check_project(folder, case, drafts, mission)
    else:
        require(settings.get('comparison', {}).get('variant') != 'studio',
                'Studio 工位批次缺少 studio.json，无法核对精停与切入退站意图')
    # A self-consistent manifest can still contain a stale parameter snapshot.
    # Recompute only on SITE launch. Historical verify_run/replay remains unchanged.
    expected = parameter_yaml(course.formal_parameters(case))
    require((folder / course.PARAMS_NAME).read_text(encoding='utf-8') == expected,
            '冻结 Nav2 参数与当前正式配置不一致，请重新准备')
    require((folder / course.TREE_NAME).read_text(encoding='utf-8') == course.formal_tree(settings),
            '冻结导航行为树与当前正式配置不一致')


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

    outer, mission, drafts = root, None, None
    acceptance = {}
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
            if course.site_map(case):
                if drafts is None:
                    drafts = _site_drafts(outer, acceptance)
                    acceptance['heartbeat'] = ACCEPTANCE_ONLY['heartbeat']
                _site_member(folder, case, drafts, mission)
            nav = case.settings.get("navigation", {})
            navigation(case.robot, case.settings, case.model)
            requested = case.settings.get("comparison", {}).get("entry_distance_m", 0)
            asset = case.settings["vehicle"].get("supplier_asset")
            key = (case.robot, case.model.name, physical_mode(case.settings["vehicle"]), Path(asset["path"]).name if asset else "", nav.get("planner", "navfn"),
                   nav.get("controller", "dwb"), case.settings.get("travel_policy", "legacy"),
                   round(requested * 1000), round(case.entry_distance * 1000))
            profiles[key] = profiles.get(key, 0) + 1
        except (KeyError, ValueError, OSError, TypeError, IndexError) as exc:
            raise ValueError(f"{folder.name} 输入校验失败，请核对场景、地图和车辆并重新准备。{exc}") from exc
    return dict(scope=scope, count=len(folders), packages=sorted(packages),
                **(dict(formal_acceptance=False, acceptance_blockers=acceptance) if drafts is not None else {}),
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
