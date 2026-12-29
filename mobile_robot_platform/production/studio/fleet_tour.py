"""Barrier-synchronised site tours. Each leg is a fresh, jointly simulated fleet world.

    python -B -m studio.fleet_tour --scenario patrol --plan-only --out /tmp/tour-plan
    python -B -m studio.fleet_tour --scenario patrol --domain ID --out /tmp/tour-run
    python -B -m studio.fleet_tour --scenario patrol3 --domain ID --out /tmp/tour-three
    python -B -m studio.fleet_tour --scenario patrol4 --domain ID --out /tmp/tour-four
    python -B -m studio.fleet_tour --scenario supply --simulate-receipts --domain ID --out /tmp/supply-run
    python -B -m studio.fleet_tour --verify /tmp/tour-run

仅支持命名的自由工位。每段重启联合预演，交接实测停稳位姿与舵角，事件用主机单调时钟。
补料预演依次触发 request → pickup → ready → admit → deliver → receive → reserve，
clear 必须由 B 实测清场触发。仅模拟回执模式可在 A 首次恢复互锁且双车停稳后，
自动选择已配置的备用位退让一次，再复核通道和重新规划。预演不连接正式系统或证明物料交付。
"""
import argparse
import base64
from copy import deepcopy
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import time
import zlib

from tools.planar_field import PROJECT_HOLD_S
from tools.planar_routes import Corridor, RouteCoordinator
from vehicle_core import supply
from vehicle_core.course import Grid, digest, read_json, require
from vehicle_core.drive import Actuation
from vehicle_core.model import Pose, load_model
from vehicle_core.nav_config import within_target
from vehicle_core.reservations import reserve
from vehicle_core.supply import A, B
from vehicle_core.traffic import check_sweeps, overlap

from .planar import Trial, command, fleet_rows, project_leg
from .planar_evidence import fleet_samples, verify_start_pose
from .projects import Draft, Projects, SITE
from .rehearsal import compile_project, project_key


def _xyz(pose):
    return [pose.x, pose.y, pose.yaw]


def _write(path, obj):
    with path.open('x', encoding='utf-8') as out:
        json.dump(obj, out, ensure_ascii=False, allow_nan=False)


def example(store, scenario):
    """Free waypoints on fab_map_true, in map metres. No machine insertion."""
    source = next(key for key, (path, _) in store.sources.items() if path == SITE)
    template = store.template(source)['draft']
    feeding = scenario == 'supply'
    require(scenario in ('supply', 'patrol', 'patrol3', 'patrol4'), '未知巡回示例')
    if feeding:
        jobs = [[7., 7.15, 0., 10., 7.15, 0., 10], [1.5, 6., 0., 3., 6., 0., 20]]
        points = dict(pickup=[3., 6., 0.], wait=[5., 6., 0.], exchange=[7., 6., 0.],
                      standby=[9., 6., 0.], spare=[11., 6., 0.])
        routes = [None, dict(ids=['pickup', 'wait', 'exchange', 'standby'])]
        models = ['differential', 'differential']
    elif scenario in ('patrol3', 'patrol4'):
        # Separate sections of the main aisle. All vehicles move in each round.
        size = int(scenario[-1])
        jobs, points, routes = [], {}, []
        for i, prefix in enumerate('ABCD'[:size]):
            x = 1.5 + 6.5*i
            jobs.append([x, 6., 0., x+1.5, 6., 0., 10*(size-i)])
            ids = [prefix+str(j) for j in range(1, 4)]
            points.update({k: [x+1.5*j, 6., 0.] for j, k in enumerate(ids, 1)})
            routes.append(dict(ids=ids))
        models = ['differential']*size
    else:
        jobs = [[1.5, 6., 0., 4., 6., 0., 20], [10.5, 6., 0., 13., 6., 0., 10]]
        points = {f'{line}{i}': [x, 6., 0.] for line, xs in
                  [('A', (4., 6., 8.)), ('B', (13., 15., 17.))] for i, x in enumerate(xs, 1)}
        routes = [dict(ids=[prefix+'1', prefix+'2', prefix+'3']) for prefix in 'AB']
        models = ['differential', 'dual_steer']
    profiles = [dict(model=m, size=template.size, speed=template.speed, planner='navfn', controller='dwb')
                for m in models]
    return Draft.model_validate(dict(template.model_dump(), mode='fleet', name='现场补料' if feeding else '现场巡回',
        stops=[dict(id=k, goal_center_map=v, gap_mm=150) for k, v in points.items()],
        fleet_plan=dict(jobs=jobs, profiles=profiles, routes=routes, precision_stop=True, auto=False, zones=[],
                        dispatch='async' if feeding else 'rounds', supply=feeding, standby='spare' if feeding else None)))


def _visit(label, center, cycle=1):
    return dict(id=label, center=list(center), cycle=cycle)


def _visits(draft):
    plan = draft.fleet_plan
    require(draft.mode == 'fleet' and plan and 2 <= len(plan.jobs) <= 4, '巡回预演需要 2–4 辆车')
    require(not plan.auto and not plan.zones and not plan.missing_starts and not draft.route
            and not draft.direction_checks and not draft.direction_detour and not draft.drive_rise_ms,
            '不支持自动通道、交通区、单向区、单车路线、建速扰动或缺少起点')
    require(plan.precision_stop and plan.routes and any(plan.routes), '请设置车队巡回路线并启用全队精停')
    require(not draft.entry_mm and draft.station_repeats == 1, '仅支持自由工位，圈数请在各车路线设置')
    points = {}
    for stop in draft.stops:
        require(stop.id and stop.id not in points and stop.goal_center_map is not None and
                not (stop.face or stop.station_map or stop.interface or stop.machine_root),
                '工位为空、重复或需要设备面切入，当前仅支持命名的地图中心目标')
        points[stop.id] = stop.goal_center_map
    if plan.supply:
        route = plan.routes[1]
        require(len(plan.jobs) == 2 and plan.dispatch == 'async' and plan.routes[0] is None and route
                and len(set(route.ids)) == len(route.ids) == 4 and not route.return_home and route.cycles == 1,
                '补料需要双车，A 使用地图目标，B 依次经过取料、等候、交接、待命四个不同工位')
        require(plan.standby is None or (plan.standby in points and plan.standby not in route.ids),
                '备用待命位缺失或与补料工位重名')
    else:
        require(plan.dispatch == 'rounds' and plan.standby is None, '普通巡回按轮同步，暂不支持异步派发或备用位')
    paths = {}
    for i, (job, route) in enumerate(zip(plan.jobs, plan.routes, strict=True)):
        name = f'robot{i+1:02}'
        if route is None:
            require(i not in plan.missing_goals, f'{name} 缺少地图目标')
            paths[name] = [_visit('地图目标', job[3:6])]
            continue
        require(set(route.ids) <= points.keys(), f'{name} 工位不存在')
        visits = paths[name] = []
        for cycle in range(1, route.cycles+1):
            visits.extend(_visit(k, points[k], cycle) for k in route.ids)
            if route.return_home:
                visits.append(_visit('返回起点', job[:3], cycle))
    return paths, _visit(plan.standby, points[plan.standby]) if plan.standby else None


def _reservations(members, grid, bays):
    # reserve() numbers its input consecutively. Translate dependencies back
    # to the stable roster, including when robot01 is not the moving vehicle.
    active = {m['robot']: m for m in members if m['visit']}
    require(active, '空调度轮次')
    compact = reserve(list(active.values()), grid, [list(b) for b in bays])
    names = {f'robot{i:02}': name for i, name in enumerate(active, 1)}
    rules = {m['robot']: dict(hold=True, after=[], bay=None) for m in members if not m['visit']}
    for slot, rule in compact.items():
        after = [names[peer]+':'+event for peer, event in (v.split(':') for v in rule['after'])]
        rules[names[slot]] = dict(rule, after=after)
    return rules


class Tour:
    """Freeze each target's real controller settings and one immutable roster before dispatch."""
    def __init__(self, store, draft):
        path, raw = store.source(draft.source)
        require(path == SITE and raw.get('map_yaml') == '../maps/fab_map_true.yaml'
                and raw.get('map_pgm') == '../maps/fab_map_true.pgm',
                '现场巡回仅支持 fab_map_true')
        require(draft.static_clearance_m in (None, .1) and raw['clearance_m']['static'] == .1,
                '现场巡回静态净距须为 100 mm')
        self.paths, self.spare = _visits(draft)
        self.plan = draft.fleet_plan
        self.draft = draft.model_dump(mode='json')
        self.key = project_key(self.draft)
        self.count = 5 if self.plan.supply else max(map(len, self.paths.values()))
        self.profiles, self.models, self.initial = {}, {}, {}
        self.world = None
        for i, (name, visits) in enumerate(self.paths.items()):
            job = self.plan.jobs[i]
            profile = self.plan.profiles[i].model_dump() if self.plan.profiles else {}
            start = list(job[:3])
            for j, visit in enumerate(visits + ([self.spare] if name == B and self.spare else [])):
                target = visit['center']
                if j == len(visits):
                    start = visits[2]['center']  # alternate replaces the fourth visit
                require(math.dist(target[:2], start[:2]) > .2, f'{name} 相邻停靠点须相距超过 0.2 m')
                single = draft.rehearsal_scope().model_copy(update=dict(profile, mode='single', fleet_plan=None,
                    start=start, goal=target, missing_start=False, missing_goal=False, route=None, stops=[],
                    single_goal=True, entry_mm=None, precision_stop=True))
                view, data, model = compile_project(store, single, fleet_member=True)
                require(all(c['status'] == 'ok' for c in view['preflight']), f'{name} {visit["id"]} 静态预检失败')
                require(not data['entries'] and not data['settings'].get('parked'), '不支持隐式切入或外部驻车')
                world = {k: data[k] for k in ('width', 'height', 'resolution', 'origin', 'cells', 'disturbance')}
                if self.world is None:
                    self.world = world
                    self.gaps = data['settings']['clearance_m']
                    require(self.gaps['static'] == .1, '现场巡回静态净距须为 100 mm')
                require(self.world == world and self.gaps == data['settings']['clearance_m'], '车队地图或净距变化')
                if j == 0:
                    self.models[name] = model
                    self.initial[name] = dict(robot=name, vehicle_key=project_key(data['vehicle']),
                        base=_xyz(model.base(Pose(*start))), steers=list(Actuation.stopped(model).steers))
                require(project_key(data['vehicle']) == self.initial[name]['vehicle_key'], '车辆身份变化')
                self.profiles[name, tuple(target)] = {k: data[k] for k in ('vehicle', 'settings', 'navigation_identity')}
                start = target
        self.grid = Grid(self.world['width'], self.world['height'], self.world['resolution'], self.world['origin'],
                         zlib.decompress(base64.b64decode(self.world['cells'])))
        if self.plan.supply:
            self.settings = self._supply_settings()
            supply.validate(self.settings, self.models)

    def _supply_settings(self):
        def target(v):
            return dict(goal_center_map=v['center'], comparison=dict(target=dict(id=v['id']), repeat=v['cycle']))
        settings = {}
        for i, (name, visits) in enumerate(self.paths.items()):
            fleet = dict(supply=True, patrol=list(map(target, visits)))
            if name == B and self.spare:
                fleet['standby'] = target(self.spare)
            settings[name] = dict(start_center_map=list(self.plan.jobs[i][:3]), clearance_m=self.gaps,
                                  fleet=fleet, **target(visits[0]))
        return settings

    def jobs(self, index, alternate=False):
        require(0 <= index < self.count, '轮次越界')
        if self.plan.supply:
            if index == 4:
                return {A: self.paths[A][0]}
            if index == 3 and alternate:
                require(self.spare, '未配置备用待命位')
                return {B: self.spare}
            return {B: self.paths[B][index]}
        return {n: v[index] for n, v in self.paths.items() if index < len(v)}

    def leg(self, index, states, previous, *, alternate=False, stage=None):
        jobs = self.jobs(3, True) if stage == 'retreat' else self.jobs(index, alternate)
        members = []
        require(states.keys() == self.initial.keys(), '巡回车辆名单改变')
        for i, (name, model) in enumerate(self.models.items()):
            state, visit = states[name], jobs.get(name)
            require(state['robot'] == name and state['vehicle_key'] == self.initial[name]['vehicle_key'],
                    f'{name} 车辆交接身份不符')
            base = Pose(*state['base'])
            start = _xyz(model.center(base))
            target = visit['center'] if visit else start
            require(self.grid.footprint_free(Pose(*start), model, self.gaps['static']), f'{name} 实际起点净距不足')
            if visit:
                require(math.dist(start[:2], target[:2]) > .2, f'{name} 实测起点与工位过近')
            profile = self.profiles[name, tuple(target if visit else self.paths[name][0]['center'])]
            members.append(dict(profile, robot=name, visit=visit, base=state['base'], start=start,
                                start_steers=state['steers'], target=target, precision_stop=True,
                                station=False, priority=self.plan.jobs[i][6]))
        for key in ('base', 'target'):
            boxes = {}
            for m in members:
                model = self.models[m['robot']]
                pose = Pose(*m[key])
                boxes[m['robot']] = model.envelope_pose(pose if key == 'base' else model.base(pose)), 0.
            check_sweeps(boxes, max(.03, self.gaps['vehicle']))
        rules = _reservations(members, self.grid, self.plan.bays)
        head = members[0]
        identity = dict(version=1, draft_key=self.key, leg=index+1, previous=previous)
        if stage:
            require(self.plan.supply and index == 4 and stage in ('resume', 'retreat', 'retry'), '补料退让阶段无效')
            identity.update(supply_stage=stage, receipt_source='simulated',
                            leg={'resume': 5, 'retreat': 6, 'retry': 7}[stage])
        return deepcopy(dict(self.world, settings=head['settings'], vehicle=head['vehicle'], start=head['start'],
            navigation_identity=head['navigation_identity'], stops=[[m['robot'], m['target']] for m in members],
            station_flags=[False]*len(members), entries=[], continuous=False, precision_stop=True,
            members=members, reservations=rules, fleet_protocol=2,
            fleet_tour=identity))


def _stationary(trace, member):
    require(trace['start_steers'] == trace['final_steers'] == member['start_steers']
            and trace['samples'] and not trace.get('fleet_precision_samples')
            and all(len(s) == 18 and not any(s[i] for i in (4, 5, 6, 7, 8, 9, 13, 14, 15, 17))
                    for s in trace['samples']), f'{member["robot"]} 驻车记录缺失或发生移动')
    for sample in trace['samples']:
        verify_start_pose(sample[1:4], member['base'])


def verify_parked(trace, member, traces):
    """Called by fleet_rows after the normal shared-clock, motion, guard and readback checks."""
    samples = trace['samples']
    require(not member['visit'] and trace['execution'] == 'parked' and trace['navigation_passed'] is False
            and member['target'] == member['start'] and trace['start_base'] == member['base']
            and not any(trace.get(k) for k in ('traffic', 'routes', 'plan', 'precision', 'failures', 'near_handoff',
                                              'commands', 'nav2_action_succeeded', 'at_success'))
            and len(samples) == max(len(fleet_samples(t)) for t in traces),
            f'{member["robot"]} 驻车记录缺失或发生移动')
    _stationary(trace, member)


def _denied_resume(project, packet):
    """Only a reproducible pre-motion denial by parked B may unlock a single retreat."""
    a, b = project['members']
    trace, parked = packet['members']
    require(a['robot'] == A and b['robot'] == B and a['visit'] and not b['visit']
            and trace['execution'] == 'planner_controller' and trace['navigation_passed'] is False
            and not trace['navigation_guard'].get('blocked')
            and trace.get('tracking_requested') is False and not trace['traffic']
            and not any(trace.get(k) for k in ('near_handoff', 'precision', 'nav2_action_succeeded', 'at_success'))
            and trace['commands'] == dict(cmd_vel=0, cmd_vel_nav=0, cmd_vel_smoothed=0)
            and len(trace['routes']) == 1, 'A 恢复请求未能证明跟踪前安全拒绝，禁止退让')
    route = trace['routes'][0]
    require(route['kind'] == 'goal' and route['granted_s'] is None and route['released_s'] is None
            and route['blockers'] == [B] and route['requested_s'] <= trace['denied_s']
            and trace['plan'] == route['path'] and len(trace['plan']) >= 2, '互锁路线或阻塞车辆不符')
    book = RouteCoordinator(project)
    book.initial.discard(B)
    book.request(A, 'goal', route['path'], route['requested_s'])
    try:
        book.grant(A, {}, trace['denied_s'])
    except ValueError as exc:
        require(str(exc).startswith('实际路线互锁') and trace['failures'] == [str(exc)]
                and packet['failures'] == [f'{A}: {exc}'], '互锁以外的错误，禁止退让')
    else:
        raise ValueError('不能重现停驻 B 对实际通道的阻塞，禁止退让')
    for t, m in ((trace, a), (parked, b)):
        _stationary(t, m)
    require(len(trace['samples']) == len(parked['samples']), '互锁停稳采样未对齐')
    stopped = [s[0] for s in trace['samples'] if s[0] >= trace['denied_s']]
    require(stopped and stopped[-1]-stopped[0] >= PROJECT_HOLD_S-1e-8, '互锁后双车停稳证据不足')
    return dict(reason=packet['failures'][0], denied_s=trace['denied_s'], hold_s=stopped[-1]-stopped[0],
                blockers=route['blockers'], points=len(route['path'])), book.pending[A]


def _steers(model, values):
    require(isinstance(values, list) and len(values) == len(model.wheels) and all(
        type(v) in (int, float) and math.isfinite(v) and
        (w.steer_min <= v <= w.steer_max if model.steering else v == 0)
        for w, v in zip(model.wheels, values, strict=True)), '舵角证据无效')
    return values


def review_leg(folder, project):
    """Recheck raw evidence without adding derived files to the original run."""
    key = project_key(project)
    require(read_json(folder/'project.json') == project, '冻结输入或上一段交接链改变')
    code = int((folder/'exit.txt').read_text())
    blocked = (code == 1 and project['fleet_tour'].get('supply_stage') == 'resume'
               and (folder/'fleet.json').is_file())
    if code and not blocked:
        reason = '详见 worker.log'
        if (folder/'fleet.json').is_file():
            failed = read_json(folder/'fleet.json')
            if failed.get('failures'):
                reason = str(failed['failures'])
        raise ValueError(f'{folder.name} 车队 worker 退出码 {code}，本轮停止 · {reason}')
    raw = (folder/'fleet.json').read_bytes()
    packet = json.loads(raw)
    if blocked:
        require('denied_s' in packet['members'][0], f'恢复失败，禁止退让 · {packet["failures"]}')
    else:
        require(not packet['failures'], f'联合运行失败 {packet["failures"]}')
    with TemporaryDirectory() as tmp:
        path = Path(tmp)/'fleet.json'
        path.write_bytes(raw)
        rows = fleet_rows(path, code, project, key)
    refusal = _denied_resume(project, packet) if blocked else None
    states, receipts = {}, []
    parked = {}
    for member in project['members']:
        if not member['visit']:
            model = load_model(member['vehicle'])
            parked[member['robot']] = model.envelope_pose(Pose(*member['base']))
    for m, trace, row in zip(project['members'], packet['members'], rows, strict=True):
        name, model = m['robot'], load_model(m['vehicle'])
        require(row['robot'] == trace['robot'] == name and trace['model'] == model.name
                and packet['clock_topic'].endswith('/clock')
                and trace['namespace'] == packet['clock_topic'].removeprefix('/').removesuffix('/clock')+'_'+name
                and trace['start_base'] == m['base'] and _steers(model, trace['start_steers']) == m['start_steers'],
                f'{name} 车辆身份、实测起点或交接舵角不符')
        require(trace.get('navigation_guard') and not trace.get('clearance_failure'), f'{name} 缺少静态制动保护')
        final = fleet_samples(trace)[-1]
        state = dict(robot=name, vehicle_key=project_key(m['vehicle']), base=final[1:4],
                     steers=_steers(model, trace['final_steers']))
        if m['visit']:
            verify_start_pose(trace['goal'], _xyz(model.base(Pose(*m['target']))))
        if m['visit'] and not blocked:
            require(row['passed'] is True and trace['execution'] == 'planner_controller'
                    and trace.get('nav2_action_succeeded') is (trace.get('near_handoff') is None)
                    and trace['precision']['passed'] is True and trace['precision']['final_base'] == state['base']
                    and trace['precision']['final_steers'] == state['steers']
                    and trace['routes'] and trace['routes'][-1]['kind'] == 'goal'
                    and trace['traffic'] and trace['traffic'][-1]['event'] == 'arrived',
                    f'{name} 未通过导航、路权或精停复核 {row["failures"]}')
            center = model.center(Pose(*state['base']))
            x, y, yaw = m['target']
            require(within_target(math.hypot(center.x-x, center.y-y), math.remainder(center.yaw-yaw, math.tau))
                    and trace['precision']['hold_s'] >= PROJECT_HOLD_S,
                    f'{name} 实测车身中心、航向或停稳窗口不合格')
            before = Pose(*m['base'])
            for route in trace['routes']:
                require(route['granted_s'] is not None and route['released_s'] is not None, '路线未完整放行')
                target = m['target'] if route['kind'] == 'goal' else trace['reservation']['bay']
                corridor = Corridor(model, before, route['path'], model.base(Pose(*target)))
                require(not any(corridor.blocks(box, packet['vehicle_margin_m']) for box in parked.values()),
                        '实际放行路线侵犯驻车位')
                if route['kind'] == 'bay':
                    before = Pose(*next(s for s in reversed(trace['samples']) if s[0] <= route['released_s'])[1:4])
        elif not m['visit']:
            require(row.get('parked') is True, f'{name} 缺少驻车证明')
        states[name] = state
        receipts.append(dict(robot=name, visit=m['visit'], namespace=trace['namespace'], start_base=trace['start_base'],
            readback_status=trace['navigation_readback']['status'], near_handoff=bool(trace.get('near_handoff')),
            nav2_action_succeeded=trace.get('nav2_action_succeeded'),
            start_steers=trace['start_steers'], final=state, traffic=trace['traffic'], last_sample_s=final[0],
            routes=[{k: v for k, v in r.items() if k != 'path'} for r in trace['routes']],
            precision={k: trace['precision'][k] for k in ('center_error_m','yaw_error_rad','hold_s','corrected')}
                      if m['visit'] and not blocked else None))
    return states, receipts, hashlib.sha256(raw).hexdigest(), refusal


class SupplyGate:
    """One dispatch per release. Operator input cannot manufacture a measured clearance."""
    def __init__(self, tour, simulated=False):
        self.tour = tour
        self.simulated = simulated
        self.source = 'simulated' if simulated else 'operator'
        self.events = []
        self.frames = dict(dispatch=[], arrival=[], alternate=False)
        self.busy = False
        self.completed = 0
        self.blocked_route = None

    def choose_spare(self, corridor):
        require(self.simulated and self.busy and self.completed == 4 and self.blocked_route is None
                and not self.frames['alternate'], '只允许模拟补料在 A 首次恢复前退让一次')
        require(self.tour.spare, '实际通道互锁，未配置备用待命位，双车保持停稳')
        model = self.tour.models[B]
        spare = model.envelope_pose(model.base(Pose(*self.tour.spare['center'])))
        require(not corridor.blocks(spare, self.tour.gaps['vehicle']),
                '备用待命位仍侵入 A 的实际通道，双车保持停稳')
        self.blocked_route = corridor

    def recheck_clear(self, states):
        require(self.blocked_route and self.busy and self.completed == 4, '退让未获授权')
        verify_start_pose(states[A]['base'], self.tour.initial[A]['base'])
        model = self.tour.models[B]
        parked = model.envelope_pose(Pose(*states[B]['base']))
        require(not self.blocked_route.blocks(parked, self.tour.gaps['vehicle']),
                'B 退让后仍占用 A 的实际通道，禁止恢复')
        self.frames['parked'] = parked
        self.verify()

    @property
    def action(self):
        if self.busy or len(self.events) >= 7:
            return None
        action, _, stop = supply.STEPS[len(self.events)]
        return action if self.completed == stop else None

    def confirm(self, action, stamp):
        alternate = action == 'alternate'
        require(self.action and (action == self.action or (
            alternate and self.action == 'reserve' and self.tour.spare)), '补料回执乱序、重复或尚未停稳')
        require(stamp >= max([self.frames['first'], *self.frames['arrival'],
                              *(e['stamp_ns'] for e in self.events)]), '补料回执时间倒退')
        if alternate:
            self.frames['alternate'] = True
        self.events.append(dict(action=action, stamp_ns=stamp, source=self.source))

    def verify(self):
        supply.verify(self.events, self.frames, self.tour.settings, self.tour.models, simulated=self.simulated)

    def dispatch(self, leg, stamp):
        require(not self.busy and leg == self.completed and 0 <= leg <= 4, '补料轮次不符')
        required = supply.RELEASE[leg] if leg < 4 else len(supply.STEPS)
        require(len(self.events) == required and stamp > self.events[-1]['stamp_ns'], '缺少补料授权，禁止发车')
        if leg < 4:
            self.frames['dispatch'].append(stamp)
        else:
            self.frames['resume'] = stamp
            self.verify()
        self.busy = True

    def finish(self, states, stamp):
        require(self.busy, '尚未派车')
        leg = self.completed
        require(stamp > (self.frames['dispatch'][-1] if leg < 4 else self.frames['resume']), '停靠早于发车')
        if leg == 3:
            model = self.tour.models[B]
            handoff = model.envelope_pose(model.base(Pose(*self.tour.paths[B][2]['center'])))
            parked = model.envelope_pose(Pose(*states[B]['base']))
            require(not overlap(parked, handoff, max(.03, self.tour.gaps['vehicle'])), 'B 尚未退出交接位')
        for name, visit in self.tour.jobs(leg, self.frames['alternate']).items():
            current = self.tour.models[name].center(Pose(*states[name]['base']))
            x, y, yaw = visit['center']
            require(within_target(math.hypot(current.x-x, current.y-y), math.remainder(current.yaw-yaw, math.tau)),
                    f'{name} 未停到获准的补料工位')
        if leg < 4:
            verify_start_pose(states[A]['base'], self.tour.initial[A]['base'])
            self.frames['arrival'].append(stamp)
        if leg == 3:
            self.frames['parked'] = parked
            self.events.append(dict(action='clear', source='measured', stamp_ns=stamp))
        self.busy = False
        self.completed += 1


def _worker(folder, project, domain):
    """Use the same stdin cancellation contract as Studio. Never close it between send and TRACE."""
    spec = Trial(model=project['vehicle']['model'], scene='straight', **project['settings']['navigation'],
                 overrides=project['settings']['nav_tuning'], precision=True)
    args = command(spec, 'project', domain=domain)
    packet = project_leg(project, project_key(project), 0)
    with (folder/'worker.log').open('x') as log, subprocess.Popen(
            args, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log, text=True,
            env=dict(os.environ, ROS_DOMAIN_ID=str(domain), PYTHONDONTWRITEBYTECODE='1')) as proc:
        try:
            proc.stdin.write(json.dumps(packet, allow_nan=False)+'\n')
            proc.stdin.flush()
            for line in proc.stdout:
                if line.startswith('TRACE '):
                    with (folder/'fleet.json').open('x') as out:
                        out.write(line[6:])
                elif not line.startswith(('LIVE ', 'GRID ')):
                    log.write(line)
        finally:
            proc.stdin.close()
            code = proc.wait()
            with (folder/'exit.txt').open('x') as out:
                out.write(str(code))


class Journal:
    """Replay expects the same event sequence, leg hashes, observed transitions and receipts."""
    def __init__(self, root, replay, on_event=None):
        self.path = root/'events.jsonl'
        self.on_event = on_event
        self.dispatched = []
        self.verified = []
        self.records = [json.loads(s) for s in self.path.read_text().splitlines()] if replay else []
        self.replay, self.index, self.last = replay, 0, -1
        if not replay:
            self.path.touch(exist_ok=False)

    def expect(self):
        require(self.index < len(self.records), '巡回事件缺失')
        return self.records[self.index]

    def emit(self, kind, check=None, **fields):
        stamp = self.expect()['stamp_ns'] if self.replay else time.monotonic_ns()
        require(type(stamp) is int and stamp > self.last, '巡回时序异常')
        event = dict(kind=kind, stamp_ns=stamp, **fields)
        if self.replay:
            require(self.expect() == event, f'巡回事件不符 {kind}')
        if check:
            check(stamp)
        if not self.replay:
            with self.path.open('a', encoding='utf-8') as out:
                out.write(json.dumps(event, ensure_ascii=False, allow_nan=False)+'\n')
        self.index += 1
        self.last = stamp
        if kind == 'dispatch':
            self.dispatched.append(event['leg'])
        elif kind == 'verified':
            self.verified.append(event['leg'])
        if self.on_event is not None:
            # The observer is not a control channel. Never expose mutable evidence
            # or allow a disconnected subscriber to change an execution verdict.
            try:
                self.on_event(deepcopy(event))
            except Exception as exc:
                self.on_event = None
                print(f'巡回事件订阅中断 · {exc}', file=sys.stderr, flush=True)
        return stamp


def _operator(key, tour):
    require(sys.stdin.isatty(), '人工回执需要交互终端，模拟预演请显式传 --simulate-receipts')
    label = next(label for action, label, _ in supply.STEPS if action == key)
    choice = ' 或 alternate' if key == 'reserve' and tour.spare else ''
    return input(f'{label}，输入 {key}{choice} 确认，其他输入停止 > ').strip()


def _walk(tour, root, domain, journal, worker, receipt_adapter, simulated, auto_spare):
    require(type(simulated) is bool and (not simulated or tour.plan.supply), '仅补料预演支持模拟回执')
    require(type(auto_spare) is bool and (not auto_spare or simulated), '自动退让仅限模拟补料预演')
    gate = SupplyGate(tour, simulated) if tour.plan.supply else None
    mode = dict(receipt_source=gate.source) if gate else {}
    if auto_spare:
        mode['auto_spare'] = True
    states, previous = tour.initial, None
    stamp = journal.emit('begin', draft_key=tour.key, domain=domain, count=tour.count, **mode)
    if gate:
        gate.frames['first'] = stamp
    for seq in range(tour.count + (2 if auto_spare else 0)):
        index = min(seq, tour.count-1)
        stage = ('resume', 'retreat', 'retry')[seq-4] if auto_spare and seq >= 4 else None
        folder = root/f'leg{seq+1:04d}'
        if gate:
            while gate.action:
                if journal.replay:
                    action = journal.expect()['action']
                elif simulated:
                    request = supply.receipt_request(len(gate.events), gate.completed, previous=previous,
                                                     standby=tour.spare['id'] if tour.spare else None)
                    allowed = tuple(request['choices'])
                    action = receipt_adapter(request)
                    require(type(action) is str and action in allowed, '模拟回执无效，禁止发车')
                    if worker is _worker:
                        print('模拟回执 · '+action, file=sys.stderr, flush=True)
                else:
                    action = _operator(gate.action, tour)
                require(type(action) is str, '补料回执类型错误')
                journal.emit('confirmation', check=lambda t: gate.confirm(action, t),
                             action=action, source=gate.source, previous=previous)
        project = tour.leg(index, states, previous, alternate=bool(gate and gate.frames['alternate']), stage=stage)
        key = project_key(project)
        if not journal.replay:
            folder.mkdir()
            _write(folder/'project.json', project)
        dispatch = (lambda t: gate.dispatch(index, t)) if gate and seq == index else None
        journal.emit('dispatch', check=dispatch, leg=seq+1, key=key, previous=previous,
                     active=[m['robot'] for m in project['members'] if m['visit']])
        if not journal.replay:
            if worker is _worker:
                tasks = ', '.join(m['robot']+' → '+(m['visit']['id'] if m['visit'] else '驻车')
                                  for m in project['members'])
                print(f'域 {domain} · 第 {seq+1} 段 · {tasks}', file=sys.stderr, flush=True)
            worker(folder, project, domain)
        measured, receipts, trace_hash, refusal = review_leg(folder, project)
        if previous:
            journal.emit('handoff', leg=seq+1, previous=previous, key=key, trace_sha256=trace_hash,
                         vehicles=[dict(from_state=states[r['robot']], robot=r['robot'],
                                        observed_base=r['start_base'], observed_steers=r['start_steers'])
                                   for r in receipts])
        previous = dict(leg=seq+1, key=key, trace_sha256=trace_hash)
        states = measured
        if refusal:
            details, corridor = refusal
            journal.emit('blocked', **previous, **details, vehicles=receipts)
            gate.choose_spare(corridor)
            journal.emit('select_spare', source='automatic', evidence=previous, target=tour.spare)
            if worker is _worker:
                print(f'实际互锁 · 已停稳 {details["hold_s"]:.3f} s · 自动选择 {tour.spare["id"]}',
                      file=sys.stderr, flush=True)
            continue
        journal.emit('verified', **previous, vehicles=receipts)
        if stage == 'retreat':
            gate.recheck_clear(states)
            journal.emit('recheck_clear', source='measured', evidence=previous, parked=states[B])
        elif gate and index == 3:
            journal.emit('clear', check=lambda t: gate.finish(states, t),
                         source='measured', evidence=previous, parked=states[B])
            if worker is _worker:
                print('实测清场 · clear · A 可申请路权', file=sys.stderr, flush=True)
        elif gate:
            gate.finish(states, journal.last)
            if index == 4:
                break
    if gate:
        require(gate.completed == 5, '补料闭环未完成')
        gate.verify()
    journal.emit('complete', final=states)
    if journal.replay:
        require(journal.index == len(journal.records), '存在额外巡回事件')
    if gate and gate.blocked_route:
        mode.update(attempts=seq+1, retreat=tour.spare)
    return dict(status='passed', legs=tour.count+int('retreat' in mode), domain=domain, draft_key=tour.key, final=states,
                supply=gate.events if gate else [], events_sha256=digest(journal.path), **mode)


def run_tour(tour, root, domain, *, worker=_worker, operator=_operator, simulated=False,
             receipt_adapter=None, on_event=None):
    """Blocking UI entry point. Use an exclusive run directory and a background thread.

    Pass supply.SimulatedReceipts() or a callable accepting a request dict and
    returning one of its choices. All injected responses are simulated. An
    invalid response or exception stops dispatch. on_event receives a detached
    copy after each journal append. Verification never invokes either callback.
    """
    require(type(domain) is int and 1 <= domain <= 101 and domain not in (87, 98), '需要独立 ROS 域')
    require(type(simulated) is bool, '补料回执模式无效')
    require(on_event is None or callable(on_event), '需要可调用的事件订阅器')
    if receipt_adapter is not None:
        require(callable(receipt_adapter) and operator is _operator, '回执适配器无效或来源冲突')
        simulated = True
    elif simulated:
        receipt_adapter = supply.SimulatedReceipts()
    elif operator is not _operator:
        # Compatibility with injected two-argument callbacks. Only interactive
        # terminal input can carry the legacy operator label.
        require(callable(operator), '补料回执适配器不可调用')
        simulated = True
        receipt_adapter = lambda request: operator(request['action'], tour)
    require(not simulated or tour.plan.supply, '仅补料预演支持模拟回执')
    root = Path(root)
    root.mkdir(parents=True, exist_ok=False)
    _write(root/'draft.json', tour.draft)
    log = Journal(root, False, on_event)
    try:
        summary = _walk(tour, root, domain, log, worker, receipt_adapter, simulated, simulated)
    except (Exception, KeyboardInterrupt) as exc:
        remaining = [dict(leg=i+1, visits=tour.jobs(i)) for i in range(tour.count)
                     if i+1 not in log.dispatched]
        failure = dict(reason=str(exc) or type(exc).__name__, dispatched=log.dispatched,
                       verified=log.verified, not_executed=remaining)
        if tour.plan.supply:
            failure['receipt_source'] = 'simulated' if simulated else 'operator'
        log.emit('failed', **failure)
        _write(root/'summary.json', dict(status='failed', **failure, domain=domain,
                                         draft_key=tour.key, events_sha256=digest(log.path)))
        raise
    _write(root/'summary.json', summary)
    return summary


def verify_tour(store, root):
    root = Path(root)
    summary = read_json(root/'summary.json')
    require(summary['status'] == 'passed', '巡回未完成，不能签收')
    tour = Tour(store, Draft.model_validate(read_json(root/'draft.json')))
    actual = _walk(tour, root, summary['domain'], Journal(root, True), None, None,
                   summary.get('receipt_source') == 'simulated', summary.get('auto_spare', False))
    require(summary == actual, '巡回摘要不符')
    return actual


def preview(tour, alternate=False):
    """Static check only. Nominal starts never feed the execution path."""
    states, legs = deepcopy(tour.initial), []
    for index in range(tour.count):
        project = tour.leg(index, states, None, alternate=alternate)
        legs.append(dict(leg=index+1, reservations=project['reservations'],
                         vehicles=[{k: m[k] for k in ('robot', 'visit', 'start', 'target')} for m in project['members']]))
        for member in project['members']:
            name = member['robot']
            states[name]['base'] = _xyz(tour.models[name].base(Pose(*member['target'])))
    return legs


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--plan-only', action='store_true', help='仅检查名义工位、净距和初始预约，不启动 ROS')
    mode.add_argument('--domain', type=int, help='已分配给本次 Nav2 预演的独立域')
    mode.add_argument('--verify', type=Path, help='从已完成目录只读重算')
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--scenario', choices=['patrol', 'patrol3', 'patrol4', 'supply'])
    source.add_argument('--draft', type=Path, help='Studio 现场车队草稿 JSON')
    parser.add_argument('--out', type=Path, help='本次独占的新目录')
    parser.add_argument('--simulate-receipts', action='store_true',
                        help='仅补料，按实测停稳顺序模拟七次回执，允许互锁后退至已配置备用位，无真人签收')
    args = parser.parse_args(argv)
    if args.simulate_receipts and args.domain is None:
        parser.error('--simulate-receipts 仅用于 --domain 补料预演')
    if bool(args.verify) == bool(args.out) or (args.verify and (args.draft or args.scenario)):
        parser.error('执行或预检需要 --out，复核只传 --verify')
    try:
        with TemporaryDirectory() as tmp:
            store = Projects(Path(tmp), Path(tmp)/'runs', [SITE])
            if args.verify:
                summary = verify_tour(store, args.verify)
            else:
                draft = (Draft.model_validate(read_json(args.draft)) if args.draft
                         else example(store, args.scenario or 'patrol'))
                tour = Tour(store, draft)
                if args.plan_only:
                    summary = dict(status='planned', draft_key=tour.key, legs=preview(tour),
                                   alternate=preview(tour, True) if tour.spare else [])
                    args.out.mkdir(parents=True, exist_ok=False)
                    _write(args.out/'draft.json', tour.draft)
                    _write(args.out/'plan.json', summary)
                else:
                    summary = run_tour(tour, args.out, args.domain, simulated=args.simulate_receipts)
            print(json.dumps(summary, ensure_ascii=False, allow_nan=False))
        return 0
    except (ValueError, OSError, KeyError, TypeError, IndexError, RuntimeError, EOFError) as exc:
        parser.exit(1, f'巡回未完成 · {exc or type(exc).__name__}\n')


if __name__ == '__main__':
    raise SystemExit(main())
