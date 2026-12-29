"""只读复算 fab_map_true 历史判据。只处理 site29/30 归档，不导入运行器或启动 ROS。"""
import argparse
import csv
import hashlib
import io
import json
import math
import re
from collections import Counter, defaultdict
from itertools import pairwise
from pathlib import Path

DOCS = Path(__file__).resolve().parents[1] / 'docs/studio'
OUTPUT = DOCS / 'site31/history'
ROOTS = {29: Path('/tmp/mrp-site29'), 30: Path('/tmp/mrp-stage30')}
MAP = '53a66f522f73d0c9732a784e808e560fd5f1b3644d1c007937b8bba8145fc4c6'
SOURCE = '79d15c04e224007cd5a8'
SINGLE = {29: ('matrix', 'retries', 'near', 'tours'), 30: ('routes', 'heartbeat')}
LIMIT_MM, LIMIT_DEG, HOLD_S, GAP_MS = .01, .01, .5, 250
IDENTITY = ('model', 'planner', 'controller', 'station')
POSE = ('target_x', 'target_y', 'target_deg')


def require(ok, reason):
    if not ok:
        raise ValueError(f'历史证据不符 · {reason}')


def raw(site, name):
    root = ROOTS[site].resolve()
    path = (root / name).resolve()
    require(root in path.parents, name)
    return path


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def load(path, expected=None):
    data = path.read_bytes()
    if expected is not None:
        require(hashlib.sha256(data).hexdigest() == expected, path)
    return json.loads(data)


def records(path):
    """CSV row includes the header. A quoted traceback may span many physical lines."""
    with path.open(encoding='utf-8-sig', newline='') as fp:
        reader = csv.DictReader(fp, strict=True)
        require(reader.fieldnames and len(set(reader.fieldnames)) == len(reader.fieldnames), path)
        first = reader.line_num + 1
        for number, row in enumerate(reader, 2):
            require(None not in row and None not in row.values(), (path, number))
            line = str(first) if first == reader.line_num else f'{first}-{reader.line_num}'
            yield dict(row=number, line=line, **row)
            first = reader.line_num + 1


def same(a, b):
    # Only compare two representations of a measurement. Never widen a criterion.
    return math.isclose(float(a), float(b), abs_tol=1e-10, rel_tol=1e-12)


def flag(value):
    return None if value is None else int(value)


def center(model, pose):
    """Default 840 × 510 chassis only, vehicle_core/model.py MODELS."""
    x, y, yaw = pose
    require(model in ('differential', 'mecanum', 'orthogonal_omni', 'dual_steer'), model)
    offset = -.120 if model == 'differential' else 0.
    return (x + offset * math.cos(yaw), y + offset * math.sin(yaw), yaw)


def error(pose, goal):
    dyaw = pose[2] - goal[2]
    return math.dist(pose[:2], goal[:2]) * 1000, math.degrees(math.atan2(math.sin(dyaw), math.cos(dyaw)))


def joint_hold(frames):
    """Common-world stationary tail, independent of local precision ticks."""
    if not frames:
        return None
    last = frames[-1]
    start = last[0]
    for s in reversed(frames):
        if (s[1:4] != last[1:4] or any(s[i] for i in (4, 5, 13))
                or not 0 <= start - s[0] <= GAP_MS / 1000):
            break
        start = s[0]
    return last[0] - start


def bands(trace):
    audit = trace['navigation_readback']
    obs = audit['observed']
    ck = trace['checker']
    require(audit['status'] == 'matched' and not any(audit.get(k) for k in ('errors', 'differences', 'missing'))
            and ck['plugin'] == 'nav2_controller::StoppedGoalChecker' and ck['stateful'] is False
            and all(obs['controller_server.goal_checker.' + k] == v for k, v in ck.items()), 'checker 读回')
    opts = trace['tuning']
    xy, yaw = ck['xy_goal_tolerance'], ck['yaw_goal_tolerance']
    req_xy, req_yaw = opts.get('goal_xy_m', xy), opts.get('goal_yaw_rad', yaw)
    dx, da = opts.get('path_xy_reserve_m', 0), opts.get('path_yaw_reserve_rad', 0)
    require(same(req_xy - dx, xy) and same(req_yaw - da, yaw), '路径终点预留')
    return dict(check_mm=1000*xy, check_rad=yaw, check_deg=math.degrees(yaw),
                speed_mps=ck['trans_stopped_velocity'], angular_rps=ck['rot_stopped_velocity'],
                reserve_mm=1000*dx, reserve_rad=da, nav_mm=1000*req_xy,
                nav_rad=req_yaw, nav_deg=math.degrees(req_yaw))


def outside(pair, mm, deg):
    return ('D' if pair[0] > mm else '') + ('Y' if abs(pair[1]) > deg else '')


def action_check(t, limits):
    """Compare logged action return with both endpoints. No internal checker timestamp is recorded."""
    a = t['at_success']
    pose = [a[k] for k in ('x', 'y', 'yaw')]
    control, goal = t['control_endpoint'], t['goal']
    sample = next(s for s in reversed(t['samples']) if s[0] <= t['elapsed_s'])
    require(sample[1:4] == pose, '动作返回位姿')
    cp, drift, at = error(pose, control), error(control, goal), error(pose, goal)
    end = error(t['samples'][-1][1:4], goal)
    observed = outside(cp, limits['check_mm'], limits['check_deg'])
    if a['speed'] > limits['speed_mps']:
        observed += 'V'
    if abs(a['angular']) > limits['angular_rps']:
        observed += 'W'
    # With precision enabled these records have no terminal_range or RPP centre
    # budget. NMPC additionally checks the centre. Its base and centre coincide.
    require(not t['tuning'].get('terminal_range_m') and not t['tuning'].get('rpp_center_budget'),
            '未知的导航中心判据')
    returned = outside(at, limits['nav_mm'], limits['nav_deg'])
    stopped = outside(end, limits['nav_mm'], limits['nav_deg'])
    return dict(control_mm=cp[0], control_deg=cp[1], speed_mps=a['speed'], angular_rps=a['angular'],
                path_mm=drift[0], path_deg=drift[1], return_mm=at[0], return_deg=at[1],
                checker_delta=observed, return_delta=returned, stop_delta=stopped)


def navigation_hold(t):
    # The original quiet time labels the first stopped frame. Do not round the
    # elapsed interval or count an extra integration tick at either endpoint.
    start = t['elapsed_s'] + t['settle_s']
    tail = [s for s in t['samples'] if s[0] >= start - 1e-8]
    fields = [t['columns'].index(k) for k in ('v', 'w', 'vy', 'output_v', 'output_w', 'output_vy')]
    require(tail and all(s[1:4] == tail[-1][1:4] and not any(s[k] for k in fields)
                         for s in tail), '导航零速')
    return tail[-1][0] - tail[0][0]


def final_check(t):
    f = t['precision']
    tail = f['hold_samples']
    pose = f['final_base']
    mm, deg = error(center(t['model'], pose), t['destination'])
    require(same(mm, f['center_error_m']*1000) and same(deg, math.degrees(f['yaw_error_rad'])),
            '精停误差与原目标不符')
    require(f['start_base'] == t['samples'][-1][1:4] and f['samples'][-1][:3] == pose
            and len(tail) == 31 and f['hold_s'] == (tail[-1][0] - tail[0][0])/60
            and all(len(s) == 7 and s[0] == tail[0][0]+i and s[1:4] == pose and not any(s[4:])
                    for i, s in enumerate(tail)), '精停起止或停稳帧')
    ok = mm <= LIMIT_MM and abs(deg) <= LIMIT_DEG and f['hold_s'] >= HOLD_S
    require(f['passed'] is ok and not f['failure'], '精停判据')
    return dict(final_ok=int(ok), corrected=int(f['corrected']), hold_s=f['hold_s'],
                center_mm=mm, yaw_deg=abs(deg), metric='精停末帧')


def measure(t, out, criteria, fleet=False):
    """Append only actual measurements. Preserve failed, parked and partial records."""
    require(t['scene'] == 'project' and t['static_clearance_m'] == .100
            and t['arrival_contract'] == 'independent-v1' and not t.get('arrival_profile'), '项目或净距')
    require(all(t[k] == out[k] for k in IDENTITY[:3]), '车型或组合')
    limits = bands(t)
    code = tuple(limits.values())
    if code not in criteria:
        criteria[code] = dict(criterion=f'C{len(criteria)+1:02d}', **limits)
    obs = t['navigation_readback']['observed']
    plugins = [obs['planner_server.GridBased.plugin'], obs['controller_server.FollowPath.plugin']]
    action = t.get('nav2_action_succeeded')
    near = t.get('near_handoff')
    hand = bool(near and near.get('passed'))
    require(bool(action) == bool(t.get('at_success')) and not (action and near), '动作与接管冲突')
    gap = t['longest_step']['gap_ms']
    out.update(criterion=criteria[code]['criterion'], plugin='/'.join(p.split('::')[-1] for p in plugins),
               check_mm=limits['check_mm'], check_deg=limits['check_deg'],
               nav_mm=limits['nav_mm'], nav_deg=limits['nav_deg'],
               action=flag(action), nav=flag(t['navigation_passed']), handoff=int(hand),
               strict_nav=flag(t.get('strict_navigation_passed')), native_target=flag(t.get('native_target_passed')),
               gap_ms=gap, entry_mm=1000*(t.get('entry') or {}).get('back_m', 0))
    marks = []
    if gap > GAP_MS:
        marks.append('心跳')
    if near:
        out['capture_mm'] = 1000*near['distance_m']
        if hand:
            require(action is False and not t['navigation_passed'] and t.get('at_cancel')
                    and near['cancel_confirmed'] is True and near['status'] == 5 and near['error_code'] == 0
                    and near['goal_id'] == near['canceled_goal_id'] and 0 <= near['distance_m'] <= .2
                    and 0 <= near['stopped_m'] <= .2, '接管取消或捕获距离')
        else:
            marks.append('接管未成')
    samples = t.get('samples')
    if samples and t.get('goal') and out['role'] == '到站':
        last = samples[-1][1:4]
        out['end_mm'], out['end_deg'] = error(last, t['goal'])
        out['nav_center_mm'] = error(center(t['model'], last), center(t['model'], t['goal']))[0]
        if t.get('navigation_outcome'):
            require(same(t['navigation_outcome']['center_error_m']*1000, out['nav_center_mm']), '导航中心')
        if hand:
            require(same(out['nav_center_mm'], near['stopped_m']*1000), '接管停稳距离')
        if not fleet:
            mm, deg = error(center(t['model'], last), t['destination'])
            out.update(metric='导航末帧', center_mm=mm, yaw_deg=abs(deg))
    if action or hand:
        out['nav_hold_s'] = navigation_hold(t)
        require(out['nav_hold_s'] >= HOLD_S, '导航停稳不足')
    if action:
        out.update(action_check(t, limits))
        if out['checker_delta']:
            marks.append('返回对路径')
        if out['return_delta'] or out['stop_delta']:
            marks.append('导航超差')
            require(not t['navigation_passed'] and not t.get('precision'), '超差后继续')
        else:
            require(t['navigation_passed'], '未归类的导航拒绝')
    if t.get('precision'):
        require(all(0 < b[0] - a[0] <= GAP_MS/1000 for a, b in pairwise(samples)), '导航采样间隔')
        out.update(final_check(t))
        if out['center_mm'] > .005:
            marks.append('精停超5μm' if limits['check_mm'] != .005 else '5μm检查器与精停')
        if fleet:
            span = joint_hold(t['fleet_precision_samples'])
            require(span is not None, '缺少共同时间')
            out['joint_s'] = span
            out['extra_ticks'] = t.get('channel_hold_ticks')
            if span < HOLD_S:
                marks.append('共同停稳不足')
        if out['outcome'] != '通过':
            marks.append('精停后未通过')
    if out['role'] == '到站' and out['outcome'] == '通过':
        require(out.get('final_ok') == 1 and gap <= GAP_MS and
                ((action and t['navigation_passed']) or hand), '通过记录缺少证据')
    if out['role'] == '到站' and t.get('goal') and samples:
        if 4 <= abs(out['end_deg']) < 5:
            out['yaw4'] = 1
    out['marks'] = '|'.join(marks)
    return plugins


def origin(table, r):
    return dict(table=table, row=r['row'], line=r['line'])


def match_csv(r, out):
    for src, dst in [('mm', 'center_mm'), ('deg', 'yaw_deg'), ('center_mm', 'center_mm'),
                     ('yaw_deg', 'yaw_deg'), ('joint_stop_s', 'joint_s'), ('hold_s', 'hold_s'),
                     ('handoff_mm', 'capture_mm'), ('max_gap_ms', 'gap_ms')]:
        if r.get(src) not in ('', None):
            require(same(r[src], out[dst]), (src, r[src], out[dst]))
    for src, dst in [('nav2', 'action'), ('navigation_passed', 'nav'), ('handoff', 'handoff'),
                     ('precision_passed', 'final_ok'), ('corrected', 'corrected')]:
        if r.get(src):
            require(r[src] == str(bool(out.get(dst))), (src, r['row']))
    if 'precision' in r:
        require(r['precision'] == str('final_ok' in out) or
                (r['precision'] == '' and 'final_ok' not in out), '精停标识')
    if 'readback' in r and out['table'] != 'fleet/metrics.json':
        require(r['readback'] == 'matched', '参数读回')
    if r.get('pose_source'):
        require(out['metric'] == r['pose_source'], '误差来源')


def task(r):
    return '-'.join(r[k] for k in IDENTITY)


def single(site, table, r, prior, criteria):
    if table == 'heartbeat':
        require(r['task'] == task(prior) and r['failed_heartbeat'] == 'True'
                and r['gap_ms'] == prior['max_gap_ms'] == r['previous_gap'], '心跳来源')
        r = {**{k: prior[k] for k in (*IDENTITY, *POSE)}, **r}
    batch = r.get('batch') or r['trace'].split('/')[0]
    group = r.get('series') or r.get('conditions') or batch
    out = dict(**origin(table, r), group=group, batch=batch, **{k: r[k] for k in IDENTITY},
               role='到站', outcome=r['outcome'], stage=r['stage'], metric=r['pose_source'] or '无',
               key=r['key'][:12])
    if prior:
        require(r['key'] == prior['key'] and task(r) == task(prior)
                and all(same(r[k], prior[k]) for k in POSE), '原任务不匹配')
        if table == 'routes':
            require(r['previous'] == prior['outcome'] and r['previous_stage'] == prior['stage'], '原位巡回')
            out['link'] = f"29/tours#{prior['row']}"
        else:
            out['link'] = f"29/{'near' if table == 'near' else 'matrix'}#{prior['row']}"
            out['previous_ms'] = prior['max_gap_ms']
    if r['outcome'] == '未执行':
        require(not any(r[k] for k in ('trace', 'sha256', 'center_mm', 'yaw_deg', 'nav2')), '未执行行')
        out['role'] = '未执行'
        return out
    name = str(Path(r.get('series', '')) / r['trace'])
    p = raw(site, name)
    out.update(raw=name, sha=r['sha256'][:16])
    record = load(p.with_suffix('.result'))
    require(p.stem == task(r) and record['passed'] is (r['outcome'] == '通过')
            and record.get('key', r['key']) == r['key'], p)
    require(record['exit_code'] == int(r['exit_code']) and
            (record['exit_code'] == 0 or r['outcome'] == '失败'), p)
    original = raw(29, prior['trace']) if prior and table != 'routes' else p
    draft = load(original.with_name(original.stem.rsplit('-', 1)[0] + '-draft.json'))
    require(draft['source'] == SOURCE and draft['precision_stop'] is True and
            all(draft[k] == r[k] for k in IDENTITY[:3]), p)
    if p.suffix == '.log':
        require(digest(p) == r['sha256'] and r['outcome'] == '失败', p)
        log = p.read_text()
        found = re.search(r'Simulator missed heartbeat: ([0-9.]+) ms > 250 ms', log)
        if found:
            require(r['stage'] == '心跳' and float(found[1]) > GAP_MS, p)
            out.update(log_ms=float(found[1]), marks='心跳|仅日志')
        else:
            require('Configuration audit failed' in log and 'response timeout' in log, p)
            out['marks'] = '读回超时|仅日志'
        return out
    t = load(p, r['sha256'])
    require(t['project_key'] == r['key'] and all(same(r[k], x) for k, x in zip(
        POSE, [*t['destination'][:2], math.degrees(t['destination'][2])], strict=True)), p)
    plugins = measure(t, out, criteria)
    require((r['stage'] == '心跳') == (out['gap_ms'] > GAP_MS), '心跳归类')
    require(plugins == [r['planner_plugin'], r['controller_plugin']], p)
    match_csv(r, out)
    if table == 'routes' and r['outcome'] == '失败':
        out['_min'] = min(math.dist(s[1:3], t['goal'][:2]) for s in t['samples'])*1000
    return out


def fleet(site, table, r, criteria):
    channel = table == 'traffic/nav2'
    patrol = table == 'fleet/metrics.json'
    batch, robot = r['batch'], r.get('robot') or r.get('vehicle')
    leg = int(r.get('leg') or 0)
    out = dict(**origin(table, r), group=batch, batch=batch, leg=leg or None, robot=robot,
               role='到站', metric='无')
    if channel:
        folder = f"{batch}/{r['scenario']}"
        sha = r['sha256']
        out.update(batch=r['scenario'], outcome=r['phase'], station='目标点',
                   stage=r['fleet_failure'].split(' status=')[0], grant_s=r['goal_grant'],
                   release_s=r['goal_arrived'], bay_grant_s=r['bay_grant'], bay_clear_s=r['bay_clear'])
        if r['phase'] == '未放行':
            out['role'] = '未放行'
        elif not r['goal_grant']:
            out['role'] = '仅退让'
    else:
        prefix = 'tour' if site == 29 else {'edge': 'browser30/home/fleet-tours',
                                            'joint': 'joint', 'patrol': 'fleet'}[batch]
        name = r.get('name', batch)
        folder = f'{prefix}/{name}'
        file = raw(site, folder + '/events.jsonl')
        summary = load(file.parent / 'summary.json')
        require(digest(file) == summary['events_sha256'] and
                (site == 29 or summary['events_sha256'] == r['sha256']), file)
        events = [json.loads(s) for s in file.read_text().splitlines()]
        kind = r.get('event', 'verified')
        matches = [e for e in events if e['kind'] == kind and e.get('leg', 0) == leg]
        out['batch'] = name
        if site == 30 and kind != 'verified':
            require(any(r['reason'] in (e.get('reason'), e.get('action'), e.get('source'))
                        for e in matches), file)
            out.update(role='事件', stage=kind, outcome=r['reason'], raw=folder+'/events.jsonl',
                       sha=r['sha256'][:16], metric=r['source'] or '流程')
            if kind == 'blocked':
                e = matches[0]
                require(e['hold_s'] >= HOLD_S and digest(file.parent/f'leg{leg:04}/fleet.json')
                        == e['trace_sha256'], '拒绝后停稳')
                out.update(joint_s=e['hold_s'], metric='互锁停止')
            return out
        if site == 29:
            require(bool(matches) == (r['phase'] == '通过'), file)
        else:
            require(len(matches) == 1, file)
        out.update(station=r.get('station') or r['visit'], outcome=r.get('phase', '通过'),
                   stage=r.get('event', '') or r.get('failure', '').split(' status=')[0][:36])
        if out['station'] == '驻车':
            out['role'] = '驻车'
        sha = matches[0]['trace_sha256'] if matches else r['sha256']
        if site == 29:
            require(sha == r['sha256'], file)
        if matches:
            event = next(v for v in matches[0]['vehicles'] if v['robot'] == robot)
            require((event['visit'] or {}).get('id', '驻车') == out['station'], file)
    require(load(raw(site, folder+'/draft.json'))['source'] == SOURCE, folder)
    path = folder + ('' if channel else f'/leg{leg:04}') + '/fleet.json'
    p = raw(site, path)
    doc, project = load(p, sha), load(p.parent/'project.json')
    require(doc['vehicle_margin_m'] == .05 and project['settings']['clearance_m'] == dict(static=.1, vehicle=.05)
            and (project['width'], project['height'], project['resolution']) == (1502, 974, .025), path)
    i = next(i for i, t in enumerate(doc['members']) if t['robot'] == robot)
    t, spec = doc['members'][i], project['members'][i]
    require(t['destination'] == spec['target'] and spec['vehicle']['model'] == t['model']
            and all(t[k] == spec['settings']['navigation'][k] for k in ('planner', 'controller')), path)
    for k in IDENTITY[:3]:
        require(r.get(k, t[k]) == t[k], (path, k))
        out[k] = t[k]
    out.update(raw=path, sha=sha[:16], key=doc['project_key'][:12])
    measure(t, out, criteria, fleet=True)
    if channel:
        routes = {e['kind']: e for e in t['routes']}
        for name, field, attr in [('goal', 'grant_s', 'granted_s'), ('goal', 'release_s', 'released_s'),
                                  ('bay', 'bay_grant_s', 'granted_s'), ('bay', 'bay_clear_s', 'released_s')]:
            require(str(routes.get(name, {}).get(attr) or '') == out[field], (path, field))
        require(same(r['stop_s'], out.get('joint_s') or 0) and
                (out['outcome'] == '通过') == bool(out['release_s'] and not doc['failures']), path)
    if patrol:
        require(r['near_handoff'] == bool(out['handoff']) and r['nav2_action_succeeded'] is t.get('nav2_action_succeeded')
                and r['gap_ms'] == out['gap_ms'] and r['readback'] == t['navigation_readback']['checked'], path)
    match_csv(r, out)
    return out


def primary(data, criteria):
    result = {29: [], 30: []}
    matrix = {task(r): r for r in data[29, 'matrix']}
    near = {task(r): r for r in data[29, 'near'] if r['batch'] == '极限'}
    old = {(r['batch'], r['station']): r for r in data[29, 'tours'] if r['conditions'] == '原位'}
    require(len(matrix) == 392 and len(near) == 32 and len(old) == 384, '冻结任务')
    for site, tables in SINGLE.items():
        for table in tables:
            for r in data[site, table]:
                prior = None
                if table == 'routes':
                    prior = old[r['batch'], r['station']]
                if table == 'retries':
                    prior = matrix[task(r)]
                    require(prior['stage'] in ('心跳', '缺轨迹'), '补测来源')
                if table == 'heartbeat':
                    prior = matrix[r['task']]
                    require(prior['stage'] == '心跳', '心跳复测来源')
                if table == 'near' and r['batch'] == '心跳补测':
                    prior = near[task(r)]
                result[site].append(single(site, table, r, prior, criteria))
    for table, stages in [('retries', ('心跳', '缺轨迹')), ('heartbeat', ('心跳',))]:
        expected = Counter(f"29/matrix#{r['row']}" for r in matrix.values() if r['stage'] in stages)
        require(Counter(x['link'] for values in result.values() for x in values if x['table'] == table)
                == expected, table+' 复测集合')
    for site, table in [(29, 'fleet'), (30, 'fleet/dispatch'), (30, 'traffic/nav2')]:
        for r in data[site, table]:
            result[site].append(fleet(site, table, r, criteria))
    return result


def patrols(criteria):
    for name, summary in load(DOCS/'site30/fleet/metrics.json').items():
        for i, visit in enumerate(summary['visits'], 1):
            yield fleet(30, 'fleet/metrics.json', dict(visit, row=i, line='', batch='patrol',
                         name=name, sha256=summary['events_sha256']), criteria)


def geometry(rows):
    trials = defaultdict(list)
    def key(r):
        return tuple(r[k] for k in ('model', 'mode', 'body_length_mm', 'id', 'center_x_m', 'center_y_m'))
    for name in ('maneuvers', 'robust_maneuvers', 'studio_maneuvers'):
        for r in records(raw(29, f'geom/{name}.csv')):
            trials[key(r)].append((name, r))
    for r in rows:
        a = trials.pop(key(r))
        ok = [t for _, t in a if t['passed'] == 'True']
        require(len(a) == int(r['local_trials']) == 7 and len(ok) == int(r['local_pass'])
                and float(r['clearance_mm']) == 100 and all(float(t['clearance_mm']) == 100 for _, t in a)
                and all(float(t['precision_hold_s']) >= HOLD_S for t in ok)
                and same(max(float(t['precision_error_mm']) for t in ok), r['max_center_mm'])
                and same(max(abs(float(t['precision_error_deg'])) for t in ok), r['max_yaw_deg'])
                and float(r['max_center_mm']) <= LIMIT_MM and float(r['max_yaw_deg']) <= LIMIT_DEG, key(r))
        yield dict(**origin('geometry', r), model=r['model'], batch=r['mode']+'/'+r['body_length_mm'],
                   station=r['id'], metric='成功试算最大mm/°', value=r['max_center_mm']+'/'+r['max_yaw_deg'],
                   criterion='入口净距及局部精停退站', outcome=f'{len(ok)}/7',
                   link=f"geom/{a[0][0]}.csv#{a[0][1]['row']}-{a[-1][1]['row']}")
    require(not trials, '多余局部试算')


def traffic(rows):
    cases = {}
    for group in ('general', 'ring', 'after-1'):
        root = f'traffic/optimized/{group}'
        summary = load(raw(29, root+'/summary.json'))
        require(summary['site']['sha256']['map_pgm'] == MAP and not summary['nav2_closed_loop'], root)
        for case in summary['cases']:
            cases[case['metrics']['case']] = (root+'/'+case['file'], case)
    for r in rows:
        name, case = cases[r['case']]
        require(digest(raw(29, name)) == r['sha256'] == case['sha256']
                and str(case['metrics']['completed']) == r['completed']
                and same(case['timing']['world_ms_max'], r['world_ms_max'])
                and float(r['world_ms_max']) <= GAP_MS and int(r['over_heartbeat']) == 0
                and float(r['min_sample_gap_m']) >= .05, name)
        yield dict(**origin('traffic', r), batch=r['case'], metric='世界单步最大ms/采样车间距m',
                   value=r['world_ms_max']+'/'+r['min_sample_gap_m'], criterion='离线250ms及50mm',
                   outcome=r['completed']+'/'+r['vehicles'], link=name)


def parity(site, data):
    prefix = 'parity/' if site == 30 else ''
    source = 'audit-same' if site == 30 else 'parity-final'
    report = load(raw(site, source + ('/summary.json' if site == 30 else '/report.json')))
    require(report['map_sha256']['map_pgm'] == MAP and report['runnable'] is False, '正式侧投影')
    cases = {r['case']: r for r in data[site, prefix+'parity']}
    for table in ('parity', 'targets', 'nav2') if site == 30 else ('parity', 'targets'):
        name = prefix+table
        file = source+'/'+table+'.csv' if site == 30 or table == 'targets' else 'parity.csv'
        require(list(records(raw(site, file))) == data[site, name], file)
        for r in data[site, name]:
            case = cases[r['case']]
            require(case['runnable'] == 'False' and case.get('formal_acceptance', 'False') == 'False', name)
            if table == 'parity':
                metric, value, criterion = '固定目标/站数', r['fixed']+'/'+r['stops'], '执行等价及授权'
            elif table == 'targets':
                require(float(r['required_mm']) == 100, name)
                metric, value, criterion = '可外扩mm/固定核对', r['available_mm']+'/'+r['fixed_verified'], '静态100mm'
            else:
                metric, value, criterion = r['field'], r['planar']+'→'+r['formal'], r['reason']
            yield dict(**origin(name, r), batch=r['case'], station=r.get('id', r.get('robot', '')),
                       model=r.get('model', case['model']), planner=case['planner'], controller=case['controller'],
                       metric=metric, value=value, criterion=criterion, outcome='未获准', link=file+'#'+str(r['row']))


def summaries(site, data, rows):
    """Link projections to their primary observations, never count them twice."""
    if site == 29:
        tours = data[29, 'tours']
        for r in data[29, 'detours']:
            source = next(t for t in tours if t['sha256'] == r['failed_trace_sha256'])
            target = [t for t in tours if t['batch'] == r['to_batch']]
            require(source['batch'] == r['from_batch'] and source['key'] == r['source']
                    and source['station'] == r['station'] and source['outcome'] == '失败'
                    and len(target) == 8 and all(t['key'] == r['proposal'] for t in target)
                    and sum(t['outcome'] == '通过' for t in target) == int(r['passed']), r['to_batch'])
            yield dict(**origin('detours', r), **{k:r[k] for k in IDENTITY}, batch=r['to_batch'],
                       metric='转身半径/瓶颈m', value=r['turn_radius_m']+'/'+r['disk_lower_m'],
                       criterion='新草稿逐站核验', outcome=r['passed']+'/8',
                       link=f"tours#{source['row']}→{target[0]['row']}-{target[-1]['row']}")
        return
    by_batch = defaultdict(list)
    source = {}
    for t, measured in zip(data[30, 'routes'], (x for x in rows if x['table']=='routes'), strict=True):
        by_batch[t['series'], t['batch']].append(t)
        if t['sha256']:
            source[t['sha256']] = t, measured
    for r in data[30, 'tours']:
        a = by_batch.pop((r['series'], r['batch']))
        passed = [t for t in a if t['outcome'] == '通过']
        require([t['outcome'] for t in a] == ['通过']*int(r['passed'])+['失败']*int(r['failed'])
                + ['未执行']*int(r['unrun']) and len(a) == 8 and all(t['key'] == r['key'] for t in a)
                and (not passed or (max(float(t['center_mm']) for t in passed) == float(r['max_mm'])
                                    and max(float(t['yaw_deg']) for t in passed) == float(r['max_deg'])))
                and max(float(t['max_gap_ms'] or 0) for t in a) == float(r['max_gap_ms']), r['batch'])
        yield dict(**origin('tours', r), batch=r['series']+'/'+r['batch'], **{k:r[k] for k in IDENTITY[:3]},
                   metric='通过站最大mm/°', value=r['max_mm']+'/'+r['max_deg'] if passed else '',
                   criterion='全程8站含退站', outcome=r['passed']+'/8',
                   link=f"routes#{a[0]['row']}-{a[-1]['row']}")
    require(not by_batch, '缺少巡回汇总')
    for table in ('failures', 'reroutes'):
        for r in data[30, table]:
            t, x = source[r.get('source') or r['trace_sha256']]
            require(all(t[k] == r[k] for k in ('series', 'batch', 'station')), table)
            if table == 'failures':
                require(t['outcome'] == '失败' and t['failure'] == r['failure']
                        and round(x['_min'], 3) == float(r['min_gate_base_mm'])
                        and round(x['end_mm'], 3) == float(r['end_gate_base_mm'])
                        and round(abs(x['end_deg']), 4) == float(r['end_heading_deg']), r['row'])
                value = r['min_gate_base_mm']+'/'+r['end_gate_base_mm']+'/'+r['end_heading_deg']
                metric, rule, status = '最小/末基座mm/末°', x['criterion']+' 导航目标', r['stage']
            else:
                require(t['sweep'] == r['status'], r['row'])
                value = r['radius_m']+'/'+r['neck_m']
                metric, rule, status = '转身半径/瓶颈m', '退站前扫掠', r['status']
            yield dict(**origin(table, r), batch=r['series']+'/'+r['batch'], **{k:t[k] for k in IDENTITY},
                       metric=metric, value=value, criterion=rule, outcome=status, link=f"routes#{t['row']}")


def rates(rows):
    groups = defaultdict(list)
    for x in rows:
        if x['role'] in ('事件', '驻车'):
            continue
        groups[x['table'], '全部', ''].append(x)
        groups[x['table'], '分组', x['group']].append(x)
        if x['table'] in ('fleet/dispatch', 'traffic/nav2', 'fleet/metrics.json'):
            groups[x['table'], '批次', x['group']+'/'+x['batch']].append(x)
        if x['table'] == 'routes' and x['group'] in ('reset30', 'rest30'):
            groups['routes', '原48批', ''].append(x)
        if x['table'] in ('matrix', 'retries', 'near', 'tours', 'routes', 'heartbeat'):
            groups[x['table'], '组合', '/'.join(x[k] for k in IDENTITY[:3])].append(x)
    for (table, kind, group), a in groups.items():
        active = [x for x in a if x['role'] != '未执行']
        ok = [x for x in active if x['outcome'] == '通过']
        official = sum(x.get('action') == 1 and x['controller'] in ('dwb', 'graceful', 'mppi', 'rpp')
                       for x in active)

        def total(field):
            return sum(x.get(field) == 1 for x in active)
        def pct(n, d):
            return round(100*n/d, 3) if d else ''
        yield dict(table=table, split=kind, group=group, rows=len(a), attempts=len(active),
                   skipped=len(a)-len(active), not_granted=sum(x['role']=='未放行' for x in a),
                   action=total('action'), action_official=official,
                   nav=total('nav'), strict_nav=total('strict_nav'),
                   native_target=total('native_target'), handoff=total('handoff'), precision=total('final_ok'),
                   corrected=total('corrected'), passed=len(ok), passed_action=sum(x['action'] for x in ok),
                   passed_handoff=sum(x['handoff'] for x in ok),
                   short_joint=sum((x.get('joint_s') or 0)<HOLD_S for x in ok if x.get('joint_s') is not None),
                   action_pct=pct(total('action'), len(active)), nav_pct=pct(total('nav'), len(active)),
                   strict_nav_pct=pct(total('strict_nav'), len(active)),
                   precision_pct=pct(total('final_ok'), len(active)),
                   passed_pct=pct(len(ok), len(active)), planned_pct=pct(len(ok), len(a)))


def render(rows, fields=None):
    fields = fields or list(dict.fromkeys(k for r in rows for k in r if not k.startswith('_')))
    output = io.StringIO()
    writer = csv.DictWriter(output, fields, lineterminator='\n')
    writer.writeheader()
    for r in rows:
        writer.writerow({k: format(r[k], '.12g') if isinstance(r.get(k), float) else r.get(k) for k in fields})
    data = output.getvalue().encode('utf-8-sig')
    require(len(data) < 500*1024, '单文件超过上限')
    return data


def build():
    data, inventory, criteria = {}, [], {}
    for site in ROOTS:
        folder = DOCS / f'site{site}'
        for p in sorted(folder.rglob('*.csv')):
            name = str(p.relative_to(folder).with_suffix(''))
            data[site, name] = list(records(p))
            inventory.append(dict(site=site, table=name, records=len(data[site, name]), sha256=digest(p)))
    rows = primary(data, criteria)
    patrol = list(patrols(criteria))
    report = {'inputs.csv': render(inventory), 'criteria.csv': render(list(criteria.values())),
              'patrol.csv': render(patrol)}
    actions, focus, counts = [], [], []
    for site in ROOTS:
        refs = list(parity(site, data)) + list(summaries(site, data, rows[site]))
        if site == 29:
            refs.extend(geometry(data[29, 'geometry']))
            refs.extend(traffic(data[29, 'traffic']))
        actual = Counter((x['table'], x['row']) for x in rows[site] + refs)
        expected = Counter((table, r['row']) for (s, table), values in data.items() if s == site for r in values)
        require(actual == expected, f'site{site} 行覆盖')
        report[f'refs{site}.csv'] = render(refs)
        for x in rows[site] + (patrol if site == 30 else []):
            if x.get('action'):
                actions.append(dict(site=site, **x))
            if x.get('marks') and x['marks'] != '精停超5μm':
                focus.append(dict(site=site, **x))
        counts.extend(dict(site=site, **r) for r in rates(rows[site]+(patrol if site == 30 else [])))
        report[f'rows{site}.csv'] = render(rows[site], (
            'table row line group batch leg robot model planner controller plugin station role outcome stage '
            'metric center_mm yaw_deg criterion check_mm check_deg nav_mm nav_deg entry_mm '
            'action nav strict_nav native_target handoff capture_mm '
            'nav_hold_s final_ok corrected hold_s joint_s extra_ticks gap_ms log_ms previous_ms end_mm end_deg yaw4 nav_center_mm '
            'grant_s release_s bay_grant_s bay_clear_s marks link key raw sha').split())
    report['actions.csv'] = render(actions, (
        'site table row line group batch leg robot model planner controller station criterion '
        'check_mm check_deg nav_mm nav_deg control_mm control_deg speed_mps angular_rps checker_delta path_mm path_deg '
        'return_mm return_deg return_delta end_mm end_deg stop_delta nav_center_mm nav final_ok outcome').split())
    report['focus.csv'] = render(focus)
    report['rates.csv'] = render(counts)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--write', action='store_true', help='仅重建 site31/history 下的派生 CSV')
    args = parser.parse_args()
    report = build()
    if args.write:
        OUTPUT.mkdir(parents=True, exist_ok=True)
    for name, data in report.items():
        path = OUTPUT / name
        if args.write:
            require(not path.is_symlink(), path)
            path.write_bytes(data)
        else:
            require(path.read_bytes() == data, path)
        print(name, len(data), '字节')


if __name__ == '__main__':
    main()
