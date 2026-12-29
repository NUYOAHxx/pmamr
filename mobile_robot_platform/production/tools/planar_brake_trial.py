"""fab_map_true 联合制动与三车退让实测复核。仅 --output 会调用 ROS。"""
import argparse
import base64
from dataclasses import replace
import json
from hashlib import sha256
from itertools import pairwise
from math import cos, degrees, dist, hypot, pi, sin
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from zipfile import ZipFile
import zlib

from studio.batch_admission import admission
from studio.planar import fleet_rows
from studio.planar_evidence import fleet_samples
from studio.rehearsal import compile_project, project_key
from tools.planar_fleet import check_watchdog_stop
from tools.planar_routes import channel_reservations
from tools.planar_field import HEARTBEAT_S, PROJECT_HOLD_S
from tools.planar_guard import NavigationGuard, REACTION_S
from tools.planar_peer_guard import check_peer_braking
from tools.planar_project import ProjectField
from tools.planar_traffic_stress import site
from vehicle_core.course import DT, require
from vehicle_core.drive import Actuation, FINE_XY_M, FINE_YAW_RAD, increment, motion_step
from vehicle_core.model import Pose, STOP, Twist, load_model
from vehicle_core.reservations import reserve
from vehicle_core.traffic import check_sweeps


ROOT = Path('/tmp/mrp-stage32-brakes')
CONTAINER = 'nav-jazzy-check-01'
NAMES = ('robot01', 'robot02')
CASES = {'west': 10.55, 'east': 15.425}


def compile_trial(store, case, stress):
    """Both sites use identical vehicles, approach length and controller settings."""
    from studio.projects import Draft, SITE
    key = next(k for k,(path,_) in store.sources.items() if path == SITE)
    template = store.template(key)['draft']
    if case == 'ring':
        points = [(3.5,5.82,0.), (5.5,5.82,0.), (5.5,6.87,0.)]
        jobs = [[*a,*b,3-i] for i,(a,b) in enumerate(pairwise(points+[points[0]]))]
        profile = dict(model='mecanum', planner='navfn', controller='mppi', size=template.size,
                       speed=template.speed)
        draft = Draft.model_validate(dict(template.model_dump(), mode='fleet', start=jobs[0][:3],
            goal=jobs[0][3:6], fleet_plan=dict(jobs=jobs, profiles=[profile]*3, precision_stop=True,
                                              auto=True, zones=[], bays=[[3.5,6.87,0.]])))
        view, project, _ = compile_project(store, draft, stress=stress)
        require(all(c['status'] == 'ok' for c in view['preflight']) and project['auto_channel']['cycles'],
                '未取得互锁或预检未通过')
        return project
    profile = dict(model='mecanum', planner='navfn', controller='dwb', size=template.size,
                   speed=1.2, motion=dict(linear_accel=.25))
    jobs = []
    for sign, yaw, priority in ((1, 0., 2), (-1, pi, 1)):
        goal = CASES[case] - sign*.55
        jobs.append([goal-sign*8., 6.3, yaw, goal, 6.3, yaw, priority])
    draft = Draft.model_validate(dict(template.model_dump(), mode='fleet', start=jobs[0][:3],
        goal=jobs[0][3:6], fleet_plan=dict(jobs=jobs, profiles=[profile,profile], precision_stop=True,
                                          auto=False, zones=[])))
    view, project, _ = compile_project(store, draft, stress=stress)
    require(all(c['status'] == 'ok' for c in view['preflight']), '场地预检未通过')
    return project


def run(folder, case, stress):
    from studio.fleet_tour import _worker
    from studio.projects import Projects, SITE
    domain = int(os.environ.get('ROS_DOMAIN_ID', '0'))
    require(os.environ.get('MRP_PLANAR_CONTAINER') == CONTAINER and
            os.environ.get('MRP_PLANAR_ROOT') == str(ROOT) and
            65 <= domain <= 70, '需要指定stage32独立根和域65–70')
    require(ROOT.resolve() in folder.resolve().parents, '试验输出必须在专用临时目录内')
    folder.mkdir(parents=True, exist_ok=False)
    with TemporaryDirectory(dir=ROOT) as home:
        store = Projects(Path(home), Path(home)/'runs', [SITE])
        project = compile_trial(store, case, stress)
    (folder/'project.json').write_text(json.dumps(project, allow_nan=False))
    with admission(CONTAINER):
        with (folder/'sync.log').open('x') as log:
            subprocess.run([sys.executable, '-B', '-m', 'tools.check_planar', '--sources-only'], stdout=log, stderr=subprocess.STDOUT, check=True)
        _worker(folder, project, domain)


def _separation(boxes):
    """Maximum separating-axis gap, a lower bound on Euclidean distance."""
    (a,ax,ay),(b,bx,by) = boxes
    c,s = abs(cos(a.yaw-b.yaw)), abs(sin(a.yaw-b.yaw))
    dx,dy = b.x-a.x, b.y-a.y
    return max(max(abs(dx*cos(p.yaw)+dy*sin(p.yaw))-x-c*u-s*v,
                   abs(dy*cos(p.yaw)-dx*sin(p.yaw))-y-s*u-c*v)
               for p,x,y,u,v in ((a,ax,ay,bx,by), (b,bx,by,ax,ay)))


def _forecast(states):
    boxes = []
    for model, pose, twist in states.values():
        ramp = max(twist.speed/model.linear_accel, abs(twist.w)/model.angular_accel)
        end = increment(increment(pose, twist, HEARTBEAT_S), twist.scale(.5), ramp)
        boxes.append(model.envelope_pose(end))
    return _separation(boxes)


def _demand(row):
    return Twist(row[14], row[15], row[17]) if row[12] is not None and row[12] < .2 else STOP


def cancellation_window(trace):
    """A pending cancellation brakes the actuator even if success wins."""
    race = trace.get('cancel_race')
    if race is None:
        return set()
    start, end = race['request_s'], race['result_s']
    require(trace.get('nav2_action_succeeded') is True and not trace.get('near_handoff')
            and race['status'] == 4 and race['error_code'] == 0
            and len(bytes.fromhex(race['goal_id'])) == 16
            and 0 <= start <= end <= trace['samples'][-1][0] and end-start <= 2.,
            '撤销与成功竞态记录不完整')
    return {s[0] for s in trace['samples'] if start <= s[0] < end}


def _fresh(row, since):
    return (all(row[k] is not None and 0 <= row[k] < .2 and row[0]-row[k] >= since
                for k in (10,11,12)) and all(row[k] is not None and row[k] > 0. for k in (4,6,8,14)))


def _twist(row):
    return Twist(row[4], row[5], row[13])


def _match(frame, before, step):
    after,state,reach = step
    require(dist(frame['before'], (before.x,before.y,before.yaw)) < 1e-9 and
            dist(frame['after'], (after.x,after.y,after.yaw)) < 1e-9 and
            dist(frame['twist'], state.twist.vector) < 1e-9 and abs(frame['reach']-reach) < 1e-9,
            '制动提案与实测命令、执行器或原点不一致')


def review_intervention(events, traces, models, guards, margin, *, excerpt=False):
    """Rebuild every intervention tick, without calling the fleet selector."""
    require(events and all(t['samples'] for t in traces), '缺少制动事件或轨迹')
    first = events[0]['seconds']
    clock = [r[0] for r in traces[0]['samples']]
    start = clock.index(first)
    require(start > 0 and [e['seconds'] for e in events] == clock[start:start+len(events)]
            and all(0 < b-a <= HEARTBEAT_S for a,b in pairwise(clock)) and
            all([r[0] for r in t['samples'][:start+len(events)]] == clock[:start+len(events)] for t in traces),
            '制动事件时钟不连续')
    latched, quiet, triggers = set(), None, []
    counts = dict.fromkeys(NAMES, 0)
    require(all(t['samples'][start-1][4] > 0. for t in traces), '触发前车辆未同时行驶')
    for i,event in enumerate(events, start):
        now = event['seconds']
        raw, applied, moves = {}, {}, {}
        selected = set(event['selected'])
        # Only the repository excerpt omits redundant hold-frame proposals.
        # Recompute every such frame from the actual ROS output regardless.
        full = not excerpt or bool(selected)
        if full:
            require(set(event['proposed']) == set(event['committed']) == set(NAMES), '提案车辆不完整')
        require(event['selected'] == sorted(selected) and selected <= set(NAMES)-latched
                and (selected or latched), '制动集合错误')
        held = []
        for n,t,m,guard in zip(NAMES,traces,models,guards,strict=True):
            prev,row = t['samples'][i-1:i+1]
            grant = t['routes'][0]['granted_s']
            require(row[0] == now and grant < first <= now < t['elapsed_s'] and
                    (not selected or _fresh(row, grant)), '缺少本次授权中的实时 Nav2 命令')
            before = Pose(*prev[1:4])
            state = replace(Actuation.stopped(m), twist=_twist(prev))
            dt = now-prev[0]
            trial = guard.step(before, state, _demand(row), dt)
            if full:
                _match(event['proposed'][n], before, trial)
            if n in latched and trial[2]:
                held.append(n)
            chosen = motion_step(m, before, state, STOP, dt) if n in selected|latched else trial
            if full:
                _match(event['committed'][n], before, chosen)
            pose,active,_ = chosen
            require(guard.safe(before,state,dt,chosen) and
                    dist(row[1:4], (pose.x,pose.y,pose.yaw)) < 1e-9 and
                    dist(_twist(row).vector, active.twist.vector) < 1e-9, '实测制动运动或静态扫掠不符')
            applied[n] = m,pose,active.twist
            raw[n] = applied[n] if n in latched else (m,trial[0],trial[1].twist)
            moves[n] = m.envelope_pose(before), chosen[2] if n in latched else trial[2]
            counts[n] += int(n in selected)
        check_peer_braking(applied, margin)
        require(event['held'] == held and _forecast(applied) > margin, '保持集合或提交后预测净距不符')
        if selected:
            check_sweeps(moves, margin)
            check_peer_braking(raw, margin)
            gap = _forecast(raw)
            omitted = {n:_forecast(applied | {n:raw[n]}) for n in sorted(selected)}
            require(event['cause'] == 'blocked watchdog stop: robot01 / robot02' and gap <= margin
                    and all(v <= margin for v in omitted.values()), '无法复现冲突或存在多余制动')
            triggers.append(dict(seconds=now, selected=sorted(selected), predicted_gap_m=gap,
                                 omit_one_gap_m=omitted, committed_forecast_m=_forecast(applied),
                                 nav_v=[t['samples'][i][6] for t in traces],
                                 output_v=[t['samples'][i][14] for t in traces],
                                 actual_v=[v[2].v for v in applied.values()]))
            latched.update(selected)
            quiet = None
        else:
            require(event['cause'] is None, '保持帧不能冒充触发帧')
        if all(v[2] == STOP for v in applied.values()):
            if quiet is None:
                quiet = now
            else:
                require(all(t['samples'][i-1][1:4] == t['samples'][i][1:4] for t in traces), '停稳时位姿变化')
        else:
            quiet = None
        complete = quiet is not None and now-quiet >= PROJECT_HOLD_S
        require(complete == (event is events[-1]) and event.get('stopped_since_s') == (quiet if complete else None),
                '缺少共同停稳窗口或提前恢复')
    require(latched == set(NAMES) and all(t['peer_brakes'] == counts[t['robot']] for t in traces),
            '联合制动计数不符')
    resumes = []
    for t in traces:
        tail = t['samples'][start+len(events):]
        row = next((r for r in tail
                    if r[0] < t['elapsed_s'] and _fresh(r, now)), None)
        require(row and t['routes'][0]['granted_s'] < first < row[0] < t['routes'][0]['released_s']
                and tail[0][0]-now <= HEARTBEAT_S and
                any(r[0] < t['elapsed_s'] and r[16] < row[16]-.01 for r in tail if r[0] > row[0]),
                '停稳后缺少原授权内的全链路重新行驶')
        resumes.append(dict(seconds=row[0], nav_v=row[6], output_v=row[14], actual_v=row[4],
                            remaining_m=row[16]))
    return dict(triggers=triggers, same_tick_joint=triggers[0]['selected'] == list(NAMES),
                stopped_s=quiet, hold_s=now-quiet, released_brake_s=now, resumed=resumes)


def review(folder):
    """Recompute map, frozen reservations, fleet acceptance and case evidence."""
    project = json.loads((folder/'project.json').read_text())
    packet = json.loads((folder/'fleet.json').read_text())
    code = int((folder/'exit.txt').read_text())
    grid, identity = site()
    gaps = identity['clearance_m']
    members, traces = project['members'], packet['members']
    channel = project.get('auto_channel')
    ring = bool(channel)
    count = 3 if ring else 2
    require(code == 0 and not packet['failures'] and project['fleet_protocol'] == 2 and
            len(members) == len(traces) == count and project['precision_stop'] is True and
            all(project[k] == identity[k] for k in ('width','height','resolution','origin')) and
            zlib.decompress(base64.b64decode(project['cells'], validate=True)) == grid.data and
            gaps['static'] >= .1 and gaps['vehicle'] >= .05 and
            HEARTBEAT_S == .25 and PROJECT_HOLD_S == .5 and REACTION_S == .05 and
            FINE_XY_M <= .00001 and FINE_YAW_RAD <= pi/18000, '现场地图、精停、心跳或运行状态不符')
    if ring:
        evidence = {}
        rules = channel_reservations(members, grid, channel['bays'], evidence=evidence)
        require(evidence['cycles'] == [['robot01','robot02','robot03','robot01']] and
                all(channel[k] == v for k,v in evidence.items()), '换位环或依赖不符')
    else:
        rules = reserve(members, grid, [])
    require(project['reservations'] == rules and
            all(m['settings']['clearance_m'] == gaps and m['precision_stop'] and
                m['settings']['navigation'] == dict(planner='navfn',controller='mppi' if ring else 'dwb') and
                m['vehicle']['model'] == 'mecanum' for m in members), '车队参数或原始预约不符')
    with TemporaryDirectory(dir=ROOT) as tmp:
        path = Path(tmp)/'fleet.json'
        path.write_bytes((folder/'fleet.json').read_bytes())
        rows = fleet_rows(path, code, project, project_key(project))
    require(len(rows) == count and all(r['passed'] for r in rows), '车队验收未通过')
    models = [load_model(m['vehicle']) for m in members]
    guards = [NavigationGuard(ProjectField(project | member, model))
              for member,model in zip(members,models,strict=True)]
    if ring:
        return review_ring(project, traces, models, identity)
    events = packet.get('brake_events')
    require(events and isinstance(events,list), '没有实测联合制动事件')
    event_times = {e['seconds'] for e in events}
    details, frames = [], []
    for t,m,member,guard in zip(traces,models,members,guards,strict=True):
        require(t['nav2_action_succeeded'] and t['navigation_passed'] and t['plugins_matched']
                and not t['navigation_guard']['limited']
                and t['peer_beams'] > 0 and len(t['routes']) == 1 and t['speed_limited_steps'] == 0
                and not t.get('near_handoff') and all(t['commands'][k] > 0 for k in
                        ('cmd_vel_nav','cmd_vel_smoothed','cmd_vel')), '缺少完整双车导航与命令证据')
        readings = t['navigation_readback']['observed']
        require(readings['collision_monitor.FootprintApproach.time_before_collision'] >=
                m.forward/m.linear_accel and readings['collision_monitor.FootprintApproach.enabled']
                and readings['local_costmap/local_costmap.footprint_padding'] >= .1,
                '碰撞监测、导航图膨胀或制动预测不符')
        frames.append(fleet_samples(t))
        prev, state, last, max_gap = Pose(*t['start_base']), Actuation.stopped(m), 0., 0.
        require(guard.field.pose_free(prev), '初始静态净距不足')
        cancelling = cancellation_window(t)
        for i,row in enumerate(frames[-1]):
            dt = row[0]-last
            max_gap = max(max_gap,dt)
            last = row[0]
            pose, active = Pose(*row[1:4]), replace(state, twist=_twist(row))
            if i < len(t['samples']) and last not in event_times:
                # Never infer a cancellation from a velocity mismatch.
                demand = STOP if last in cancelling else _demand(row)
                _,expected,_ = guard.step(prev, state, demand, dt)
                require(dist(active.twist.vector,expected.twist.vector) < 1e-9,
                        '制动窗口外的执行速度与 ROS 输出不符')
            require(guard.safe(prev,state,dt if i < len(t['samples']) else DT, (pose,active,0.)),
                    '实测逐帧静态扫掠失败')
            prev, state = pose, active
        target = member['target']
        center = m.center(prev)
        xy = hypot(center.x-target[0],center.y-target[1])
        yaw = abs(degrees(center.yaw-target[2])) % 360
        yaw = min(yaw,360-yaw)
        require(xy <= FINE_XY_M and yaw <= .01 and t['precision']['hold_s'] >= .5 and
                max_gap <= HEARTBEAT_S and t['longest_step']['gap_ms'] <= 250, '终点精度或心跳不符')
        details.append(dict(robot=t['robot'], peer_brakes=t['peer_brakes'], peer_beams=t['peer_beams'],
                            max_gap_ms=max_gap*1000, final_mm=xy*1000, final_deg=yaw,
                            hold_s=t['precision']['hold_s'], commands=t['commands'],
                            granted_s=t['routes'][0]['granted_s'], arrived_s=t['routes'][0]['released_s'],
                            monitor_events=len(t['monitor_events'])))
    intervention = review_intervention(events,traces,models,guards,gaps['vehicle'])
    minimum = float('inf')
    for i in range(max(map(len,frames))):
        states = {}
        for name,m,rows in zip(NAMES,models,frames,strict=True):
            row = rows[min(i,len(rows)-1)]
            states[name] = m,Pose(*row[1:4]),_twist(row)
        check_watchdog_stop(states, gaps['vehicle'])
        minimum = min(minimum,_separation([m.envelope_pose(p) for m,p,_ in states.values()]))
        require(_forecast(states) > gaps['vehicle'], '提交后心跳截止预测净距不足')
    require(minimum > gaps['vehicle'], '实测车间净距不足')
    return dict(project_key=project_key(project), site=identity, disturbance=project['disturbance'],
                frames=len(events), members=details, min_sample_axis_gap_m=minimum, **intervention)


def review_ring(project, traces, models, identity):
    """After fleet_rows has reconstructed measured stops and actual corridors."""
    names = [t['robot'] for t in traces]
    require(names == ['robot01','robot02','robot03'], '换位车辆顺序不符')
    legs, details, frames = [], [], []
    for t in traces:
        fine = t['precision']
        require(t['nav2_action_succeeded'] and t['navigation_passed'] and t['plugins_matched']
                and not t.get('near_handoff') and fine['passed'] and fine['hold_s'] >= PROJECT_HOLD_S
                and fine['center_error_m'] <= FINE_XY_M and abs(fine['yaw_error_rad']) <= FINE_YAW_RAD
                and t['longest_step']['gap_ms'] <= HEARTBEAT_S*1000
                and all(t['commands'][k] > 0 for k in ('cmd_vel_nav','cmd_vel_smoothed','cmd_vel')),
                '换位导航、心跳或精停不符')
        frames.append(fleet_samples(t))
        for leg in t['routes']:
            legs.append(dict(robot=t['robot'], **{k:leg[k] for k in
                        ('kind','requested_s','granted_s','released_s','points')}))
        details.append(dict(robot=t['robot'], commands=t['commands'], hold_s=fine['hold_s'],
                            max_gap_ms=t['longest_step']['gap_ms'], final_mm=fine['center_error_m']*1000,
                            final_deg=abs(degrees(fine['yaw_error_rad']))))
    legs.sort(key=lambda leg: leg['granted_s'])
    require([(r['robot'],r['kind']) for r in legs] ==
            [('robot03','bay'),('robot02','goal'),('robot01','goal'),('robot03','goal')]
            and all(a['released_s'] <= b['requested_s'] for a,b in pairwise(legs)),
            '未按实测放行先后退让、换位、恢复')
    for i in range(max(map(len,frames))):
        states = {}
        for n,m,rows in zip(names,models,frames,strict=True):
            row = rows[min(i,len(rows)-1)]
            states[n] = m, Pose(*row[1:4]), _twist(row)
        check_watchdog_stop(states, identity['clearance_m']['vehicle'])
    return dict(project_key=project_key(project), site=identity, disturbance=project['disturbance'],
                channel=project['auto_channel'], reservations=project['reservations'], legs=legs, members=details)


def keyframes(folder):
    """Keep the previous sample, the complete intervention and 40 recovery ticks."""
    raw = (folder/'fleet.json').read_bytes()
    packet = json.loads(raw)
    project = json.loads((folder/'project.json').read_text())
    events = packet['brake_events']
    traces = []
    for t in packet['members']:
        i = next(i for i,row in enumerate(t['samples']) if row[0] == events[0]['seconds'])
        require(i > 0, '缺少触发前采样')
        leg, = t['routes']
        traces.append(dict(robot=t['robot'], elapsed_s=t['elapsed_s'], peer_brakes=t['peer_brakes'],
                           routes=[{k:leg[k] for k in ('granted_s','released_s')}],
                           samples=t['samples'][i-1:i+len(events)+40]))
    for event in events:
        if not event['selected']:
            del event['proposed'],event['committed']
    return dict(case=folder.name, sha256=sha256(raw).hexdigest(), project_key=project_key(project),
                columns=packet['members'][0]['columns'], disturbance=project['disturbance'],
                vehicles=[m['vehicle'] for m in project['members']], members=traces, brake_events=events)


def review_sample(sample):
    """Partial replay only. An excerpt cannot certify route history or final precision."""
    grid, identity = site()
    gaps = identity['clearance_m']
    traces = sample['members']
    columns = ('seconds x y yaw v w nav_v nav_w smooth_v smooth_w nav_age_s smooth_age_s '
               'output_age_s vy output_v output_w center_error_m output_vy').split()
    require(sample['columns'] == columns and all(len(r) == len(columns) for t in traces for r in t['samples'])
            and [t['robot'] for t in traces] == list(NAMES) and sample['disturbance'] is None
            and len(sample['vehicles']) == 2 and gaps['static'] >= .1 and gaps['vehicle'] >= .05,
            '关键帧的车辆、扰动或净距不符')
    models = [load_model(v) for v in sample['vehicles']]
    guards = []
    for model in models:
        require(model.name == 'mecanum' and model.linear_accel == .25, '关键帧车型不符')
        field = SimpleNamespace(map=grid, model=model, margin=gaps['static'],
            pose_free=lambda p,m=model: grid.footprint_free(m.center(p),m,gaps['static']))
        guards.append(NavigationGuard(field))
    result = review_intervention(sample['brake_events'],traces,models,guards,gaps['vehicle'],excerpt=True)
    for prev,rows in pairwise(zip(*(t['samples'] for t in traces), strict=True)):
        moves,states = {},{}
        for name,m,guard,a,b in zip(NAMES,models,guards,prev,rows,strict=True):
            dt = b[0]-a[0]
            require(b[0] == rows[0][0] and 0 < dt <= HEARTBEAT_S, '关键帧时钟不符')
            before = Pose(*a[1:4])
            old = replace(Actuation.stopped(m),twist=_twist(a))
            twist = _twist(b)
            reach = dt*(max(old.twist.speed,twist.speed) + max(hypot(*p) for p in m.footprint)
                        * max(abs(old.twist.w),abs(twist.w)))
            moves[name] = m.envelope_pose(before),reach
            states[name] = m,Pose(*b[1:4]),twist
            if b[0] > result['released_brake_s']:
                pose,active,_ = guard.step(before,old,_demand(b),dt)
                require(dist(b[1:4],(pose.x,pose.y,pose.yaw)) < 1e-9 and
                        dist(twist.vector,active.twist.vector) < 1e-9, '恢复运动与实时命令不符')
        check_sweeps(moves,gaps['vehicle'])
        check_peer_braking(states,gaps['vehicle'])
        check_watchdog_stop(states,gaps['vehicle'])
    return result


def review_archive(archive):
    """Read the fixed files only. Never unpack arbitrary archive paths."""
    summary = {}
    with ZipFile(archive) as source, TemporaryDirectory(dir=ROOT) as tmp:
        files = source.namelist()
        manifest = json.loads(source.read('manifest.json'))
        require(manifest['domain'] in (78, *range(65,71)) and manifest['container'] == CONTAINER and
                manifest['map'] == 'fab_map_true' and len(manifest['review']) == len(set(manifest['review'])),
                '试验环境或复核名单不符')
        require(len(files) == len(set(files)) and set(files) == set(manifest['sha256']) | {'manifest.json'},
                '数据包缺件或重名')
        for key,digest in manifest['sha256'].items():
            require(sha256(source.read(key)).hexdigest() == digest, '原始证据摘要不符')
        for case in manifest['review']:
            folder = Path(tmp)
            for name in ('project.json','fleet.json','exit.txt'):
                (folder/name).write_bytes(source.read(case+'/'+name))
            summary[case] = review(folder)
    require(summary and any(r['same_tick_joint'] for r in summary.values()), '没有同帧联合制动证据')
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--output', type=Path, help='在专用临时目录下创建全新实验')
    mode.add_argument('--verify', type=Path, help='仅从原始实验目录复核')
    mode.add_argument('--archive', type=Path, help='核对证据包摘要并重放联合制动实验')
    mode.add_argument('--sample', type=Path, help='离线复核关键帧，不证明全程到位')
    parser.add_argument('--case', choices=(*CASES,'ring'), default='west')
    parser.add_argument('--stress', action='store_true', help='Studio 标准扫描扰动')
    args = parser.parse_args()
    ROOT.mkdir(parents=True, exist_ok=True)
    if args.output:
        run(args.output, args.case, args.stress)
    if args.sample:
        report = review_sample(json.loads(args.sample.read_text()))
    elif args.archive:
        report = review_archive(args.archive)
    else:
        report = review(args.output or args.verify)
    print(json.dumps(report,ensure_ascii=False,allow_nan=False,indent=2))


if __name__ == '__main__':
    main()
