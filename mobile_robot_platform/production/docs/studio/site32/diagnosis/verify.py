"""只读 site31 失败诊断。默认逐字节比较，--write 只生成本目录两张证据表。"""
from collections import Counter, defaultdict
from hashlib import sha256
from itertools import pairwise
from pathlib import Path
import argparse
import csv
import io
import json
import math
import re

HERE = Path(__file__).resolve().parent
SITE = HERE.parents[1] / 'site31'
RAW = Path('/tmp/mrp-stage31').resolve()
PGM = '53a66f522f73d0c9732a784e808e560fd5f1b3644d1c007937b8bba8145fc4c6'
SIGNALS = {'nav': (6, 7), 'smooth': (8, 9), 'out': (14, 15, 17), 'actual': (4, 5, 13)}


def check(value, where):
    if not value:
        raise ValueError(f'证据不符 · {where}')


def read(name):
    with (SITE/name).open(encoding='utf-8-sig', newline='') as fp:
        return [dict(row=i, **r) for i, r in enumerate(csv.DictReader(fp, strict=True), 2)]


def verified(path, digest):
    check(path.resolve().is_relative_to(RAW), path)
    data = path.read_bytes()
    check(sha256(data).hexdigest() == digest, path)
    return json.loads(data)


def selected():
    check(json.loads((SITE/'parity/summary.json').read_text())['map_sha256']['map_pgm'] == PGM, '地图')
    tours = read('tours.csv')
    check(Counter(t['phase'] for t in tours) == {'首轮':48, '先导':3, '复测':16}, '批次')
    last, groups = {}, defaultdict(list)
    for t in tours:
        if t['phase'] == '先导':
            continue
        if t['phase'] == '复测':
            check(last[t['batch']]['key'] == t['key'], '复测键')
        last[t['batch']] = t
    for r in read('routes.csv'):
        groups[r['series'], r['batch']].append(r)
    totals, cases = Counter(), []
    for t in last.values():
        rows = groups[t['series'], t['batch']]
        check([r['visit'] for r in rows] == list('12345678') and all(
            all(r[k] == t[k] for k in ('key','phase','planner','model','controller')) for r in rows), t['batch'])
        check([r['outcome'] for r in rows] == ['通过']*int(t['passed']) + ['失败']*int(t['failed'])
              + ['未执行']*int(t['unrun']), t['batch'])
        totals.update(r['outcome'] for r in rows)
        for i, r in enumerate(rows):
            if r['outcome'] == '失败':
                cases.append((t, r, rows[i-1] if i else None))
    check(len(last) == 48 and totals == {'通过':314,'失败':15,'未执行':55}, totals)
    return sorted(cases, key=lambda case: case[1]['row'])


def active(sample, cols):
    return any(sample[k] not in (None, 0) for k in cols)


def angle(value):
    return math.remainder(value, math.tau)


def bounds(frames):
    return 1000*math.hypot(*(max(s[i] for s in frames)-min(s[i] for s in frames) for i in (1,2)))


def analyze(tour, r, prev):
    path = RAW/r['trace']
    z = verified(path, r['sha256'])
    result = verified(path.with_suffix('.result'), r['result_sha256'])
    draft = json.loads(next(path.parent.glob('*-draft.json')).read_text())
    obs = z['navigation_readback']['observed']
    guard, frames = z['navigation_guard'], z['samples']
    goal, control, dest = z['goal'], z['control_endpoint'], z['destination']
    end, ck = frames[-1], z['checker']
    check(draft['source'] == '79d15c04e224007cd5a8' and draft['precision_stop'] is True
          and z['project_key'] == r['key'] == result['key'] and result['name'] == r['station']
          and result['passed'] is False and r['platform_passed'] == 'False'
          and r['pose_source'] == '导航末帧' and not z.get('near_handoff') and not z.get('precision')
          and z['navigation_passed'] is False and z['static_clearance_m'] == .100
          and r['readback'] == z['navigation_readback']['status'] == 'matched'
          and all(z[k] == r[k] for k in ('model','planner','controller'))
          and obs['planner_server.GridBased.plugin'] == r['planner_plugin']
          and obs['controller_server.FollowPath.plugin'] == r['controller_plugin']
          and all(obs['controller_server.goal_checker.'+k] == v for k,v in ck.items()), path)
    check(z['columns'] == ('seconds x y yaw v w nav_v nav_w smooth_v smooth_w nav_age_s smooth_age_s '
                           'output_age_s vy output_v output_w center_error_m output_vy').split(), path)
    gap = z['longest_step']['gap_ms']
    check(0 < gap == float(r['max_gap_ms']) <= 250 and all(
        0 < b[0]-a[0] <= .250 for a,b in pairwise(frames)), path)
    offset = -.120 if r['model'] == 'differential' else 0.
    center = (end[1]+offset*math.cos(end[3]), end[2]+offset*math.sin(end[3]))
    mm = 1000*math.dist(center, dest[:2])
    yaw = abs(math.degrees(angle(end[3]-dest[2])))
    check(math.isclose(mm, float(r['center_mm']), abs_tol=1e-8) and
          math.isclose(yaw, float(r['yaw_deg']), abs_tol=1e-8) and
          all(math.isclose(v, float(r[k]), abs_tol=1e-10) for v,k in zip(
              (*dest[:2], math.degrees(dest[2])), ('target_x','target_y','target_deg'), strict=True)), path)
    if prev:
        check(z['used_preplan'] and prev['departed'] == 'True' and prev['outcome'] == '通过', path)
        before = verified(RAW/prev['trace'], prev['sha256'])
        check(before['departure']['final_base'] == z['start_base'], '上段交接 '+r['trace'])
    check(obs['controller_server.progress_checker.plugin'].endswith('SimpleProgressChecker'), path)
    seconds = obs['controller_server.progress_checker.movement_time_allowance']
    radius = 1000*obs['controller_server.progress_checker.required_movement_radius']
    window = [s for s in frames if end[0]-s[0] <= seconds]
    tail = [s for s in window if end[0]-s[0] <= 1.]
    counts = {k:sum(active(s, cols) for s in tail) for k,cols in SIGNALS.items()}
    silence = {k:end[0]-max(s[0] for s in frames if active(s, cols)) for k,cols in SIGNALS.items()}
    monitor = z['monitor_events'][-1]
    reason = z['failures'][0]
    check(reason in r['failure'] and reason in str(result['failures']), path)
    status = re.match(r'follow_path: (10[45]) status=6', reason)
    code = status[1] if status else '航向'
    check(bool(z.get('nav2_action_succeeded')) == (r['nav2']=='True') == (code=='航向'), path)
    extra = {}
    ids = {0, len(frames)-1, len(frames)-len(window), len(frames)-len(tail)}
    # 原采样下标，不插值。每半秒取一个点，补最后运动帧、输出变化及动作后制动帧。
    for i, s in enumerate(frames):
        if not i or int(2*s[0]) != int(2*frames[i-1][0]):
            ids.add(i)
    for cols in SIGNALS.values():
        i = max(i for i,s in enumerate(frames) if active(s, cols))
        ids.update((i, min(i+1, len(frames)-1)))
    if code == '105':
        check(r['controller']=='dwb' and bounds(window)<radius and counts['actual']==0
              and counts['nav']==counts['smooth']==len(tail) and max(s[11] for s in tail)<.2, path)
        if counts['out'] == len(tail):
            check(max(s[12] for s in tail)<.2 and guard['held']>0, path)
            cause = '守卫保持，非零输出未产生位移'
        else:
            check(counts['out']==guard['held']==0 and min(s[12] for s in tail)>.2
                  and monitor['polygon']=='FootprintApproach' and monitor['action']==3
                  and obs['collision_monitor.cmd_vel_in_topic']=='cmd_vel_smoothed'
                  and obs['collision_monitor.cmd_vel_out_topic']=='cmd_vel'
                  and obs['collision_monitor.FootprintApproach.action_type']=='approach', path)
            cause = '平滑层仍非零，监控后输出归零且过期'
    elif code == '104':
        check(guard['limited']==0 and obs['controller_server.failure_tolerance']==1., path)
        cause = '有效控制等待超时，内部拒绝项未记录'
    else:
        check(reason=='settled pose outside tolerance' and r['controller']=='mppi', path)
        a = z['at_success']
        idx = max(i for i,s in enumerate(frames) if s[0]<=z['elapsed_s'])
        check(frames[idx][1:4]==[a[k] for k in ('x','y','yaw')], path)
        limit = ck['yaw_goal_tolerance']
        initial, final = angle(a['yaw']-goal[2]), angle(end[3]-goal[2])
        ret_mm = 1000*math.dist((a['x'],a['y']),goal[:2])
        rest = [s for s in frames if s[0]>=z['elapsed_s']+z['settle_s']-1e-8]
        check(abs(initial)<=limit<abs(final) and limit==z['tuning']['goal_yaw_rad']==.08
              and max(ret_mm,1000*math.dist(end[1:3],goal[:2]))<=1000*ck['xy_goal_tolerance']
              and rest[-1][0]-rest[0][0]>=.5 and all(not active(s,SIGNALS['actual'])
              and s[1:4]==end[1:4] for s in rest), path)
        cross = next(s for s in frames[idx:] if abs(angle(s[3]-goal[2]))>limit)
        ids.update(range(idx, len(frames)-len(rest)+1))
        extra = dict(return_s=z['elapsed_s'], return_mm=ret_mm, return_rad=initial, return_w=a['angular'],
                     crossing_s=cross[0], settle_s=z['settle_s'], stop_rad=final,
                     drift_rad=final-initial, excess_rad=abs(final)-limit, nav_hold_s=end[0]-rest[0][0])
        cause = '动作返回在窗内，制动期间同向转动至航向越界'
    evidence = dict(routes_row=r['row'], tours_row=tour['row'], series=r['series'], batch=r['batch'],
                    phase=r['phase'], model=r['model'], planner=r['planner_plugin'], controller=r['controller_plugin'],
                    visit=r['visit'], origin=prev['station'] if prev else '起点', station=r['station'],
                    incoming=prev['sweep'] if prev else '首段', site30_passed=tour['site30'],
                    skipped=tour['unrun'], code=code, cause=cause, nav2=r['nav2'], nav=r['navigation_passed'],
                    precision=r['precision'], platform=r['platform_passed'], center_mm=mm, yaw_deg=yaw,
                    end_x=end[1], end_y=end[2], end_yaw_rad=end[3], gate_mm=1000*math.dist(end[1:3],goal[:2]),
                    min_gate_mm=1000*min(math.dist(s[1:3],goal[:2]) for s in frames),
                    min_control_mm=1000*min(math.dist(s[1:3],control[:2]) for s in frames),
                    nearest_plan_sample_mm=1000*min(math.dist(end[1:3],p[:2]) for p in z['plan']),
                    check_mm=1000*ck['xy_goal_tolerance'], check_rad=ck['yaw_goal_tolerance'],
                    gap_ms=gap, end_s=end[0], samples=len(frames), radius_mm=radius, allowance_s=seconds,
                    window_s=end[0]-window[0][0], box_mm=bounds(window), tail_frames=len(tail),
                    **{k+'_active':v for k,v in counts.items()}, **{k+'_zero_s':v for k,v in silence.items()},
                    smooth_age_s=end[11], out_age_s=end[12], monitor=monitor['polygon'], monitor_s=monitor['seconds'],
                    limited=guard['limited'], brakes=guard['brakes'], held=guard['held'], steer_frames=len(z['steering']),
                    trace=r['trace'], key=r['key'], sha256=r['sha256'], result_sha256=r['result_sha256'], **extra)
    points = [dict(routes_row=r['row'], index=i, **dict(zip(z['columns'],frames[i], strict=True)),
                   gate_yaw_rad=angle(frames[i][3]-goal[2])) for i in sorted(ids)]
    return evidence, points


def encoded(rows):
    buf = io.StringIO()
    fields = list(dict.fromkeys(k for r in rows for k in r))
    writer = csv.DictWriter(buf, fields, lineterminator='\n')
    writer.writeheader()
    for r in rows:
        writer.writerow({k:format(v,'.12g') if isinstance(v,float) else v for k,v in r.items()})
    blob = buf.getvalue().encode('utf-8-sig')
    check(len(blob)<500*1024, '文件大小')
    return blob


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--write',action='store_true')
    args = cli.parse_args()
    evidence, points = [], []
    for case in selected():
        row, samples = analyze(*case)
        evidence.append(row)
        points.extend(samples)
    counts = Counter(r['code'] for r in evidence)
    check(counts=={'105':11,'104':2,'航向':2}, counts)
    for name, rows in [('failures.csv', evidence), ('samples.csv', points)]:
        path = HERE/name
        data = encoded(rows)
        if args.write:
            check(not path.is_symlink(), path)
            path.write_bytes(data)
        check(path.read_bytes()==data, name)
        print(name, len(rows), '行', len(data), '字节')
    print('最近48批，314通过、15失败、55未执行', dict(counts))


if __name__ == '__main__':
    main()
