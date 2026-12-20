"""Keep map candidates and verified evidence in separate groups."""
from collections import Counter, defaultdict
from html import escape
from math import isfinite


LABELS = dict(keepout='禁行区保护',assembly='轮组或车身装配',start='起点净距',goal='停靠净距',entry='切入或预停空间',
              turn='转向空间或倒出通道',corridor='地图断开或通道过窄',static='静态障碍拦截',
              peer='车辆避障拦截',braking='制动空间不足',navigation='导航失败或超时',
              precision='精停对准',insert='切入控制',exit='退回预停位',rotation='转向控制',
              depart='倒出控制',docking='机台匹配或间距',tolerance='停靠精度',evidence='证据无效',
              infrastructure='运行中断',other='其他失败')


def classify(row):
    status = row['status']
    if status=='invalid':
        return 'evidence'
    if status not in ('rejected','failed'):
        return ''
    if row.get('failure_code')=='assembly':
        return 'assembly'
    kind = (row.get('blocked') or {}).get('kind')
    if kind:
        return {'keepout':'keepout','fine_braking_static':'braking','peer':'peer','static':'static'}.get(kind,'other')
    reason = str(row.get('reason','')).lower()
    if status=='rejected':
        if reason.startswith('blocked relative sweep') and not ('no turn' in reason or 'cannot steer' in reason):
            return 'peer'
        for prefix,key in [('goal ','goal'),('start ','start'),('blocked relative','turn'),
                           ('grid ','corridor'),('entry ','entry'),('front corners','goal')]:
            if reason.startswith(prefix):
                return key
    if row.get('failed_phase'):
        return dict(nav='navigation',nav_stop='navigation',ready='navigation',fine='precision',
                    turn='rotation',insert='insert',exit='exit',depart='depart').get(row['failed_phase'],'other')
    if 'machine' in reason or 'docking' in reason:
        return 'docking'
    if 'exit failed' in reason:
        return 'exit'
    if any(isinstance(row.get(k),(int,float)) and row[k]>3
           for k in ('position_error_mm','shortest_yaw_error_deg')):
        return 'tolerance'
    if any(k in reason for k in ('timeout','nav_aborted','goal_rejected','capture_missed')):
        return 'navigation'
    return 'infrastructure' if status=='failed' else 'other'


def complete(groups):
    """Compare only variants with exactly the same target/repeat roster."""
    expected = {(r['target'],r.get('repeat',1)) for g in groups.values() for r in g if 'target' in r}
    return {v:g for v,g in groups.items() if not expected or
            (len(g)==len(expected) and {(r.get('target'),r.get('repeat',1)) for r in g}==expected)}


def qualified(group):
    if all(r['status']=='screened' for r in group):
        return 'screened'
    keys = ('min_clearance_mm','sim_s','yaw_reversals','direction_changes','position_error_mm','shortest_yaw_error_deg')
    if all(r['status']=='passed' and all(type(r.get(k)) in (int,float) and isfinite(r[k]) and r[k]>=0
                                        for k in keys) for r in group):
        return 'verified'


def breakdown(rows, partial):
    groups = defaultdict(lambda:defaultdict(list))
    for r in rows:
        groups[r.get('target','all')][r['variant']].append(r)
    by_station = []
    coverage = defaultdict(list)
    variants_all = defaultdict(list)
    for row in rows:
        variants_all[row['variant']].append(row)
    if not partial:
        for target,variants in groups.items():
            best = {}
            for name,group in complete(variants).items():
                basis = qualified(group)
                if not basis:
                    continue
                r = group[0]
                load = r.get('load_profile','empty')
                dims = [r[k] for k in ('body_length_mm','body_width_mm','height_mm')]
                key = (basis,load,r['model'])
                area = dims[0]*dims[1]
                if key not in best or area>best[key]['area_mm2']:
                    best[key] = dict(target=target,model=r['model'],load=load,basis=basis,
                                     dimensions_mm=dims,area_mm2=area,variant=name)
            by_station.extend(best.values())
        for name,group in complete(variants_all).items():
            if qualified(group)=='screened':
                r = group[0]
                coverage[r.get('load_profile','empty'),r['model']].append(r)
    frontier = []
    for (load,model),options in coverage.items():
        for r in options:
            l,w = r['body_length_mm'],r['body_width_mm']
            if any(t['body_length_mm']>=l and t['body_width_mm']>=w and
                   (t['body_length_mm']>l or t['body_width_mm']>w) for t in options):
                continue
            frontier.append(dict(load=load,model=model,variant=r['variant'],length_mm=l,width_mm=w))
    totals = defaultdict(Counter)
    for row in rows:
        totals[row['model'],row.get('load_profile','empty')][row['status']] += 1
    coverage_rows = []
    for (model,load),counts in totals.items():
        n = sum(counts.values())
        coverage_rows.append(dict(model=model,load=load,total=n,screened=counts['screened'],
                                  passed=counts['passed'],rejected=counts['rejected']))
    return dict(model_coverage=coverage_rows,station_maxima=by_station,screen_frontier=sorted(frontier,key=lambda x:x['variant']),
                failures=dict(Counter(r['failure_code'] for r in rows if r.get('failure_code'))))


def panel(summary):
    body = ['<h2>失败分布</h2>']
    for key,n in summary['failures'].items():
        body.append(f'<span style="display:inline-block;padding:8px;background:#ffe5cb;margin:3px">{LABELS[key]}　{n}</span>')
    if not summary['failures']:
        body.append('暂无拒绝或失败记录')
    body.append('<p>尺寸上限仅覆盖已枚举的组合。二维预筛不能证明车高、导航可达性和实际碰撞结果。</p>')
    body.append('<table><tr><th>底盘</th><th>载荷</th><th>组合次数</th><th>二维候选</th><th>拒绝</th><th>闭环通过</th></tr>')
    for v in summary['model_coverage']:
        body.append(f'<tr><td>{escape(v["model"])}</td><td>{escape(v["load"])}</td><td>{v["total"]}</td>'
                    f'<td>{v["screened"]}</td><td>{v["rejected"]}</td><td>{v["passed"]}</td></tr>')
    body.append('</table>')
    if summary['screen_frontier']:
        body.append('<details><summary>全部工位可用的长宽边界候选</summary>')
        for v in summary['screen_frontier']:
            body.append(f'<p>{escape(v["variant"])}　{v["length_mm"]:g} × {v["width_mm"]:g} mm</p>')
        body.append('</details>')
    if summary['station_maxima']:
        body.append('<details><summary>逐工位最大底面积组合</summary><table><tr><th>工位</th><th>依据</th><th>载荷</th><th>车型组合</th><th>长 × 宽 × 高 mm</th></tr>')
        for v in summary['station_maxima']:
            dims = ' × '.join(f'{x:g}' for x in v['dimensions_mm'])
            kind = '二维候选' if v['basis']=='screened' else '闭环通过'
            body.append(f'<tr><td>{escape(v["target"])}</td><td>{kind}</td><td>{escape(v["load"])}</td>'
                        f'<td>{escape(v["variant"])}</td><td>{dims}</td></tr>')
        body.append('</table></details>')
    return ''.join(body)


def screen_overview(rows):
    """Reconstruct only geometry results. A screen can never count as acceptance."""
    from evaluation.comparison import standings
    normalized = []
    tight = {}
    for row in rows:
        status = 'rejected' if row.get('rejected') else 'screened' if row.get('screened') is True else 'invalid'
        normalized.append(dict(row, status=status))
        if status != 'screened':
            continue
        key = row['target']
        upper, required = row.get('corridor_upper_mm'), row.get('required_width_mm')
        if not all(type(v) in (float,int) and isfinite(v) for v in (upper,required)):
            continue
        other = tight.get(key)
        if not other or upper-required < other['upper']-other['required']:
            tight[key] = dict(target=key, variant=row['variant'], upper=upper, required=required,
                              review=bool(row.get('turn_review') or any(row.get(k)!='clear'
                                          for k in ('start_spin','goal_spin','bottleneck_spin'))))
    report = standings(normalized)
    return dict(maxima=report['maxima'],coverage=report['model_coverage'],
                corridors=sorted(tight.values(),key=lambda v:v['upper']-v['required']))
