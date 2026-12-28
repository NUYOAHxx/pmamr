"""Offline selection report. Only rank complete, confirmed trials for the same load."""
from collections import defaultdict
from html import escape
from statistics import mean

from vehicle_core.course import write_json
from evaluation.selection import complete, qualified, breakdown, panel
from evaluation.replay import viewer


def standings(rows):
    groups = defaultdict(list)
    for row in rows:
        groups[row['variant']].append(row)
    ranking, maxima, counts, axes = defaultdict(list), {}, [], {}
    partial = any('previous_run' in row for row in rows)
    comparable = complete(groups)
    for variant,group in groups.items():
        row = group[0]
        load = row.get('load_profile','loaded' if row.get('loaded') else 'empty')
        passed = sum(r['status']=='passed' for r in group)
        counts.append(dict(variant=variant, total=len(group),passed=passed,
                           rejected=sum(r['status']=='rejected' for r in group),
                           failed=sum(r['status']=='failed' for r in group),
                           invalid=sum(r['status']=='invalid' for r in group)))
        basis = qualified(group)
        measured = basis=='verified'
        if partial or variant not in comparable or not basis:
            continue
        l,w,h = (row[k] for k in ('body_length_mm','body_width_mm','height_mm'))
        size = dict(variant=variant,model=row['model'],load=load,dimensions_mm=[l,w,h],
                    area_mm2=l*w, volume_mm3=l*w*h, basis='verified' if measured else 'screened')
        key = (load,row['model'],size['basis'])
        for axis,extent in zip(('length','width','height'),(l,w,h), strict=True):
            if key+(axis,) not in axes or extent > axes[key+(axis,)]['extent_mm']:
                axes[key+(axis,)] = dict(size,axis=axis,extent_mm=extent)
        if key not in maxima or (l*w,h) > (maxima[key]['area_mm2'], maxima[key]['dimensions_mm'][2]):
            maxima[key] = size
        if measured:
            ranking[load].append(dict(size, runs=len(group),
                min_mm=min(r['min_clearance_mm'] for r in group),
                mean_s=mean(r['sim_s'] for r in group),
                reversals=sum(r['yaw_reversals']+r['direction_changes'] for r in group),
                worst_mm=max(r['position_error_mm'] for r in group),
                worst_deg=max(r['shortest_yaw_error_deg'] for r in group)))
    for values in ranking.values():
        values.sort(key=lambda v:(-v['min_mm'],v['reversals'],v['mean_s'],v['worst_mm'],v['worst_deg'],v['variant']))
    return dict(maxima=list(maxima.values()),axis_maxima=list(axes.values()),ranking=dict(ranking),
                partial=partial,counts=counts,**breakdown(rows,partial))


def overlay(label, tracks):
    # Use the same map axes and scale for every run of one target.
    coords = [p for track in tracks for p in track['points']]
    xs,ys = zip(*coords, strict=True)
    x0,x1,y0,y1 = min(xs),max(xs),min(ys),max(ys)
    scale = min(824/max(.01,x1-x0),360/max(.01,y1-y0))
    def point(x,y):
        return f'{440+scale*(x-(x0+x1)/2):.2f},{210-scale*(y-(y0+y1)/2):.2f}'
    legend,lines = [],[]
    for i,track in enumerate(tracks):
        color = f'hsl({i*137%360},70%,37%)'
        name = escape(track['name'])
        index = escape(track['run'])
        legend.append(f'<label style="color:{color}"><input type="checkbox" checked '
                      f'onchange="document.getElementById(\'t{index}\').style.display=this.checked?\'\':\'none\'">{name}</label> ')
        xy = ' '.join(point(*p) for p in track['points'])
        lines.append(f'<g id="t{index}"><title>{name}</title><polyline fill="none" stroke="{color}" '
                     f'stroke-width="2.4" points="{xy}"/>')
        for kind,risk in track['risks']:
            x,y = point(*risk['center_map'][:2]).split(',')
            detail = escape(f"{name} {kind} {risk['elapsed_s']:.3f} s {risk['hits']}")
            lines.append(f'<circle cx="{x}" cy="{y}" r="5" fill="{color}" stroke="white"><title>{detail}</title></circle>')
        lines.append('</g>')
    return (f'<details open><summary>工位 {escape(label)} · {len(tracks)} 条轨迹</summary>'
            f'<p>地图 X → [{x0:.3f}, {x1:.3f}] m　Y ↑ [{y0:.3f}, {y1:.3f}] m。圆点为最近扫掠起点，悬停查看对象和时刻。</p>'
            + ''.join(legend) + '<svg viewBox="0 0 880 420" style="display:block;max-width:900px;width:100%;background:#f0f6fa">'
            + ''.join(lines) + '</svg></details>')


def comparison(root, rows, tracks):
    summary = standings(rows)
    write_json(root/'selection.json',summary)
    html = [viewer(root,rows,tracks),panel(summary),'<h2>选型结论</h2>']
    overrides = {r['variant']: r.get('nav_tuning', {}) for r in rows if r.get('status') != 'invalid'}
    keys = sorted({k for values in overrides.values() for k in values})
    if keys:
        html.append('<h3>导航参数对照</h3><p>列出各方案的输入覆盖值，不代表 ROS 节点读回值。未覆盖项按车型和算法生成。</p>')
        for variant, values in overrides.items():
            detail = ' · '.join(f'{key} = {values.get(key, "未覆盖")}' for key in keys)
            html.append(f'<p><strong>{escape(variant)}</strong> · {escape(detail)}</p>')
    if summary['partial']:
        html.append('<p>此批次只包含重试项，不单独推荐。</p>')
    if any(r['status'] in ('pending','incomplete','invalid') for r in rows):
        html.append('<p>存在未完成或证据无效的试验，以下结论只覆盖已有完整结果的组合。</p>')
    for item in summary['maxima']:
        kind = '实测通过' if item['basis']=='verified' else '仅二维候选，未实测'
        dims = ' × '.join(f'{x:g}' for x in item['dimensions_mm'])
        html.append(f'<p>{kind} · {escape(item["load"])} · {escape(item["model"])} 最大车身底面积组合 {dims} mm'
                    f'（{escape(item["variant"])}）</p>')
    if not summary['ranking']:
        html.append('<p>暂无所有工位和重复试验均通过且净距记录完整的推荐车型。</p>')
    for load,values in summary['ranking'].items():
        html.append(f'<h3>{escape(load)} · 推荐 {escape(values[0]["variant"])}</h3>'
                    '<p>按最小保守净距降序，再按换向次数、平均仿真耗时、最差位置和角度误差升序。测距未命中按量程下限计。</p>'
                    '<table><tr><th>名次</th><th>组合</th><th>最小净距 mm</th><th>换向</th><th>平均 s</th>'
                    '<th>最差 mm</th><th>最差 °</th></tr>')
        for rank,v in enumerate(values,1):
            html.append(f'<tr><td>{rank}</td><td>{escape(v["variant"])}</td><td>{v["min_mm"]:.2f}</td>'
                        f'<td>{v["reversals"]}</td><td>{v["mean_s"]:.2f}</td><td>{v["worst_mm"]:.3f}</td>'
                        f'<td>{v["worst_deg"]:.3f}</td></tr>')
        html.append('</table>')
    html.append('<details><summary>各组合试验覆盖情况</summary><table><tr><th>组合</th><th>通过 / 计划</th>'
                '<th>失败</th><th>预检拒绝</th><th>无效</th></tr>')
    for r in summary['counts']:
        html.append(f'<tr><td>{escape(r["variant"])}</td><td>{r["passed"]} / {r["total"]}</td>'
                    f'<td>{r["failed"]}</td><td>{r["rejected"]}</td><td>{r["invalid"]}</td></tr>')
    html.append('</table></details>')
    for target,group in tracks.items():
        html.append(overlay(target,group))
    return ''.join(html)+'<h2>逐趟明细</h2>'
