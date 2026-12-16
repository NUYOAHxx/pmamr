"""Generate a local read-only summary of recorded results, never a new verdict."""
from collections import Counter
import csv
from html import escape
import json
from math import hypot, isfinite

from vehicle_core.course import read_json, require, write_text


STYLE = '''<!doctype html><html lang="zh"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>MRP · 测试复盘</title>
<style>
:root{color-scheme:light;--bar:#257de0;--paper:white;--ink:#192731;--line:#dce3ea}
@media(prefers-color-scheme:dark){:root{color-scheme:dark;--bar:#338ced;--paper:#16191d;--ink:#edf2f5;--line:#485363}}
body{margin:4% auto;padding:0 4%;max-width:1080px;font:16px/1.55 system-ui;background:var(--paper);color:var(--ink)}
h1{font-size:26px;margin-bottom:.4em}h2{font-size:18px;margin:1.7em 0 .5em}a{color:inherit;margin-right:20px}
.row{display:grid;grid-template-columns:minmax(7em,35%) 1fr 6em;gap:12px;align-items:center;min-height:32px}
.row:hover,.row:focus{outline:1px solid var(--bar)}.row span,td{overflow-wrap:anywhere}.row b{text-align:right;font-variant-numeric:tabular-nums}
i{border-left:1px solid var(--line);padding:4px 0}em{display:block;height:12px;background:var(--bar);border-radius:0 4px 4px 0}
@media print,(forced-colors:active){em{background:none;border-bottom:5px solid currentColor}}
section{overflow:auto}table{border-collapse:collapse;width:100%}td,th{text-align:left;padding:8px;border-bottom:1px solid var(--line)}
summary{cursor:pointer;margin-top:24px}small{display:block}nav{margin:1em 0}</style>'''


def bars(title,pairs):
    values = []
    for label,value in pairs:
        if value not in (None,'') and isfinite(float(value)) and float(value)>=0:
            values.append((escape(str(label)),float(value)))
    if not values:
        return ''
    peak = max(v for _,v in values) or 1
    html = [f'<h2>{escape(title)}</h2>']
    for label,value in values:
        html.append(f'<div tabindex="0" class="row" title="{label} · {escape(title)}: {value:g}">'
                    f'<span>{label}</span><i><em style="width:{100*value/peak:.4f}%"></em></i><b>{value:.5g}</b></div>')
    return ''.join(html)


def trial(folder,label,record):
    row = dict(record,run=label,status=record.get('status','pending'))
    if not record and (folder/'isaac_result.json').is_file():
        info = read_json(folder/'isaac_result.json')
        if info.get('fault'):
            row['reason'] = info['fault']
            row['status'] = 'failed'
    path = folder/'raw_gt.jsonl'
    times,peaks = Counter(),{}
    last = None
    if path.is_file() and (folder/'isaac_result.json').is_file():
        with path.open() as stream:
            for line in stream:
                sample = json.loads(line)
                phase,stamp = sample['phase'],sample['stamp_ns']
                if last is not None:
                    times[phase] += (stamp-last)/1e9
                last = stamp
                if 'measured_vxyw' in sample:
                    speed = hypot(*sample['measured_vxyw'][:2])
                    peaks[phase] = max(peaks.get(phase,0),speed)
    row['detail'] = (bars(label+' · 各阶段时长 (仿真 s)',times.items())+
                     bars(label+' · 各阶段实测平移速度峰值 (m/s)',peaks.items()))
    return row


def read_trials(root,prefix=''):
    proof = read_json(root/'evaluation.json') if (root/'evaluation.json').is_file() else {}
    if (root/'fleet.json').is_file():
        from vehicle_core.fleet import members
        return [trial(root/name,prefix+name,proof.get('robots',{}).get(name,{})) for name in members(root)]
    return [trial(root,prefix+root.name,proof)]


def generate(root):
    html = [STYLE,f'<h1>测试复盘 · {escape(root.name)}</h1>']
    if (root/'halt.json').exists():
        html.append('<p>中止：'+escape(str(read_json(root/'halt.json').get('reason')))+'</p>')
    if (root/'results.csv').is_file():
        with (root/'results.csv').open(encoding='utf-8-sig',newline='') as stream:
            rows = list(csv.DictReader(stream))
        for row in rows:
            row.pop('detail',None)
        html.append('<nav><a href="results.html">逐趟结果与可用轨迹</a><a href="recommendation.html">选型依据</a></nav>')
        if (root/'screen.json').exists():
            html.append('地图预筛，不代表闭环通过。按车型统计候选次数，包含不同目标和重复项。')
            html.append(bars('地图预筛可行次数',Counter(r['model'] for r in rows if r['status']=='screened').items()))
        else:
            html.append('批测快照 · 等待容器完成汇总后重新打开。各项按记录显示，不据此跨任务排名。')
    elif (root/'mission.json').is_file():
        state = read_json(root/'mission.json')
        html.append(f"任务完成 {len(state['done'])} / {len(state['tasks'])} · 以下按轮次及车辆显示")
        rows = []
        for n,leg in enumerate(state['rounds'],1):
            folder = (root/leg['run']).resolve(strict=True)
            require(folder.parent==root.resolve(),'Invalid round directory')
            rows.extend(read_trials(folder,f'R{n} / '))
    elif (root/'dynamics.json').is_file():
        require((root/'bench_result.json').is_file(),'Waiting for PhysX / 等待回放结束')
        bench = read_json(root/'bench_result.json')
        rows = [dict(bench,run='PhysX')]
        html.append('仅为物理回放，不是导航验收。')
        for key,title in [('travel_m','行程 (m)'),('peak_tracking_error_m','跟踪误差峰值 (m)'),
                          ('peak_wheel_slip_m_s','轮滑速度峰值 (m/s)')]:
            if bench.get(key) is not None:
                html.append(f'<p>{title}：{float(bench[key]):.5g}</p>')
        peaks = Counter()
        if (root/'physx.jsonl').exists():
            with (root/'physx.jsonl').open() as stream:
                for line in stream:
                    sample = json.loads(line)
                    key = f"{int(sample['elapsed_s'])} s"
                    peaks[key] = max(peaks[key],1000*sample['error_m'])
        html.append(bars('每秒跟踪误差峰值 (mm)',peaks.items()))
    elif (root/'manifest.json').exists() or (root/'fleet.json').exists():
        rows = read_trials(root)
        if (root/'evaluation.json').exists():
            html.append('整趟验收：'+escape(str(read_json(root/'evaluation.json')['status'])))
    elif (root/'traffic.svg').is_file():
        return root/'traffic.svg'
    else:
        raise ValueError('Waiting for results / 请选择已生成结果的 RUN')
    html.append(bars('记录状态 · 次数',Counter(r['status'] for r in rows).items()))
    html.append('<small>pending / incomplete：待验收；screened：仅预筛；rejected：预筛排除。缺测项不画作 0。每图从 0 独立缩放，悬停查看值。</small>')
    for r in rows:
        r['label'] = ' · '.join(str(r[k]) for k in ('run','target','variant') if r.get(k))
    metrics = [('position_error_mm','终点位置误差 (mm)'),('shortest_yaw_error_deg','最短航向误差 (°)'),
               ('sim_s','仿真耗时 (s)'),('nav_align_s','导航对舵时间 (s)'),('nav_steer_brake_s','转舵制动时间 (s)'),
               ('nav_peak_wheel_request_pct','轮速峰值需求 (%)'),('fine_peak_turn_deg','精停转角峰值 (°)')]
    if len(rows)>60:
        html.append('<p>逐趟图仅显示前 60 条记录，完整数据见下表。</p>')
    for key,title in metrics:
        html.append(bars(title,((r['label'],r.get(key)) for r in rows[:60])))
    for r in rows:
        html.append(r.get('detail',''))
    html.append('<details open><summary>明细与诊断</summary><section><table><tr><th>记录</th><th>状态</th><th>原因</th>')
    columns = [(k,t) for k,t in metrics if any(r.get(k) not in ('',None) for r in rows)]
    html.extend('<th>'+t+'</th>' for _,t in columns)
    html.append('</tr>')
    for r in rows:
        reason = next((r.get(k) for k in ('reason','isaac_fault','ros_fault','fault') if r.get(k)), '')
        cells = [r['label'],r['status'],reason]+[r.get(k) for k,_ in columns]
        html.append('<tr>'+''.join('<td>'+escape(str(v if v not in ('',None) else '—'))+'</td>' for v in cells)+'</tr>')
    page = root/'dashboard.html'
    write_text(page,''.join(html)+'</table></section></details></html>')
    return page
