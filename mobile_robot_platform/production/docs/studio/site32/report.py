"""Build a self-contained inspection table from the two versioned site32 CSVs."""
import argparse
import csv
from html import escape
from math import degrees
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def read(name):
    with (ROOT/name).open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f))


def number(value):
    return f'{float(value):.6f}' if value else '—'


def criteria(row, key):
    return f"{float(row[key+'_xy_m'])*1000:g} mm / {degrees(float(row[key+'_yaw_rad'])):.5g}°"


def table(title, headers, rows):
    body = ''.join('<tr>'+''.join('<td>'+escape(str(cell) or '—')+'</td>' for cell in row)+'</tr>' for row in rows)
    return f'<section><h2>{title} <output></output></h2><div><table><thead><tr>'+''.join(
        '<th>'+escape(k)+'</th>' for k in headers.split())+'</tr></thead><tbody>'+body+'</tbody></table></div></section>'


def render():
    presets = read('presets.csv')
    routes = read('routes.csv')
    if len(presets) != 49 or len(routes) != 184:
        raise ValueError('记录数不完整')
    return """<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>到位验收与固定工位复测 · site32</title>
<style>
body{font:15px/1.6 system-ui;color:#173344;background:#f4f7fa;margin:3vw}
h1{font-size:clamp(21px,3vw,32px)}h2{font-size:18px}output{color:#187263}
div{max-height:56vh;overflow:auto;border:1px solid #cfdae0;border-radius:8px}
table{background:white;width:100%;border-spacing:0;font-size:13px;white-space:nowrap;font-variant-numeric:tabular-nums}
td,th{padding:8px 12px;border-bottom:1px solid #edf1f3;text-align:left}
th{position:sticky;top:0;color:white;background:#204356}tr:hover{background:#ecf7fc}
td:last-child{white-space:normal;min-width:190px;overflow-wrap:anywhere}
input{font:inherit;padding:6px 10px;width:min(90%,36em);border:1px solid #9ab0bf;border-radius:6px}
</style>
<h1>到位验收与固定工位复测</h1>
<p>fab_map_true · 二维理想仿真。普通单点关闭精停按 1 mm / 1°。平台精停按 0.01 mm / 0.01°。
均要求连续停稳至少 0.5 秒、静态净距至少 100 mm。导航交接允许进入下一阶段，不能代替最终验收。</p>
<label>筛选两表 <input type="search" placeholder="输入车型、插件、批次或失败码，可用空格组合"></label>
""" + table('单点预设生成值 · 非到达成绩', '车型 规划器 控制器 默认精停 平台末段 关闭后验收 开启后导航交接 开启后验收 FollowPath插件', (
        [r['model'], r['planner'], r['controller'], '开' if r['point_precision']=='1' else '关',
         r['point_terminal'], criteria(r,'point_off_final'), criteria(r,'point_on_checker'),
         criteria(r,'point_on_final'), r['point_follow_plugin']] for r in presets)) + """
<p>固定工位全部开启精停。final32 为定版制动复测，mppi32 为中间版，warning32 为诊断，bends32 含实验改线。
误差取自所列位姿，失败时可能还在导航途中。原始数据见 routes.csv。</p>
""" + table('连续巡回 · 每批八站', '系列 批次 规划器 控制器 次序 工位 进场 结果 位姿 中心mm 航向° Nav2动作 近点接管 精停通过 心跳ms 失败或中止原因', (
        [r['series'], r['batch'], r['planner'], r['controller'], r['visit'], r['station'], r['incoming'],
         r['outcome'], r['pose_source'], number(r['center_mm']), number(r['yaw_deg']), r['nav2'],
         r['handoff'], r['precision_passed'], number(r['max_gap_ms']), r['warning']+' '+r['failure'] if r['failure'] else '']
        for r in routes)) + """
<script>
const input=document.querySelector('input');
function filter(){
 const words=input.value.trim().toLowerCase().split(/\\s+/);
 for(const section of document.querySelectorAll('section')){
  const rows=section.querySelectorAll('tbody tr');
  let n=0;
  for(const row of rows){
   const value=Array.from(row.cells,c=>c.textContent).join(' ').toLowerCase();
   row.hidden=!words.every(w=>value.includes(w));
   if(!row.hidden)n++;
  }
  section.querySelector('output').value=n+' / '+rows.length;
 }
}
input.addEventListener('input',filter);filter();
</script></html>
"""


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--write', action='store_true')
    out = ROOT/'report.html'
    data = render().encode()
    if parser.parse_args().write:
        out.write_bytes(data)
    if out.read_bytes() != data:
        raise SystemExit('报告与原表不一致')
