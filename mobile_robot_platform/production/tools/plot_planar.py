"""Render a standalone sampled planar trajectory comparison without ROS or matplotlib."""
import argparse
from html import escape
import json
import math
from pathlib import Path


def render(rows):
    if not rows or any(not r['samples'] for r in rows):
        raise ValueError('Each trace must have motion samples')
    ref = rows[0]
    if any(r[k] != ref[k] for r in rows for k in ('boxes', 'goal', 'scene')):
        raise ValueError('Compare only identical scenes and targets')
    height = 112+len(rows)*342
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1120 {height}" width="1120" height="{height}">',
           '<rect width="100%" height="100%" fill="#f4f6fa"/><g font-family="system-ui,sans-serif" fill="#17253a">']

    def text(x,y,label,size=14,color='#17253a'):
        svg.append(f'<text x="{x}" y="{y}" font-size="{size}" fill="{color}">{escape(label)}</text>')

    def line(points,color,dashed=False):
        coords = ' '.join(f'{x:.2f},{y:.2f}' for x,y in points)
        dash = ' stroke-dasharray="6 5"' if dashed else ''
        svg.append(f'<polyline points="{coords}" fill="none" stroke="{color}" stroke-width="2.5"{dash}/>')

    text(32,42,'二维导航试验 · '+str(ref['scene']),24)
    text(32,76,'虚线：规划路径　蓝色：模拟轨迹　圆环：目标位置　橙点：末帧（失败时不代表停稳）　右侧：末端输出速度',15)
    gx,gy,_ = ref['goal']
    points = [(0.,0.),(gx,gy)] + [(x,y) for r in rows for _,x,y,*_ in r['samples']]
    points += [p for r in rows for p in r['plan']]
    points += [(x,y) for a,b,c,d in ref['boxes'] for x,y in ((a,b),(c,d))]
    xs,ys = zip(*points, strict=True)
    scale = min(560/(max(xs)-min(xs)+.6),210/(max(ys)-min(ys)+.6))
    px = lambda x: 326+scale*(x-(max(xs)+min(xs))/2)
    duration = max(r['samples'][-1][0] for r in rows) or 1.
    for i,r in enumerate(rows):
        top = 98+i*342
        py = lambda y, top=top: top+174-scale*(y-(max(ys)+min(ys))/2)
        svg.append(f'<rect x="22" y="{top}" width="1076" height="326" rx="18" fill="white"/>')
        mode = '检查速度' if r['tuning'].get('goal_stopped') else '位置与朝向'
        text(48,top+34,f"{r['planner'].upper()} + {r['controller'].upper()}   /   {mode}",18)
        status = '未通过' if r['failures'] else '通过'
        text(645,top+34,f"{status}　末帧误差 {1000*r['final_error_m']:.1f} mm　航向 {math.degrees(r['yaw_error_rad']):.1f}°",16,
             '#b44228' if r['failures'] else '#14625d')
        for a,b,c,d in r['boxes']:
            svg.append(f'<rect x="{px(a)}" y="{py(d)}" width="{(c-a)*scale}" height="{(d-b)*scale}" fill="#c2cbd8"/>')
        line([(px(x),py(y)) for x,y in r['plan']], '#687084',True)
        line([(px(x),py(y)) for _,x,y,*_ in r['samples']], '#176ed1')
        svg.append(f'<circle cx="{px(gx)}" cy="{py(gy)}" r="9" stroke="#29394a" fill="none"/>')
        svg.append(f'<circle cx="{px(r["final_x"])}" cy="{py(r["final_y"])}" r="4" fill="#cf6129"/>')
        line([(650,top+190),(1060,top+190)], '#dde3ea')
        text(650,top+73,'线速度 m/s',14,'#176ed1')
        text(810,top+73,'角速度 rad/s',14,'#b35c20')
        for k,color in ((4,'#176ed1'),(5,'#b35c20')):
            line([(650+410*s[0]/duration,top+190-48*s[k]) for s in r['samples']],color)
        text(650,top+285,'0 s')
        text(1000,top+285,f'{duration:.1f} s')
        text(48,top+306, r['failures'][0][:100] if r['failures'] else f"动作返回后行驶 {r['coast_m']*1000:.1f} mm · 零速保持 {r['hold_s']:.2f} s")
    return '\n'.join(svg+['</g></svg>'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('files', nargs='+', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    content = render([json.loads(f.read_text()) for f in args.files])
    with args.output.open('x') as output:
        output.write(content)
