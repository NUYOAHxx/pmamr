"""Render the stored center paths, without recomputing any route."""
import sys
import math
from pathlib import Path
from PIL import Image, ImageDraw
from .fleet import MAP_IMAGE, read
from . import illustrate as art
from .illustrate import grid, label, ink, gray, paper, pin

names = ['左右差速','双舵轮','麦克纳姆','四角 45° 全向','Nova Carter']
colors = ['#4f6578','#006e68','#1d60ae','#80458d','#b34a1c']
out = Path(sys.argv[1])
data = read(out/'evidence.json')['fleet']
art.fontfile = sys.argv[2] if len(sys.argv)>2 else '/System/Library/Fonts/Hiragino Sans GB.ttc'
art.pgm = Image.open(MAP_IMAGE).point(lambda n:255 if n<128 else 0)


def header(title,sub,color):
    im = Image.new('RGB',(3600,3150),paper)
    d = ImageDraw.Draw(im)
    d.rectangle((75,64,91,205),fill=color)
    label(d,(130,100),title,76)
    label(d,(130,192),sub,40,gray)
    label(d,(3510,100),'WAREHOUSE   /   01',50,color,'rm')
    label(d,(3510,192),'离线几何验证    ·    未运行 Nav2',39,gray,'rm')
    return im,d


for i,(model,rows) in enumerate(data.items()):
    if not i:
        continue
    color = colors[i]
    sub = '中心走弧线，灰线为驱动轴中点路径。轮速按轮缘线速度计。' if i==4 else '车身朝东平移，到点再转向。箭头表示起终姿态。'
    im,d = header(names[i]+'    /    九条独立中心路径',sub,color)
    for j,r in enumerate(rows):
        x,y = 72+j%3*1160,280+j//3*935
        d.rounded_rectangle((x,y,x+1135,y+912),20,fill='white')
        label(d,(x+42,y+55),r['id'],47,color)
        label(d,(x+1090,y+55),f"{r['length_m']:.2f} m     净距 ≥ {int(r['clearance_lower_m']*1000)} mm     {r['yaw_deg']:+.0f}°",39,ink,'rm')
        pt = grid(im,(x+47,y+106),52)
        actions = r['actions']
        if i==4:
            d.line([pt(*a['reference_start_m']) for a in actions]+[pt(*actions[-1]['reference_end_m'])],fill='#929ca6',width=4)
        pts = [pt(a,b) for a,b,_ in r['center_xy_yaw_rad']]
        d.line(pts,fill='white',width=14)
        d.line(pts,fill=color,width=9)
        pin(d,pts[0],22,'S',0,ink)
        pin(d,pts[-1],22,str(j+1),r['yaw_deg'],color)
        peak = max(abs(w) for a in actions for w in a['left_right_mps' if i==4 else 'wheel_radps'])
        note = f'峰值轮缘速度  {peak:.3f} m/s' if i==4 else f'峰值轮速  {peak:.3f} rad/s'
        if i==1:
            note += f"     停车调舵  {sum(a['stopped_steering_s'] for a in actions):.2f} s"
        label(d,(x+47,y+872),note,33,gray)
        label(d,(x+1087,y+872),f"({r['x_m']:.2f}, {r['y_m']:.2f}) m",33,gray,'rm')
    label(d,(80,3100),'网格 1 m     /     S (1.40, 1.40, 0°)     /     净距为连续外廓扫掠下界     /     速度来自理想运动学，未测控制与停靠',36,gray)
    im.save(out/(model+'.png'))
    im.thumbnail((920,820))
    im.save(out/(model+'-small.png'))

im,d = header('五车对照    /    中心里程与净距下界','每格上行为中心路程（m），下行为净距下界（mm，向下取整）。每次从 S 独立出发。',colors[1])
for i,rows in enumerate(data.values()):
    x = 710+625*i
    label(d,(x,380),names[i],56,colors[i],'mm')
    for j,r in enumerate(rows):
        y = 570+228*j
        if i==0:
            label(d,(110,y-30),r['id'],55)
            label(d,(110,y+45),f"{r['yaw_deg']:+.0f}°",42,gray)
        d.rounded_rectangle((x-296,y-105,x+296,y+105),20,fill='white')
        label(d,(x,y-37),f"{r['length_m']:.2f}",64,colors[i],'mm')
        label(d,(x,y+47),f"≥ {int(r['clearance_lower_m']*1000)}",44,gray,'mm')
    label(d,(x,2700),f"{sum(r['length_m'] for r in rows):.2f} m",58,colors[i],'mm')
label(d,(110,2700),'合计',53)
label(d,(110,2890),'五车各 9 条路径的净距下界均超过 150 mm。三款全向移动底盘的中心路径重合，轮速与转向约束不同。',48)
label(d,(110,3010),'Carter 按官方轴位和偏心外廓计算，计入中心转弯弧长。仅验证轮缘线速度关系，未验证驱动限值或实际到达率。',44,gray)
im.save(out/'comparison.png')
