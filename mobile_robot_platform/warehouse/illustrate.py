"""Draw a labelled occupancy map, independent paths and a USD-derived axonometric."""
import argparse
import json
import math
from functools import lru_cache
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from core.config import ROOT
from .fleet import MAP_IMAGE, OFFLINE, WAREHOUSE

ink='#153047'
gray='#4d677c'
teal='#00796e'
paper='#eff3f5'
gold='#bf521b'
colors=['#006f79','#2260a8','#945815','#90498c','#157254','#be4922','#4464ac','#8b5351','#056a85']


@lru_cache(None)
def font(n):
    return ImageFont.truetype(fontfile,n)


def label(d,xy,s,n=30,fill=ink,anchor='lm'):
    d.text(xy,s,font=font(n),fill=fill,anchor=anchor)


def page(title,sub,height):
    im=Image.new('RGB',(2400,height),paper)
    d=ImageDraw.Draw(im)
    label(d,(80,72),title,56)
    label(d,(80,145),sub,29,gray)
    label(d,(2320,72),'移动机器人  /  本地合成仓库',32,teal,'rm')
    label(d,(2320,145),f"差速单车     ·     种子 {data['seed']}",28,gray,'rm')
    return im,d


def grid(im,origin,scale):
    d=ImageDraw.Draw(im)
    def pt(x,y):
        return (round(origin[0]+x*scale),round(origin[1]+(14-y)*scale))
    d.rectangle([pt(0,14),pt(20,0)],fill='#fbfcfc')
    for x in range(1,20):
        d.line([pt(x,0),pt(x,14)],fill='#e6ebee',width=2)
    for y in range(1,14):
        d.line([pt(0,y),pt(20,y)],fill='#e6ebee',width=2)
    mask=pgm.resize((round(scale*20),round(scale*14)),Image.Resampling.NEAREST)
    im.paste('#314b61',(*origin,*pt(20,0)),mask)
    return pt


def pin(d,xy,r,text,yaw,color):
    x,y=xy
    a=-math.radians(yaw)
    def at(t,u):
        return (x+r*(t*math.cos(a)-u*math.sin(a)),y+r*(t*math.sin(a)+u*math.cos(a)))
    d.polygon([at(.6,-.76),at(1.82,0),at(.6,.76)],fill=color)
    d.ellipse([x-r,y-r,x+r,y+r],fill=color,outline='white',width=max(2,r//11))
    label(d,(x,y-1),text,round(r*1.12),'white','mm')


def plan():
    im,d=page('仓库地图与九个目标姿态','坐标单位为米，原点在左下角。箭头指向车头，偏航从 +X 逆时针计量。',1540)
    d.rounded_rectangle((68,208,1745,1430),25,'white')
    pt=grid(im,(148,265),77)
    for i in range(0,21,2):
        label(d,(pt(i,0)[0],1388),str(i),24,gray,'mm')
    for j in range(0,15,2):
        label(d,(114,pt(0,j)[1]),str(j),24,gray,'rm')
    label(d,(150,236),'Y ↑',23,gray)
    label(d,(1706,1358),'X →',22,gray)
    for i in range(10):
        label(d,pt(3+3.5*(i%5),4.15+5.7*(i//5)),f'R{i+1:02}',26,'#e0eaf2','mm')
    pin(d,pt(*start),33,'S',0,gold)
    d.rounded_rectangle((1780,208,2330,1430),25,'white')
    label(d,(1825,276),'坐标与航向',37)
    label(d,(1825,354),'点位',25,gray)
    for x,t in ((2055,'X'),(2160,'Y'),(2280,'偏航')):
        label(d,(x,354),t,25,gray,'rm')
    for i,r in enumerate([dict(x_m=start[0],y_m=start[1],yaw_deg=0)]+results):
        color=gold if not i else teal
        if i:
            pin(d,pt(r['x_m'],r['y_m']),32,str(i),r['yaw_deg'],color)
        y=428+75*i
        d.line((1825,y-37,2280,y-37),'#e1e9ed',2)
        label(d,(1825,y),r.get('id','S'),28,color)
        for x,t in ((2055,f"{r['x_m']:.2f}"),(2160,f"{r['y_m']:.2f}"),(2280,f"{r['yaw_deg']:.0f}°")):
            label(d,(x,y),t,28,ink,'rm')
    for i,(c,t) in enumerate([(gold,'公共起点'),(teal,'目标中心'),('#314b61','围墙与货架占用区')]):
        y=1210+i*69
        d.rounded_rectangle((1825,y-14,1853,y+14),7,c)
        label(d,(1870,y),t,28,gray)
    label(d,(80,1483),'20 × 14 m     /     400 × 280 像素     /     每格 0.05 m     /     地图与场景原点重合',28,gray)
    label(d,(2320,1483),'目标间最小距离 %.2f m'%data['min_goal_separation_m'],28,teal,'rm')
    im.save(root/'numbered-map.png')


def routes():
    im,d=page('从公共起点独立到达九个目标','每幅图均从 S 出发。折点处原地转向，终点按箭头方向停靠。净距为车身至障碍的保守下界。',2110)
    for i,r in enumerate(results):
        x,y=70+(i%3)*760,215+(i//3)*598
        d.rounded_rectangle((x,y,x+730,y+575),22,'white')
        label(d,(x+34,y+47),r['id'],35,colors[i])
        label(d,(x+695,y+47),f"路程 {r['length_m']:.2f} m     净距 ≥ {math.floor(1000*r['clearance_lower_m'])} mm",26,gray,'rm')
        pt=grid(im,(x+35,y+86),33)
        path=[pt(*p) for p in paths[r['id']]]
        d.line(path,fill=colors[i],width=7,joint='curve')
        for a,b in path[1:-1]:
            d.ellipse((a-5,b-5,a+5,b+5),'white',colors[i],2)
        pin(d,path[0],15,'S',0,gold)
        pin(d,path[-1],16,str(i+1),r['yaw_deg'],colors[i])
    label(d,(80,2045),'车体 810 × 510 × 650 mm     /     要求净距 150 mm     /     连续几何扫掠验证，不含导航与跟踪误差',29,gray)
    label(d,(2315,2045),'9 / 9  几何路径通过',31,teal,'rm')
    im.save(root/'paths.png')


def scene():
    im,d=page('仓库场景轴测图','读取 USD 可见几何。为看清内部，南墙和东墙仅在图中降至 0.14 m。',1770)
    # Orthographic z-buffer over the axis-aligned cube faces read back from USD.
    w,h=2400,1430
    depth=np.full((h,w),-np.inf)
    canvas=np.full((h,w,3),[239,243,245],dtype=np.uint8)
    az,el=.42,.75
    c,s=math.cos(az),math.sin(az)
    u,v=math.cos(el),math.sin(el)
    basis=np.array([[c,s,0],[s*v,-c*v,-u],[s*u,-c*u,v]])
    def project(p):
        return (np.array(p)-[10,7,.6])@basis.T*81+[w/2,h/2+35,0]
    def face(p,q,r,color):
        x,y,z=project(p)
        a,b,m=project(q)-[x,y,z]
        e,f,n=project(r)-[x,y,z]
        x0=max(0,int(x+min(0,a)+min(0,e)))
        y0=max(0,int(y+min(0,b)+min(0,f)))
        x1=min(w,int(x+max(0,a)+max(0,e))+2)
        y1=min(h,int(y+max(0,b)+max(0,f))+2)
        xx=np.arange(x0,x1)-x
        yy=np.arange(y0,y1)[:,None]-y
        A=(xx*f-yy*e)/(a*f-b*e)
        B=(a*yy-b*xx)/(a*f-b*e)
        Z=z+m*A+n*B
        region=depth[y0:y1,x0:x1]
        mask=(A>=0)&(B>=0)&(A<=1)&(B<=1)&(Z>=region)
        region[mask]=Z[mask]
        canvas[y0:y1,x0:x1][mask]=color
    def cube(lo,hi,color):
        a,b,k=lo
        x,y,z=hi
        rgb=np.array(color)
        face((a,b,z),(x,b,z),(a,y,z),rgb)
        face((x,b,k),(x,y,k),(x,b,z),rgb*.72)
        face((a,b,k),(x,b,k),(a,b,z),rgb*.84)
    for name,lo,hi,rgb in read('visible.json'):
        if name in ('South','East'):
            hi[2]=.14
        cube(lo,hi,rgb)
    for name,lo,hi,rgb in read('visible.json'):
        if name.endswith('_Shelf0'):
            a,b,_=lo
            x,y,_=hi
            face((a-.22,b-.22,.001),(x+.06,b-.22,.001),(a-.22,y+.06,.001),[184,197,208])
    im.paste(Image.fromarray(canvas),(0,170))
    d.line((80,1620,2320,1620),'#cbd6df',3)
    for i,(key,val) in enumerate([('场地','20 × 14 m'),('货架','2 排 × 5 组'),('纵向通道','最窄 2.10 m'),('中央横道','2.00 m')]):
        label(d,(85+580*i,1692),key,27,gray)
        label(d,(265+580*i,1692),val,34)
    im.save(root/'warehouse.png')


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--out',required=True)
    parser.add_argument('--input', help='Existing warehouse batch to redraw')
    parser.add_argument('--font',default='/System/Library/Fonts/Hiragino Sans GB.ttc')
    args=parser.parse_args()
    root=(ROOT/args.out).resolve()
    if not root.is_relative_to(ROOT/'runs'):
        parser.error('expected runs subdirectory')
    fontfile=args.font
    if args.input:
        batch = Path(args.input).resolve()
    elif (root / 'verified.json').is_file():
        batch = root
    else:
        batch = None
    source = batch if batch is not None else OFFLINE
    mission = batch / 'mission.json' if batch is not None else WAREHOUSE / 'mission.json'
    map_image = batch / 'warehouse.pgm' if batch is not None else MAP_IMAGE

    def read(file):
        return json.loads((source / file).read_text())
    data=read('verified.json')
    results=data['results']
    paths=read('paths.json')['center_paths_m']
    p=json.loads(mission.read_text())['start']
    start=p['x_m'],p['y_m']
    pgm=Image.open(map_image).point(lambda n:255 if n<128 else 0)
    root.mkdir(parents=True, exist_ok=True)
    plan()
    routes()
    scene()
    for name in ('numbered-map','paths','warehouse'):
        im=Image.open(root/(name+'.png'))
        im.thumbnail((1000,900))
        im.save(root/(name+'-small.png'))
