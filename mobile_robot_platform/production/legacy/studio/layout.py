"""Studio layout resolution. SI throughout, including caster swivel centres."""
from functools import lru_cache
from math import cos, sin, hypot
from sim.chassis import templates, wheel_layout

MODES = ('auto', 'fixed', 'custom')


def supports(drive, length, width, legacy=False):
    if drive not in ('diff', 'dual_steer'):
        return []
    x = .275 if drive == 'diff' else .250
    a, b = ((x*length/.810, .140*width/.510) if legacy else
            (x+(length-.810)/2, .140+(width-.510)/2))
    return [dict(x=i*a, y=j*b) for i in (1,-1) for j in (1,-1)
            if drive == 'diff' or i != j]


def resolve(p, base):
    mode = p.get('mode')
    if mode is None and 'mode' not in p and 'casters' not in p:
        return p
    if mode not in MODES:
        raise ValueError('尺寸模式无效')
    if mode != 'auto':
        if 'casters' not in p:
            raise ValueError('缺少随动支撑位置')
        return p
    dl, dw = p['length']-base['length'], p['width']-base['width']
    def shift(v, delta):
        return v + (delta/2 if v>0 else -delta/2) if v else 0.
    wheels = [dict(x=shift(w['x'],dl), y=shift(w['y'],dw), angle=w['angle'])
              for w in base['wheels']]
    return dict(p, wheels=wheels, casters=supports(p['drive'],p['length'],p['width']),
                track=base['track']+dw if base['track'] else None,
                wheelbase=base['wheelbase']+dl if base['wheelbase'] else None)


@lru_cache(128)
def bounds(drive, left, radius, width, angle):
    # Rotor cylinder swept over a revolution, plus all transformed mount vertices.
    _, key, _, scale = list(wheel_layout(drive,left,1,radius,width))[1]
    pts = [(u*scale[0],v*scale[1]) for vertices,_,_ in templates()[key].values()
           for u,v,_ in vertices]
    pts += [(i*radius,j*width/2) for i in (-1,1) for j in (-1,1)]
    if drive == 'dual_steer':
        r = max(hypot(x,y) for x,y in pts)
        return (-r,r,-r,r)
    c,s = cos(angle),sin(angle)
    x,y = zip(*[(c*u-s*v,s*u+c*v) for u,v in pts])
    return min(x),max(x),min(y),max(y)


def check_layout(p, base, casters):
    drive = p['drive']
    if p['height'] <= .265:
        raise ValueError('高度不足，车架及上装需高于 265 mm')
    # Keep the fork bridge above the tyre and the motor off the ground.
    if not .05 <= p['wheel_radius'] <= (.085 if drive=='dual_steer' else .095):
        raise ValueError('轮径超出支架净空范围（双舵 100–170，其余 100–190 mm）')
    if not .03 <= p['wheel_width'] <= .080:
        raise ValueError('轮宽超出轴座范围 30–80 mm')
    boxes, points = [], []
    def add(name,x,y,box):
        a,b,c,d = box
        a,b,c,d = x+a,x+b,y+c,y+d
        if max(-a,b)>p['length']/2+1e-9 or max(-c,d)>p['width']/2+1e-9:
            raise ValueError(name+'轮组、支架或回转空间越界，请增大外廓或内移轮位')
        for other,l,r,u,v in boxes:
            if min(b,r)>max(a,l) and min(d,v)>max(c,u):
                raise ValueError(name+'与'+other+'安装或回转包络干涉，请增大间距')
        boxes.append((name,a,b,c,d))
    for i,(w,ref) in enumerate(zip(p['wheels'],base['wheels'])):
        x,y = w['x'],w['y']
        if y*ref['y']<=0 or (ref['x'] and x*ref['x']<=0):
            raise ValueError('驱动轮应位于各自象限，检查长宽和支撑跨度')
        add('驱动轮'+str(i+1),x,y,bounds(drive,y>0,p['wheel_radius'],p['wheel_width'],w['angle']))
        points.append((x,y))
    refs = supports(drive,.81,.51)
    if not isinstance(casters,list) or len(casters)!=len(refs):
        raise ValueError('随动支撑数量错误')
    for i,(w,ref) in enumerate(zip(casters,refs)):
        if not isinstance(w,dict) or set(w)!={'x','y'} or any(
                type(w[k]) not in (float,int) or not -100<=w[k]<=100 or
                w[k]*ref[k]<=0 for k in ref):
            raise ValueError('随动支撑坐标无效，请保持对应象限')
        x,y = w['x'],w['y']
        add('脚轮'+str(i+1),x,y,(-.073,.073,-.073,.073))
        points.append((x-.024,y))
    # Origin strictly inside nominal contacts iff no closed semicircle contains all.
    if any(all(x*b-y*a>=-1e-10 for a,b in points) for x,y in points):
        raise ValueError('名义支撑多边形未包住车体中心，请调整轮位')
