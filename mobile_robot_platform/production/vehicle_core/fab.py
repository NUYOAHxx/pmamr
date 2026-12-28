"""Three identical FAB machines. Geometry is in millimetres, yaw in degrees."""
import argparse
from dataclasses import dataclass
from functools import lru_cache
from io import BytesIO
from math import pi, cos, sin, radians, ceil, floor, hypot
from pathlib import Path

from vehicle_core.course import load_case, read_json, require, write_json, write_text
from vehicle_core.model import MODELS, MODEL, load_model
from vehicle_core.workbench import sized_vehicle, target_center

DEFAULT = Path(__file__).resolve().parents[1]/'configs/fab.example.json'
CELL = 10


@dataclass(frozen=True)
class Solid:
    group: str
    name: str
    x: float
    y: float
    w: float
    h: float
    yaw: float = 0
    round_tip: bool = False

    def raster(self, image, cell=CELL):
        # Mark every grid square with positive-area intersection, including diagonal edges.
        c,s = cos(radians(self.yaw)),sin(radians(self.yaw))
        a,b,r = self.w/2,self.h/2,cell/2
        dx,dy = abs(c)*a+abs(s)*b,abs(s)*a+abs(c)*b
        pad = r*(abs(c)+abs(s))
        pixels = image.load()
        for j in range(floor((self.y-dy)/cell),ceil((self.y+dy)/cell)):
            y = j*cell+r-self.y
            for i in range(floor((self.x-dx)/cell),ceil((self.x+dx)/cell)):
                x = i*cell+r-self.x
                if self.round_tip:
                    hit = hypot(max(0,abs(x)-r),max(0,abs(y)-r)) < a
                else:
                    hit = abs(x*c+y*s)<a+pad and abs(y*c-x*s)<b+pad
                if hit:
                    pixels[i, image.height-1-j] = 0

    def usd(self,top=2.):
        shape = 'Cylinder' if self.round_tip else 'Cube'
        scale = (1,1,1) if self.round_tip else (self.w/1000,self.h/1000,abs(top))
        extent = (self.w/2000,self.h/2000,abs(top)/2) if self.round_tip else (.5,.5,.5)
        attrs = (f'double radius = {self.w/2000}\n        double height = {abs(top)}\n        uniform token axis = "Z"'
                 if self.round_tip else 'double size = 1')
        color = {'Floor':(.54,.62,.67),'Walls':(.09,.24,.32)}.get(
            self.group,(.12,.52,.52) if self.round_tip else (.24,.37,.48))
        return f'''    def {shape} "{self.name}" (
        prepend apiSchemas = ["PhysicsCollisionAPI"]
    )
    {{
        {attrs}
        float3[] extent = [{tuple(-v for v in extent)}, {extent}]
        bool physics:collisionEnabled = true
        color3f[] primvars:displayColor = [{color}]
        double3 xformOp:translate = ({self.x/1000}, {self.y/1000}, {top/2})
        double xformOp:rotateZ = {self.yaw}
        double3 xformOp:scale = {scale}
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateZ", "xformOp:scale"]
    }}
'''

    def svg(self):
        if self.round_tip:
            return f'<circle cx="{self.x}" cy="{self.y}" r="{self.w/2}" fill="#188880"/>'
        return (f'<rect x="{-self.w/2}" y="{-self.h/2}" width="{self.w}" height="{self.h}" '
                f'transform="translate({self.x} {self.y}) rotate({self.yaw})" fill="#26445b"/>')


def layout(cfg):
    angle = cfg['opening_deg']
    require(type(angle) in (int,float) and 35<=angle<=80,'opening must be 35–80 degrees')
    length,width,palm,back,aisle,spacing,depth = (cfg[k+'_mm'] for k in
        ('claw_length','claw_width','palm_width','palm_depth','aisle','machine_spacing','along_claw'))
    require(all(type(v) is int and 100<=v<=6000 for v in (length,width,palm,back,aisle,spacing,depth)),
            'use 100–6000 mm dimensions')
    radius = width/2
    gap = cfg['front_gap_mm']
    require(type(gap) is int and 100 < gap <= 500,'invalid stand-off from claw')
    shaft = length-radius
    require(aisle>=2000 and spacing>=600 and palm>=width and back>=400 and
            depth+MODEL.width*500<shaft,
            'insufficient aisle, palm or straight claw length for the reference vehicle')
    extent = max(palm/2,shaft*sin(radians(angle))+radius)
    w = CELL*ceil((2000+6*extent+2*spacing)/CELL)
    y = aisle+length
    h = CELL*ceil((y+back+1000)/CELL)
    solids,targets = [],[]
    for i in range(3):
        group = f'NXP{i+1:02d}'
        x = w/2+(i-1)*(2*extent+spacing)
        solids.append(Solid(group,'Palm',x,y+back/2,palm,back))
        for j,theta in enumerate((-angle,0,angle)):
            dx,dy = shaft*sin(radians(theta)),-shaft*cos(radians(theta))
            solids.append(Solid(group,f'Claw{j}',x+dx/2,y+dy/2,width,shaft,theta))
            solids.append(Solid(group,f'Tip{j}',x+dx,y+dy,width,width,round_tip=True))
        for sign in (-1,1):
            # The two faces of a gap have distinct docking normals.
            for suffix,index,yaw in [('A',1+sign,pi/2-sign*(pi/2-radians(angle))),
                                     ('B',1,0. if sign<0 else pi)]:
                theta = radians((index-1)*angle)
                sx = x+depth*sin(theta)-radius*cos(yaw)
                sy = y-depth*cos(theta)-radius*sin(yaw)
                targets.append(dict(id=f'P{2*i+(1 if sign<0 else 2):02d}{suffix}',
                    machine_root=f'/FAB/{group}/Claw{index}',station_map=[sx/1000,sy/1000,yaw],
                    side='front',gap_mm=gap))
    solids.extend([Solid('Walls','West',50,h/2,100,h),Solid('Walls','East',w-50,h/2,100,h),
                   Solid('Walls','South',w/2,50,w-200,100),Solid('Walls','North',w/2,h-50,w-200,100)])
    return w,h,solids,targets


@lru_cache(maxsize=4)
def _raster_png(w, h, cell, boxes):
    """Cache only immutable synthetic pixels. Every geometric input is part of the key."""
    from PIL import Image
    image = Image.new('L', (ceil(w/cell), ceil(h/cell)), 254)
    for box in boxes:
        box.raster(image, cell)
    stream = BytesIO()
    image.save(stream, format='PNG')
    return stream.getvalue()


def write_scene(cfg,out,w,h,boxes,targets):
    """Author fresh metadata and USD even when the static raster is unchanged."""
    out.mkdir(parents=True,exist_ok=False)
    cell = cfg.get('grid_mm', CELL)
    boxes = tuple(boxes)
    usd = ['''#usda 1.0
(
    defaultPrim = "FAB"
    metersPerUnit = 1
    upAxis = "Z"
    timeCodesPerSecond = 60
)
def Xform "FAB"
{
    def PhysicsScene "Physics" {}
    def DomeLight "Ambient"
    {
        float inputs:intensity = 650
    }
''',Solid('Floor','Floor',w/2,h/2,w,h).usd(-.1)]
    start = [w/2000, cfg['aisle_mm']/2000, pi/2]
    def probe(x,y,root):
        return dict(map_xyz=[x,y,.3],half_extents_m=[.012]*3,expected_obstacle_root=root)
    probes = [probe(*start[:2],None)]
    roots = []
    for group in dict.fromkeys(box.group for box in boxes):
        roots.append('/FAB/'+group)
        usd.append(f'    def Xform "{group}"\n    {{\n')
        for box in boxes:
            if box.group != group:
                continue
            probes.append(probe(box.x/1000,box.y/1000,roots[-1]))
            usd.append(box.usd())
        usd.append('    }\n')
    anchors = []
    for name,x,y in [('A',.5,.5),('B',w/1000-.5,.5),('C',.5,h/1000-.5)]:
        anchors.append(dict(prim='/FAB/'+name,map_xy=[x,y]))
        usd.append(f'''    def Xform "{name}"
    {{
        double3 xformOp:translate = ({x},{y},0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}
''')
    write_text(out/'FAB.usda',''.join(usd)+'}\n')
    (out/'FAB.png').write_bytes(_raster_png(w, h, cell, boxes))
    write_text(out/'FAB.yaml',f'''image: FAB.png
mode: trinary
resolution: {cell/1000}
origin: [0, 0, 0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
''')
    coverage = dict(review='Synthetic FAB. All static solids rasterized and individually probed.',
                    floor_colliders=['/FAB/Floor'], obstacle_roots=roots,machine_roots=sorted({t['machine_root'] for t in targets}),
                    nonblocking_visual_roots=[],overlap_probes=probes,
                    ray_probe=dict(map_xy=[.5,.5],map_yaw=pi,hit_distance_m=[.39,.41],expected_obstacle_root='/FAB/Walls'))
    case = dict(mode='production',robot='robot01',vehicle=dict(model='differential'),low_rtf=True,
                navigation=dict(planner='navfn',controller='dwb'),usd='FAB.usda',map_source='site',
                map_yaml='FAB.yaml',map_image='FAB.png',floor_z_m=0.,floor_clearance_m=.01,
                physics_scene_prim='/FAB/Physics',map_from_world=[0,0,0],registration_anchors=anchors,
                clearance_m=dict(static=.10,vehicle=.05),coverage=coverage,start_center_map=start,
                goal_center_map=target_center(MODEL,targets[0]))
    return case


def build(cfg, out):
    w,h,boxes,targets = layout(cfg)
    variants = []
    for name in MODELS:
        for size in cfg['sizes_mm']:
            vehicle = dict(model=name)
            sized_vehicle(vehicle,size)
            variants.append(dict(id=name+'_'+'x'.join(map(str,size)),vehicle=vehicle,dimensions_mm=size,linked=True))
    require(variants and len({v['id'] for v in variants})==len(variants),'empty or duplicate sizes')
    case = write_scene(cfg,out,w,h,boxes,targets)
    start = case['start_center_map']
    write_json(out/'layout.json', cfg)
    write_json(out/'course.json',case)
    for filename,subset in [('six.json',targets[::2]),('faces.json',targets)]:
        write_json(out/filename,dict(entry_distance_m=.25,adaptive_entry=True,course='course.json',
            variants=[dict(id='front_drive',vehicle=case['vehicle'])],targets=subset))
    write_json(out/'sizes.json',dict(entry_distance_m=.25,adaptive_entry=True,course='course.json',variants=variants,targets=targets))
    write_json(out/'scan.json',dict(entry_distance_m=.25,adaptive_entry=True,course='course.json',
        scan=dict(models=list(MODELS),length_mm=[840,950,35],width_mm=[510,670,40],
                  height_mm=[612,612,1]),targets=targets))
    case = load_case(out/'course.json')
    preview(out,cfg,w,h,boxes,targets,start,variants,case)


def preview(out,cfg,w,h,boxes,targets,start,variants,case):
    rows = ['variant,target,rod,width_mm,length_mm,yaw_deg,forward_gap_mm,opposite_wall_mm,staging_opposite_mm']
    angle = radians(cfg['opening_deg'])
    radius = cfg['claw_width_mm']/2
    for v in variants:
        m = load_model(sized_vehicle(v['vehicle'],v['dimensions_mm']))
        a,b,c,d = m.envelope
        length,width = (c-a)*1000,(d-b)*1000
        for t in targets:
            gap = t['gap_mm']
            opposite = (cfg['along_claw_mm']-width/2)*sin(angle)-(radius+gap+length)*cos(angle)-radius
            staging = opposite-250*cos(angle)
            rows.append(f"{v['id']},{t['id']},{t['machine_root']},{width:.2f},{length:.2f},{t['station_map'][2]*180/pi:.2f},{gap},{opposite:.2f},{staging:.2f}")
    write_text(out/'fit.csv','\n'.join(rows)+'\n')
    for label,subset in [('A',targets[::2]),('B',targets[1::2])]:
        draw_plan(out,w,h,boxes,subset,start,label,case)


def draw_plan(out,w,h,boxes,targets,start,label,case):
    from vehicle_core.course import FINE_CAPTURE_M
    from vehicle_core.model import Pose
    from vehicle_core.slot import entry, search, departure
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h+750}" font-family="sans-serif" text-anchor="middle">',
           '<rect width="100%" height="100%" fill="#f1f5f9"/>',
           f'<text x="{w/2}" y="495" font-size="340" fill="#14334a">FAB   /   NXP     •     3 × 2     /     FACE {label}</text>',
           f'<g transform="translate(0 {h+750}) scale(1 -1)">']
    svg.extend(box.svg() for box in boxes)
    svg.append('</g>')
    for box in boxes:
        if box.name=='Palm':
            svg.append(f'<text x="{box.x}" y="{h+750-box.y+85}" font-size="250" fill="white">{box.group}</text>')
    for t in targets:
        x,y,yaw = target_center(MODEL,t)
        goal = Pose(x,y,yaw)
        try:
            plan = search(case.grid,MODEL,goal,.25,case.settings['clearance_m']['static'],case.start,FINE_CAPTURE_M)
        except ValueError:
            plan = None
        if plan:
            gate = entry(goal,plan['back_m'],plan['lateral_m'])
            pivot, end = departure(MODEL,gate,plan['turn_rad'])
            svg.append(f'<g transform="translate({1000*end.x} {h+750-1000*end.y:.8f}) rotate({90-end.yaw*180/pi})">'
                       '<rect x="-255" y="-420" width="510" height="840" fill="#d1f5eb" stroke="#14746d" '
                       'stroke-width="13" stroke-dasharray="35 22"/>'
                       '<path d="M0 -840V230l-75 -95m75 95l75 -95" fill="none" stroke="#14746d" stroke-width="24"/></g>')
        x,y = 1000*x,h+750-1000*y
        ax,ay,_ = t['station_map']
        svg.append(f'<g transform="translate({x} {y}) rotate({90-yaw*180/pi})">'
                   f'<path d="M0 420v{plan["back_m"]*1000 if plan else 0}" stroke="#188880" stroke-width="22" stroke-dasharray="42 22"/>'
                   '<rect x="-255" y="-420" width="510" height="840" rx="40" fill="#ffcd69"/>'
                   '<path d="M-200 -120h400" stroke="#76380a" stroke-width="44"/>'
                   '<path d="M0 -350l-100 130h200Z" fill="#76380a"/>'
                   f'<text y="160" font-size="155">{t["id"]}</text></g>'
                   f'<circle cx="{1000*ax}" cy="{h+750-1000*ay}" r="32" fill="#e56040"/>')
    x,y = start[0]*1000,h+750-start[1]*1000
    svg.append(f'<circle cx="{x}" cy="{y}" r="160" fill="#167873"/>'
               f'<text x="{x}" y="{y+530}" font-size="240">START</text></svg>')
    write_text(out/('plan.svg' if label=='A' else 'middle.svg'),'\n'.join(svg))


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--config',type=Path,default=DEFAULT)
    cli.add_argument('--out',type=Path,required=True)
    args = cli.parse_args()
    build(read_json(args.config),args.out)
