"""Deterministic warehouse, map, stratified poses and differential-drive paths."""
import argparse
import heapq
import json
import math
import random

from core.config import ROOT, load_manifest

W, H, RES = 20, 14, .05
START = (1.4, 1.4)
SEED = 20261213
MARGIN = .15


def obstacles():
    # Axes are map/world metres. Shelf bays include their whole storage volume.
    boxes = dict(South=(0,0,W,.2), North=(0,H-.2,W,H),
                 West=(0,.2,.2,H-.2), East=(W-.2,.2,W,H-.2))
    for j,(bottom,top) in enumerate(((2.3,6),(8,11.7))):
        for i,x in enumerate((3,6.5,10,13.5,17)):
            boxes[f'Rack_{j*5+i+1:02}'] = (x-.7,bottom,x+.7,top)
    return boxes


def geometry(boxes):
    """Yield id, minimum xyz, maximum xyz, sRGB, collision, guide."""
    yield 'Floor',(0,0,-.12),(W,H,0),'d8e0e6',True,False
    for name,(a,b,c,d) in boxes.items():
        if not name.startswith('Rack'):
            yield name,(a,b,0),(c,d,2.8),'93a9bc',True,False
            continue
        yield name,(a,b,0),(c,d,2.35),'445566',True,True
        for i,x in enumerate((a,c-.08)):
            for j,y in enumerate((b,(b+d)/2-.04,d-.08)):
                yield f'{name}_Post{i}{j}',(x,y,0),(x+.08,y+.08,2.35),'235170',False,False
        for level in range(3):
            z = .11+level*.76
            yield f'{name}_Shelf{level}',(a,b,z),(c,d,z+.095),'ec8139',False,False
            for k in range(4):
                y=b+.125+k*.89
                n=int(name[-2:])+level*3+k
                if n%7==0:
                    continue
                h=(.40,.51,.56)[n%3]
                color=('bc8c5e','d9ad77','8faaa9','d0a06a')[n%4]
                yield f'{name}_Load{level}{k}',(a+.12,y,z+.095),(c-.12,y+.74,z+.095+h),color,False,False
                yield f'{name}_Tape{level}{k}',(a+.12,y+.33,z+.095+h),(c-.12,y+.41,z+.098+h),'f0debc',False,False


def usd(boxes):
    out=['#usda 1.0','(','    defaultPrim = "Warehouse"','    metersPerUnit = 1',
         '    upAxis = "Z"',')','def Xform "Warehouse"','{']
    for name,lo,hi,color,solid,guide in geometry(boxes):
        attrs=' (prepend apiSchemas = ["PhysicsCollisionAPI"])' if solid else ''
        out.extend([f'    def Cube "{name}"{attrs}', '    {','        double size = 1',
                    '        float3[] extent = [(-0.5,-0.5,-0.5),(0.5,0.5,0.5)]'])
        if solid:
            out.append('        bool physics:collisionEnabled = true')
        if guide:
            out.append('        uniform token purpose = "guide"')
        rgb=tuple(round((v/255)**2.2,7) for v in bytes.fromhex(color))
        pos=tuple(round((x+y)/2,6) for x,y in zip(lo,hi))
        scale=tuple(round(y-x,6) for x,y in zip(lo,hi))
        out.extend([f'        color3f[] primvars:displayColor = [{rgb}]',
                    f'        double3 xformOp:translate = {pos}',
                    f'        double3 xformOp:scale = {scale}',
                    '        uniform token[] xformOpOrder = ["xformOp:translate","xformOp:scale"]','    }'])
    return '\n'.join(out+['}',''])


def map_bytes(boxes):
    w,h=round(W/RES),round(H/RES)
    pixels=bytearray([254])*(w*h)
    for box in boxes.values():
        a,b,c,d=(round(v/RES) for v in box)
        for y in range(b,d):
            k=(h-y-1)*w
            pixels[k+a:k+c]=bytes(c-a)
    return f'P5\n{w} {h}\n255\n'.encode()+pixels


def clear(p,q,boxes,pad):
    """Closed segment vs closed inflated boxes, including endpoints and tangencies."""
    for a,b,c,d in boxes.values():
        lo,hi=0.,1.
        for x,y,l,r in ((p[0],q[0],a-pad,c+pad),(p[1],q[1],b-pad,d+pad)):
            if x==y:
                if not l<=x<=r:
                    break
            else:
                u,v=sorted(((l-x)/(y-x),(r-x)/(y-x)))
                lo,hi=max(lo,u),min(hi,v)
                if lo>hi:
                    break
        else:
            return False
    return True


def routes(boxes,pad):
    # Visibility graph around the rack corners with extra tracking room.
    inset=pad+.11
    nodes=[START]
    for name,(a,b,c,d) in boxes.items():
        if name.startswith('Rack'):
            for x in (a-inset,c+inset):
                for y in (b-inset,d+inset):
                    if clear((x,y),(x,y),boxes,pad):
                        nodes.append((x,y))
    best={}
    queue=[(0.,START,[START])]
    while queue:
        length,p,path=heapq.heappop(queue)
        if p in best:
            continue
        best[p]=(length,path)
        for q in nodes:
            if q not in best and clear(p,q,boxes,pad):
                heapq.heappush(queue,(length+math.dist(p,q),q,path+[q]))
    return best


def sample(boxes,pad,seed):
    rng=random.Random(seed)
    graph=routes(boxes,pad)
    goals,paths=[],{}
    chosen=[START]
    for zone in range(9):
        for _ in range(5000):
            x=round((zone%3+rng.random())*W/3,2)
            y=round((zone//3+rng.random())*H/3,2)
            q=(x,y)
            if not clear(q,q,boxes,pad+.12) or min(math.dist(q,t) for t in chosen)<3.25:
                continue
            candidates=[(length+math.dist(p,q),path+[q]) for p,(length,path) in graph.items()
                        if clear(p,q,boxes,pad)]
            if not candidates:
                continue
            yaw=rng.randrange(-180,180,5)
            if any(g['yaw_deg']==yaw for g in goals):
                continue
            name=f'G{zone+1:02}'
            goals.append(dict(id=name,x_m=x,y_m=y,yaw_deg=yaw))
            chosen.append(q)
            paths[name]=min(candidates)[1]
            break
        else:
            raise ValueError(f'No connected goal in zone {zone+1} for seed {seed}')
    return goals,paths


def write(path,obj):
    path.write_text(json.dumps(obj,indent=2,allow_nan=False,ensure_ascii=False)+'\n',encoding='utf8')


def generate(out,seed=SEED,root=ROOT):
    folder=(root/out).resolve()
    if not folder.is_relative_to(root/'runs') or folder==root/'runs':
        raise ValueError('output must be a new directory inside runs/')
    prefix=folder.relative_to(root).as_posix()+'/'
    vehicle=load_manifest('config/fixture.json',root=root).vehicle
    radius=max(math.hypot(*p) for p in vehicle.footprint())
    boxes=obstacles()
    goals,paths=sample(boxes,radius+MARGIN,seed)
    folder.mkdir(parents=True,exist_ok=False)
    (folder/'warehouse.usda').write_text(usd(boxes),encoding='utf8')
    (folder/'warehouse.pgm').write_bytes(map_bytes(boxes))
    (folder/'warehouse.yaml').write_text(f'''image: warehouse.pgm
resolution: {RES}
origin: [0.0, 0.0, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
mode: "trinary"
''',encoding='utf8')
    start=dict(x_m=START[0],y_m=START[1],yaw_deg=0)
    write(folder/'mission.json',dict(dataset='fixture',mode='independent',start=start,goals=goals))
    write(folder/'scene.json',dict(dataset='fixture',usd=prefix+'warehouse.usda',
          map_yaml=prefix+'warehouse.yaml',map_pgm=prefix+'warehouse.pgm',ground_z_m=0,
          world_T_map=dict(x_m=0,y_m=0,yaw_deg=0),
          control_points=[dict(map_xy_m=p,world_xy_m=p) for p in ((0,0),(W,0),(0,H),(W,H))]))
    write(folder/'manifest.json',dict(schema_version=1,dataset='fixture',scene=prefix+'scene.json',
          mission=prefix+'mission.json',vehicle='config/vehicles/diff.json',profile='config/profile.json',
          limits='config/limits.json',seed=seed,run_id='warehouse_'+str(seed)))
    write(folder/'paths.json',dict(seed=seed,vehicle=vehicle.drive,radius_m=radius,
          extra_margin_m=MARGIN,center_paths_m=paths))
    load_manifest(prefix+'manifest.json',root=root)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--out',required=True)
    parser.add_argument('--seed',type=int,default=SEED)
    args=parser.parse_args()
    if args.seed<0:
        parser.error('seed must be non-negative')
    generate(args.out,args.seed)
