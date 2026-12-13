"""Read back USD colliders and independently check the map and swept rectangles."""
import argparse
import csv
import hashlib
import json
import math

from core.config import ROOT, load_manifest
from core.kinematics import Kinematics
from preview.geometry import transform, swept_segment
from studio.drive import _distance
from .generate import write


def require(condition, message):
    if not condition:
        raise ValueError(message)


def inspect_scene(scene):
    from pxr import Usd, UsdGeom, UsdPhysics
    import numpy as np
    stage=Usd.Stage.Open(str(scene.usd))
    require(not stage.GetCompositionErrors() and UsdGeom.GetStageMetersPerUnit(stage)==1
            and UsdGeom.GetStageUpAxis(stage)=='Z','scene composition or units')
    cache=UsdGeom.BBoxCache(Usd.TimeCode.Default(),['default','guide'])
    boxes={}
    visuals=[]
    for prim in stage.Traverse():
        if prim==stage.GetDefaultPrim():
            continue
        require(prim.IsA(UsdGeom.Cube),'unexpected non-cube obstacle')
        name=prim.GetName()
        bounds=cache.ComputeWorldBound(prim).ComputeAlignedRange()
        lo,hi=list(bounds.GetMin()),list(bounds.GetMax())
        cube=UsdGeom.Cube(prim)
        if cube.ComputePurpose()!='guide':
            color=[round(c**(1/2.2)*255) for c in cube.GetDisplayColorAttr().Get()[0]]
            visuals.append([name,lo,hi,color])
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            require(UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get(),'disabled collider')
            boxes[name]=(lo,hi)
    floor=boxes.pop('Floor')
    require(abs(floor[1][2])<1e-8 and scene.ground_z_m==0,'floor height')
    require(len(boxes)==14 and all(lo[2]<=1e-7 and hi[2]>=.65 for lo,hi in boxes.values()),
            'incomplete walls or rack volumes')
    for name,lo,hi,_ in visuals:
        if name=='Floor':
            continue
        key='_'.join(name.split('_')[:2])
        low,high=boxes[key]
        require(all(l-1e-7<=a<b<=r+1e-7 for l,a,b,r in zip(low,lo,hi,high)),name+' outside collider')
    rects={k:(lo[0],lo[1],hi[0],hi[1]) for k,(lo,hi) in boxes.items()}
    w,h=scene.width,scene.height
    require(scene.origin.x_m==scene.origin.y_m==scene.origin.yaw_rad==0 and
            scene.world_T_map.x_m==scene.world_T_map.y_m==scene.world_T_map.yaw_rad==0,
            'expected identity registration')
    require(np.allclose(floor[1][:2],[w*scene.resolution_m,h*scene.resolution_m])
            and np.allclose(floor[0][:2],[0,0]),'map bounds')
    x=(np.arange(w)+.5)*scene.resolution_m
    y=(h-.5-np.arange(h)[:,None])*scene.resolution_m
    mask=np.zeros((h,w),bool)
    for a,b,c,d in rects.values():
        require(all(abs(v/scene.resolution_m-round(v/scene.resolution_m))<1e-6 for v in (a,b,c,d)),
                'collider edge is not aligned to raster')
        mask|=(x>a)&(x<c)&(y>b)&(y<d)
    pixels=np.frombuffer(scene.map_pgm.read_bytes()[-w*h:],dtype=np.uint8).reshape(h,w)
    require(not scene.negate and np.array_equal(pixels,np.where(mask,0,254)),'PGM mismatch')
    return rects,visuals,dict(collision_boxes=len(boxes),visible_boxes=len(visuals),
             checked_pixels=w*h,occupied_pixels=int(mask.sum()),mismatches=0)


def check_route(cfg,goal,route,rects,margin):
    start=cfg.mission.start.center_pose
    end=goal.center_pose
    require(len(route)>=2 and route[0]==[start.x_m,start.y_m]
            and route[-1]==[end.x_m,end.y_m],'wrong endpoints')
    vehicle=cfg.vehicle
    box=vehicle.footprint()
    radius=max(math.hypot(*q) for q in box)
    solver=Kinematics(vehicle,cfg.limits)
    polygons={k:[(a,b),(c,b),(c,d),(a,d)] for k,(a,b,c,d) in rects.items()}
    actions=[]
    def primitive(p,q,yaw,turn):
        travel=math.dist(p,q)
        count=max(1,math.ceil(abs(turn)/math.radians(5)))
        first=transform((*p,yaw),box)
        minimum=(math.inf,None)
        for i in range(1,count+1):
            # Turns are stationary and translations always use one exact hull.
            last=transform((*q,yaw+turn*i/count),box)
            cover=swept_segment(first,last,travel,turn/count,radius)
            minimum=min(minimum,min((_distance(cover,poly),k) for k,poly in polygons.items()))
            first=last
        require(minimum[0]>margin,f'{goal.id}: insufficient swept clearance {minimum}')
        twist=(.25,0.,0.) if travel else (0.,0.,math.copysign(.4,turn))
        speeds,steer=solver.inverse(twist)
        require(math.dist(solver.forward(speeds,steer),twist)<1e-9 and
                all(abs(w)<=wheel.drive_max_radps for w,wheel in zip(speeds,vehicle.wheels)),
                'infeasible differential motion')
        actions.append(dict(start_m=p,end_m=q,heading_deg=math.degrees(yaw),
                            turn_deg=math.degrees(turn),distance_m=travel,
                            clearance_lower_m=minimum[0],nearest=minimum[1],covers=count))
    yaw=start.yaw_rad
    def rotate(point,target):
        nonlocal yaw
        turn=math.atan2(math.sin(target-yaw),math.cos(target-yaw))
        if abs(turn)>1e-12:
            primitive(point,point,yaw,turn)
        yaw=target
    for p,q in zip(route,route[1:]):
        require(math.dist(p,q)>0,'duplicate waypoint')
        rotate(p,math.atan2(q[1]-p[1],q[0]-p[0]))
        primitive(p,q,yaw,0.)
    rotate(route[-1],end.yaw_rad)
    worst=min(actions,key=lambda a:a['clearance_lower_m'])
    return dict(id=goal.id,x_m=end.x_m,y_m=end.y_m,yaw_deg=round(math.degrees(yaw),8),
                length_m=sum(a['distance_m'] for a in actions),
                clearance_lower_m=worst['clearance_lower_m'],nearest=worst['nearest'],
                actions=actions)


def verify(folder):
    root=(ROOT/folder).resolve()
    require(root.is_relative_to(ROOT/'runs'),'expected runs subdirectory')
    cfg=load_manifest((root/'manifest.json').relative_to(ROOT))
    data=json.loads((root/'paths.json').read_text())
    require(cfg.dataset=='fixture' and cfg.vehicle.drive==data['vehicle']=='diff'
            and cfg.seed==data['seed'] and data['extra_margin_m']==.15,'wrong fixture')
    require(cfg.vehicle.base_T_center.x_m==cfg.vehicle.base_T_center.y_m==
            cfg.vehicle.base_T_center.yaw_rad==0,'expected centered base')
    rects,visuals,summary=inspect_scene(cfg.scene)
    results=[check_route(cfg,g,data['center_paths_m'][g.id],rects,data['extra_margin_m'])
             for g in cfg.mission.goals]
    points=[(r['x_m'],r['y_m']) for r in results]
    separation=min(math.dist(p,q) for i,p in enumerate(points) for q in points[:i])
    require(separation>=3.25 and len({(int(x*3/20),int(y*3/14)) for x,y in points})==9,'poor spread')
    files=['warehouse.usda','warehouse.yaml','warehouse.pgm','manifest.json','scene.json',
           'mission.json','paths.json']
    files=[root/f for f in files]+[ROOT/'config'/s for s in ('vehicles/diff.json','profile.json','limits.json')]
    write(root/'verified.json',dict(dataset='fixture',scope='offline_geometry',seed=cfg.seed,
          scene=summary,min_goal_separation_m=separation,results=results,
          sha256={str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in files}))
    write(root/'visible.json',visuals)
    with (root/'coordinates.csv').open('w',encoding='utf-8-sig',newline='') as fp:
        out=csv.writer(fp)
        out.writerow(['id','x_m','y_m','yaw_deg','path_m','clearance_lower_m','nearest'])
        start=cfg.mission.start.center_pose
        out.writerow(['S',start.x_m,start.y_m,math.degrees(start.yaw_rad),'','',''])
        for r in results:
            out.writerow([r[k] for k in ('id','x_m','y_m','yaw_deg','length_m','clearance_lower_m','nearest')])
    print(summary,'verified',len(results),'minimum goal separation',separation)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--out',required=True)
    verify(parser.parse_args().out)
