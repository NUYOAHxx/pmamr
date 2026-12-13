"""Offline independent runs. Never write into the input fixture."""
import csv
import hashlib
import heapq
import json
import math as m
import sys
from pathlib import Path

from core.config import load_manifest, ROOT
from core.kinematics import Kinematics
from preview.geometry import transform, swept_segment
from studio.drive import _distance
from .generate import clear
from .verify import inspect_scene, require, check_route

WAREHOUSE = ROOT / 'config/warehouse_01'
OFFLINE = WAREHOUSE / 'offline'
MAP_IMAGE = ROOT / 'assets/scenes/warehouse_01/warehouse.pgm'
AUDIT = ROOT / 'assets/external/carter-audit'
MODELS = ('diff','dual_steer','mecanum','omni4','carter')


def read(path):
    return json.loads(path.read_text())


def shift(p, yaw, offset):
    return (p[0]+offset*m.cos(yaw), p[1]+offset*m.sin(yaw))


def route(start, goal, boxes, solver, box):
    # A finite visibility graph. Carter endpoints use the axle, then undergo
    # full asymmetric sweep checks, including rotation about the axle.
    pad = .55 if solver is None else .15+max(m.hypot(*p) for p in box)
    inset = .91 if solver is None else pad+.11
    nodes = [goal]
    for name,(a,b,c,d) in boxes.items():
        if name.startswith('Rack'):
            nodes.extend((x,y) for x in (a-inset,c+inset) for y in (b-inset,d+inset)
                         if clear((x,y),(x,y),boxes,pad))
    queue = [(0.,start,[start])]
    visited = set()
    while queue:
        cost,p,path = heapq.heappop(queue)
        if p in visited:
            continue
        if p == goal:
            return path
        visited.add(p)
        for q in nodes:
            if q in visited or not clear(p,q,boxes,pad):
                continue
            weight = m.dist(p,q)
            if solver:
                rates,_ = solver.inverse((q[0]-p[0],q[1]-p[1],0.))
                weight = sum(map(abs,rates)) + .001*weight
            heapq.heappush(queue,(cost+weight,q,path+[q]))
    raise ValueError('visibility graph disconnected')


def run(goal, start, boxes, solver, box, offset, track):
    end = goal.center_pose
    path = route(shift((start.x_m,start.y_m),start.yaw_rad,-offset),
                 shift((end.x_m,end.y_m),end.yaw_rad,-offset),boxes,solver,box)
    polys = {k:[(a,b),(c,b),(c,d),(a,d)] for k,(a,b,c,d) in boxes.items()}
    radius = max(m.hypot(*p) for p in box)
    yaw = start.yaw_rad
    steer = solver.initial if solver else ()
    actions, trace = [], []

    def move(p,q,target):
        nonlocal yaw,steer
        turn = m.remainder(target-yaw,2*m.pi)
        length = m.dist(p,q)
        if length == 0 and abs(turn)<1e-12:
            return
        require(not (length and turn),'mixed primitive')
        n = max(1,m.ceil(abs(m.degrees(turn))/4))
        minimum = (m.inf,None)
        for i in range(n+1):
            a = yaw+turn*i/n
            xy = p if i==0 else q
            corners = transform((*xy,a),box)
            if i:
                cover = swept_segment(prev,corners,length,turn/n,radius)
                minimum = min(minimum,min((_distance(cover,v),k) for k,v in polys.items()))
            if i or not trace:
                trace.append((*shift(xy,a,offset),a))
            prev = corners
        dt = length/.25 if length else abs(turn)/.4
        vx,vy = (q[0]-p[0])/dt,(q[1]-p[1])/dt
        u,v,w = vx*m.cos(yaw)+vy*m.sin(yaw),vy*m.cos(yaw)-vx*m.sin(yaw),turn/dt
        if solver:
            rates,angles = solver.inverse((u,v,w),steer)
            wait = max((abs(a-b)/r for a,b,r in zip(angles,steer,solver.rates)),default=0.)
            require(all(abs(x)<=cap for x,cap in zip(rates,solver.caps)), 'wheel limit')
            extra = dict(wheel_radps=rates,steer_from_rad=steer,steer_rad=angles,
                         stopped_steering_s=wait)
            steer = angles
            recovered = solver.forward(rates,angles)
        else:
            # Linear rolling speeds, without guessing effective rolling radius.
            left,right = u-w*track/2,u+w*track/2
            extra = dict(left_right_mps=[left,right])
            recovered = ((left+right)/2,0.,(right-left)/track)
        err = m.dist(recovered,(u,v,w))
        require(err<1e-9,'inverse/forward mismatch')
        actions.append(dict(reference_start_m=p,reference_end_m=q,yaw_rad=yaw,turn_rad=turn,
                            twist=[u,v,w],nominal_s=dt,residual=err,covers=n,
                            clearance_lower_m=minimum[0],nearest=minimum[1],**extra))
        yaw = target

    for p,q in zip(path,path[1:]):
        if not solver:
            move(p,p,m.atan2(q[1]-p[1],q[0]-p[0]))
        move(p,q,yaw)
    move(path[-1],path[-1],end.yaw_rad)
    require(m.dist(trace[-1][:2],(end.x_m,end.y_m))<1e-9 and abs(m.remainder(trace[-1][2]-end.yaw_rad,2*m.pi))<1e-9,'endpoint')
    worst = min(actions,key=lambda a:a['clearance_lower_m'])
    straight = sum(m.dist(p,q) for p,q in zip(path,path[1:]))
    return dict(id=goal.id,x_m=end.x_m,y_m=end.y_m,yaw_deg=round(m.degrees(end.yaw_rad),8),
                length_m=straight+abs(offset)*sum(abs(a['turn_rad']) for a in actions),
                clearance_lower_m=worst['clearance_lower_m'],nearest=worst['nearest'],
                reference_length_m=straight,center_xy_yaw_rad=trace,actions=actions)


def main(out):
    require(Path.cwd()==ROOT and out.resolve().is_relative_to(ROOT/'runs'),'output directory')
    cfg = load_manifest('config/warehouse_01/diff.json')
    boxes,_,scene = inspect_scene(cfg.scene)
    hashes = read(OFFLINE/'verified.json')['sha256']
    audit = read(AUDIT/'carter-audit.json')
    car = read(AUDIT/'carter.json')
    hashes.update(car['hashes'])
    for file in (AUDIT/"carter.json",AUDIT/"carter-audit.json",OFFLINE/"verified.json"):
        hashes[str(file.relative_to(ROOT))] = hashlib.sha256(file.read_bytes()).hexdigest()
    for file,digest in hashes.items():
        require(hashlib.sha256(Path(file).read_bytes()).hexdigest()==digest,file)
    frames = [audit['jointFrames']['/nova_carter/joint_wheel_'+s] for s in ('left','right')]
    require(all(f['axis']==[0,1,0] and abs(f['origin_m'][0])<1e-7 for f in frames),'axes')
    track = frames[0]['origin_m'][1]-frames[1]['origin_m'][1]
    offset = (car['low'][0]+car['high'][0])/2000
    require(car['units']=='mm' and abs(offset+.223793)<1e-6,'Carter bounds')
    # A full planar swivel of each caster about its official mount.
    for side in ('left','right'):
        x,y,_ = audit['jointFrames']['/nova_carter/joint_swing_'+side]['origin_m']
        parts = [row for row in car['meshes'] if '/caster_' in row[0] and '_'+side+'/' in row[0]]
        require(len(parts)==2,'caster meshes')
        r = max(m.hypot(a[0]/1000-x,b[1]/1000-y)
                for row in parts for a in row[-2:] for b in row[-2:])
        require(x-r>=-.590 and abs(y)+r<=.251,'caster swivel bounds')
    fleet = {}
    start = cfg.mission.start.center_pose
    require((start.x_m,start.y_m,start.yaw_rad)==(1.4,1.4,0.) and len(cfg.mission.goals)==9,'mission')
    paths = read(OFFLINE/'paths.json')['center_paths_m']
    for name in MODELS:
        solver = None
        if name=='carter':
            box = [(x,y) for x in (-.590,.141) for y in (-.251,.251)]
        elif name!='diff':
            manifest = Path('config/fixture_'+name+'.json')
            vehicle = load_manifest(manifest).vehicle
            require(vehicle.drive==name,'drive')
            for file in (manifest,Path(read(manifest)['vehicle'])):
                hashes[str(file)] = hashlib.sha256(file.read_bytes()).hexdigest()
            solver = Kinematics(vehicle,cfg.limits)
            box = vehicle.footprint()
        rows = []
        for g in cfg.mission.goals:
            if name=='diff':
                r = check_route(cfg,g,paths[g.id],boxes,.15)
                r['reference_length_m'] = r['length_m']
            else:
                r = run(g,start,boxes,solver,box,offset if not solver else 0.,track)
            r.update(model=name,geometry='pass' if r['clearance_lower_m']>.15 else 'margin failed',
                     kinematics='linear only' if name=='carter' else 'ideal',
                     nav2='untested',feedback='untested',docking='untested')
            rows.append(r)
        fleet[name] = rows
        print(name,sum(r['length_m'] for r in rows),min(r['clearance_lower_m'] for r in rows),
              [r['id'] for r in rows if r['geometry']!='pass'])
    out.mkdir()
    (out/'evidence.json').write_text(json.dumps(dict(scene=scene,sha256=hashes,fleet=fleet,
        carter_track_m=track,carter_center_x_m=offset,carter_box_m=box),indent=2))
    with (out/'comparison.csv').open('w',newline='') as f:
        w = csv.DictWriter(f,'model id x_m y_m yaw_deg length_m reference_length_m clearance_lower_m nearest geometry kinematics nav2 feedback docking'.split(),extrasaction='ignore')
        w.writeheader()
        for rows in fleet.values():
            w.writerows(rows)


if __name__=='__main__':
    main(Path(sys.argv[1]))
