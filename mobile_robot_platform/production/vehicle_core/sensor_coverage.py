"""Geometric self-occlusion and directional test targets, not certified detection ranges."""
from functools import lru_cache
from math import cos, sin, radians, atan2, degrees, hypot, tan
from vehicle_core.sensor_mount import layout, body_boxes, optical_bay, parts
from vehicle_core.perception import SCAN_RANGE_MAX, SCAN_RANGE_MIN


def _hit(origin, direction, box):
    near, far = 0., float('inf')
    for p, v, lo, hi in zip(origin, direction, box[:3], box[3:], strict=True):
        if abs(v)<1e-10:
            if p<lo or p>hi:
                return False
        else:
            a,b = (lo-p)/v,(hi-p)/v
            near,far = max(near,min(a,b)),min(far,max(a,b))
            if near>far:
                return False
    return far>1e-8


def _boxes(m):
    x,y = m.center_x,m.center_y
    for key,box in body_boxes(m):
        # Extend the lowest slab conservatively down to the ground for ray tests.
        if key=='Underframe' or (key=='Geometry' and not (m.design.low_front or m.design.low_rear)):
            box = (*box[:2],0,*box[3:])
        yield '裙边' if key.startswith('Skirt') else '车身',box
    if m.payload:
        l,w,h,dx,dy = m.payload
        yield '载荷',(x+dx-l/2,y+dy-w/2,m.height,x+dx+l/2,y+dy+w/2,m.height+h)
    for wheel in m.wheels:
        a,b,c,d = wheel.bounds()
        yield '轮组',(a,b,0,c,d,2*wheel.radius)
    rig=layout(m)
    bay = optical_bay(m)
    if bay:
        # Project the actual support posts, camera bodies and flat ports onto
        # the scan plane. AABBs conservatively include their corner radii.
        for p in parts(m):
            x,y,z = p.position
            if not bay[0] <= z <= bay[1]:
                continue
            l,w,h = p.size
            if p.name.endswith('Lens'):
                if p.name.startswith(('SensorLeft','SensorRight')):
                    w,h = h,w
                else:
                    l,h = h,l
            elif p.cylinder:  # Roof head and cap leave the beam plane open.
                continue
            label = '支柱' if p.name.startswith('SensorPost') else '相机'
            yield label,(x-l/2,y-w/2,z-h/2,x+l/2,y+w/2,z+h/2)
        return
    if rig and rig['mount']:
        x,y,z=rig['mount']
        yield '支架',(x-.015,y-.018,z,x+.015,y+.018,rig['height_m']-.054 if rig['lidar'] else rig['height_m'])
    if rig:
        for cam in rig['cameras']:
            x,y,z=cam['origin']
            u,v=cos(radians(cam['yaw_deg'])),sin(radians(cam['yaw_deg']))
            x,y=x-.0175*u,y-.0175*v
            a,b=(.0175,.035) if abs(u)>.5 else (.035,.0175)
            yield cam['name'],(x-a,y-b,z-.021,x+a,y+b,z+.021)


def _block(boxes,origin,vector,skip=None):
    return next((name for name,box in boxes if name!=skip and _hit(origin,vector,box)),None)


def scanners(rig):
    if not rig:
        return []
    result=list(rig['scanners'])
    if rig['lidar']:
        result.append(dict(name='Roof',origin=rig['lidar'],yaw_deg=0,fov_deg=360))
    return result


def _camera(camera, boxes):
    yaw,pitch = radians(camera['yaw_deg']),radians(camera.get('pitch_deg',0))
    half=tan(radians(camera['fov_deg'])/2)
    blocked={}
    for i in range(-10,11):
        for j in range(-6,7):
            dy,dz=i*half/10,j*half*9/96
            dx = cos(pitch)+sin(pitch)*dz
            direction = (dx*cos(yaw)-dy*sin(yaw),dx*sin(yaw)+dy*cos(yaw),dz*cos(pitch)-sin(pitch))
            name=_block(boxes,camera['origin'],direction,camera['name'])
            if name:
                blocked[name]=blocked.get(name,0)+1
    return dict(name=camera['name'],blocked=blocked,total=273)


@lru_cache(maxsize=128)
def coverage(m):
    rig=layout(m)
    boxes=list(_boxes(m))
    lasers=scanners(rig)
    mask={}
    for sensor in lasers:
        mask[sensor['name']]=[bool(_block(boxes,sensor['origin'],(cos(radians(i)),sin(radians(i)),0)))
                              for i in range(360)]
    cameras=list(rig['cameras']) if rig else []
    if rig and rig['camera']:
        cameras.append(dict(name='Front',origin=rig['camera'],yaw_deg=0,pitch_deg=rig['pitch_deg'],fov_deg=rig['horizontal_deg']))
    def lowest(x,y):
        height=float('inf')
        for sensor in lasers:
            if m.design.mounted_navigation and sensor['name']=='Roof':
                continue  # Not a source consumed by either navigation costmap.
            sx,sy,sz=sensor['origin']
            dx,dy=x-sx,y-sy
            angle=degrees(atan2(dy,dx))-sensor['yaw_deg']
            if (SCAN_RANGE_MIN<=hypot(dx,dy)<=SCAN_RANGE_MAX and abs((angle+180)%360-180)<=sensor['fov_deg']/2
                    and not _block(boxes,sensor['origin'],(dx,dy,0))):
                height=min(height,sz*1000)
        return height
    left,bottom,right,top=m.envelope
    def edge(a,b):
        return [a+i*(b-a)/10 for i in range(11)]
    samples={}
    for name,u,v in [('前进',1,0),('倒车',-1,0),('左移',0,1),('右移',0,-1),('左前',1,1),('右前',1,-1),('左后',-1,1),('右后',-1,-1)]:
        if v and not m.holonomic:
            continue
        targets=[]
        for distance in (.3,1.):
            dx,dy=distance*u/hypot(u,v),distance*v/hypot(u,v)
            if u:
                targets.extend(((right if u>0 else left)+dx,y+dy) for y in edge(bottom,top))
            if v:
                targets.extend((x+dx,(top if v>0 else bottom)+dy) for x in edge(left,right))
        samples[name]=[lowest(*p) for p in targets]
    radius=max(hypot(*p) for p in m.footprint)+.30
    samples['旋转外围']=[lowest(radius*cos(radians(a)),radius*sin(radians(a))) for a in range(360)]
    heights = sorted({50,100,150,200,225,230,250,300,500,1000})
    matrix = {str(h):{key:round(100*sum(v<=h+1e-8 for v in values)/len(values),1)
                      for key,values in samples.items()} for h in heights}
    directions=matrix['300']
    return dict(roof_blocked_deg=sum(mask.get('Roof',[])),masks=mask,directions=directions,height_matrix=matrix,
                cameras=[_camera(c,boxes) for c in cameras])


def sample(model, pose, ray, peers, stamp):
    """Isolated synthetic replay channel. Never clear a blind ray in Nav2."""
    from random import Random
    from vehicle_core.model import Pose
    from vehicle_core.traffic import ray_hits
    d=model.design
    mask=coverage(model)['masks']
    result=[]
    for sensor in scanners(layout(model)):
        name=sensor['name']
        rng=Random(f'{stamp}:{name}')
        if rng.random()*100 < d.scan_loss_pct:
            result.append(dict(name=name,dropped=True))
            continue
        x,y,z=sensor['origin']
        origin=pose.compose(Pose(x,y,0))
        boxes=[other.envelope_pose(base) for other,base in peers if other.bottom_z <= z <= other.bottom_z+other.envelope_height]
        closest={}
        for index,value in ray_hits(origin,boxes):
            closest[index]=min(closest.get(index,SCAN_RANGE_MAX),value)
        distances=[]
        for angle in range(-180,180):
            if abs((angle-sensor['yaw_deg']+180)%360-180)>sensor['fov_deg']/2 or mask[name][angle%360]:
                distances.append(-1)  # blind, not a free ray
                continue
            value=ray(origin.x,origin.y,origin.yaw+radians(angle),z)[0]
            if angle+180 in closest:
                value=min(value if value is not None else SCAN_RANGE_MAX,closest[angle+180])
            if value is not None:
                value+=rng.gauss(d.scan_bias_mm,d.scan_noise_mm)/1000
                value=round(min(SCAN_RANGE_MAX,max(SCAN_RANGE_MIN,value)),4)
            distances.append(value)
        result.append(dict(name=name,dropped=False,ranges_m=distances,origin_world_xy=[origin.x,origin.y],height_above_floor_m=z,yaw=origin.yaw))
    return dict(stamp_ns=stamp,available_ns=stamp+round(d.scan_delay_ms*1e6),scanners=result)
