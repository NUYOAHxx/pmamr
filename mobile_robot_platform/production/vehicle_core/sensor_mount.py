"""External mast and integrated optical-bay kits. All mount coordinates are in base_link metres."""
from math import atan, cos, degrees, hypot, radians, sin, tan
from functools import lru_cache


MOUNT_KEYS = ('roof_lidar', 'front_camera', 'mast_x_mm', 'mast_y_mm', 'mast_height_mm',
              'camera_fov_deg', 'camera_pitch_deg', 'record_rgb')


EXTRA_KEYS = ('low_front','low_rear','rear_camera','side_cameras','record_depth','scan_record',
              'scan_bias_mm','scan_noise_mm','scan_delay_ms','scan_loss_pct')


def exterior_boxes(model):
    x,y = model.center_x,model.center_y
    a,b = model.length/2,model.width/2
    d = model.design
    if d.integrated_sensors:
        return
    if d.rear_camera:
        yield x-a-.035,y-.035,x-a,y+.035
    if d.side_cameras:
        for sign in (1,-1):
            cy = y+sign*(b+.0175)
            yield x-.035,cy-.0175,x+.035,cy+.0175


POCKET = .13


def skirt_boxes(model):
    """Common XY solids for the opened skirt and for beam clipping."""
    x,y=model.center_x,model.center_y
    a,b=model.length/2,model.width/2
    front=POCKET if model.design.low_front else 0.
    rear=POCKET if model.design.low_rear else 0.
    yield x-a+rear,y-b,x+a-front,y+b
    if front:
        yield x+a-front,y-b,x+a,y+b-front
    if rear:
        yield x-a,y-b+rear,x-a+rear,y+b


def optical_bay(model):
    """Absolute floor/ceiling of an open-sided, post-supported scanner storey."""
    from vehicle_core.visual import frame_bottom
    d = model.design
    if not d.integrated_sensors or not (d.roof_lidar or d.front_camera or d.side_cameras or d.rear_camera):
        return None
    h = model.height-frame_bottom(model)
    # Leave room above the emergency mushroom (.768 h), a 6 mm floor,
    # full-size 54 mm scanner, structural plate and anti-slip strips.
    if h < .30 or model.length < .44 or model.width < .36:
        raise ValueError('内嵌光学层需要 300 mm 机柜净高、440 mm 车长和 360 mm 车宽')
    ceiling = max(model.height-.075*h, frame_bottom(model)+.78*h+.060)
    return ceiling-.054, ceiling


def body_boxes(model):
    """Shared collision and ray-test solids. Sensor kit supplies the posts and optics."""
    from vehicle_core.visual import frame_bottom
    x,y = model.center_x,model.center_y
    a,b = model.length/2,model.width/2
    base = frame_bottom(model)
    bay = optical_bay(model)
    if model.design.low_front or model.design.low_rear:
        lo,hi = (base+(model.height-base)*f for f in (.054,.198))
        yield 'Underframe',(x-a,y-b,base,x+a,y+b,lo)
        for i,(x0,y0,x1,y1) in enumerate(skirt_boxes(model)):
            yield f'Skirt{i}',(x0,y0,lo,x1,y1,hi)
        base = hi
    if bay:
        floor,ceiling = bay
        yield 'Deck',(x-.96*a,y-.94*b,ceiling,x+.96*a,y+.94*b,model.height)
    else:
        floor = model.height
    yield 'Geometry',(x-a,y-b,base,x+a,y+b,floor)


def lift_limit_mm(model):
    from vehicle_core.visual import frame_bottom
    # Pocket clearance less the lower bracket, window, cap and bridge.
    return min(100,max(0,int(.144*(model.height-frame_bottom(model))*1000-42+1e-7)))


def exterior(model):
    from vehicle_core.visual import frame_bottom
    x,y = model.center_x,model.center_y
    a,b = model.length/2,model.width/2
    d = model.design
    scanners, cameras = [], []
    if not any((d.low_front,d.low_rear,d.rear_camera,d.side_cameras)):
        return scanners,cameras
    bottom = frame_bottom(model)
    if model.height-bottom < .16 or b < .135 or a < .11:
        raise ValueError('外置模组无足够安装空间，请核对机身与轮组尺寸')
    if (d.low_front or d.low_rear) and (model.height-bottom < .30 or a < .16):
        raise ValueError('低位扫描器开窗需要 300 mm 机柜净高和 320 mm 车长')
    for sign, enabled in [(1,d.low_front),(-1,d.low_rear)]:
        if enabled:
            lift = (d.front_lift_mm if sign==1 else d.rear_lift_mm)/1000
            limit = lift_limit_mm(model)
            if 1000*lift > limit+1e-9:
                raise ValueError(f'{"前左" if sign==1 else "后右"}垫高超出裙边净空，当前最多 {limit} mm')
            scanners.append(dict(name='FrontLeft' if sign==1 else 'RearRight',
                origin=[x+sign*(a-.043),y+sign*(b-.043),bottom+.054*(model.height-bottom)+.021+lift],
                yaw_deg=45 if sign==1 else -135, fov_deg=270))
    bay = optical_bay(model)
    for enabled,name,u,v,yaw in [(d.rear_camera,'Rear',-1,0,180), (d.side_cameras,'Left',0,1,90),
                                 (d.side_cameras,'Right',0,-1,-90)]:
        if enabled:
            origin = [x+u*(a+.035),y+v*(b+.035),bottom+.86*(model.height-bottom)]
            if bay:
                # Offset ports leave the centreline visible to the planar scanner.
                origin = [x+u*a+v*.16*model.length,y+v*b+u*.18*model.width,bay[0]+.027]
            cameras.append(dict(name=name,origin=origin,yaw_deg=yaw,fov_deg=90))
    return scanners,cameras


@lru_cache(maxsize=128)
def layout(model):
    d = model.design
    if d.mounted_navigation and not (d.low_front and d.low_rear):
        raise ValueError('实装扫描器导航需要同时安装前左、后右低位扫描器')
    if d.record_depth and not (d.record_rgb and d.front_camera):
        raise ValueError('深度记录需要安装前视相机并启用 RGB 记录')
    scanners,cameras = exterior(model)
    if d.scan_record and not (scanners or d.roof_lidar):
        raise ValueError('测距记录至少需要一台扫描器')
    if not (d.roof_lidar or d.front_camera):
        if d.record_rgb:
            raise ValueError('请先安装前视相机再开启 RGB 记录')
        if scanners or cameras:
            return dict(mount=None,lidar=None,camera=None,scanners=scanners,cameras=cameras,
                        height_m=model.height,record_rgb=False)
        return None
    if d.record_rgb and not d.front_camera:
        raise ValueError('RGB 记录要求前视相机')
    pitch = radians(d.camera_pitch_deg)
    vertical = tan(radians(d.camera_fov_deg)/2)*9/16
    slope = tan(pitch+atan(vertical))
    bay = optical_bay(model)
    if bay:
        x,y = model.center_x,model.center_y
        z = bay[0]+.027
        return dict(scanners=scanners,cameras=cameras,mount=None,
                    lidar=[x,y,bay[0]+.026] if d.roof_lidar else None,
                    camera=[x+model.length/2,y+.18*model.width,z] if d.front_camera else None,
                    pitch_deg=d.camera_pitch_deg,horizontal_deg=d.camera_fov_deg,
                    vertical_deg=degrees(2*atan(vertical)),ground_near_m=z/slope if d.front_camera else None,
                    height_m=model.height,record_rgb=d.record_rgb)
    x, y = d.mast_x_mm/1000, d.mast_y_mm/1000
    h = d.mast_height_mm/1000
    lens = .057+.015*cos(pitch)
    # Include the tilted barrel rim, not only the centre of its lens.
    reach = max(lens+.013*sin(pitch), .057+.012*cos(pitch)+.017*sin(pitch))
    # 76 x 80 mm shoe, 90 mm scanner, camera protrudes forward from post.
    if (abs(x)+.038 > .48*model.length or abs(y)+.040 > .47*model.width or
            abs(x)+.045 > model.length/2 or abs(y)+.045 > model.width/2 or
            (d.front_camera and x+reach > model.length/2)):
        raise ValueError('传感器超出车身或安装底座超出顶板，请向车身中心移动')
    corner = min(d.corner_mm/1000, .45*min(.96*model.length,.94*model.width))
    if hypot(max(0,abs(x)+.038-.48*model.length+corner),
             max(0,abs(y)+.040-.47*model.width+corner)) > corner+1e-9:
        raise ValueError('底座压到顶板圆角，请向内移动')
    cx,cy = model.center_x+x,model.center_y+y
    top = model.height+h
    camera_z = top-.080-.015*sin(pitch)
    if model.payload:
        length,width,height,dx,dy = model.payload
        # Test physical volumes separately. A tall load is allowed to block optical rays.
        def intersects(x0,x1,half_width,bottom):
            return (dx-length/2 < x+x1 and dx+length/2 > x+x0 and
                    abs(dy-y) < width/2+half_width and height > bottom)
        if (intersects(-.038,.038,.040,0) or
                (d.roof_lidar and intersects(-.045,.045,.045,h-.026)) or
                (d.front_camera and intersects(.015,reach,.038,h-.080-max(.0225,.015*sin(pitch)+.017)))):
            raise ValueError('载荷与传感器安装实体冲突，请移动支架或调整载荷位置')
    return dict(scanners=scanners,cameras=cameras,mount=[cx,cy,model.height], lidar=[cx,cy,top] if d.roof_lidar else None,
                camera=[cx+lens,cy,camera_z] if d.front_camera else None,
                pitch_deg=d.camera_pitch_deg, horizontal_deg=d.camera_fov_deg, vertical_deg=degrees(2*atan(vertical)),
                ground_near_m=camera_z/slope if d.front_camera else None,
                height_m=top+(.028 if d.roof_lidar else -.026), record_rgb=d.record_rgb)


def _bay_parts(model, info, bay):
    from vehicle_core.visual import Part, rotation, GRAPHITE, STEEL
    from math import pi
    floor,ceiling = bay
    for i,(sx,sy) in enumerate(((1,1),(1,-1),(-1,1),(-1,-1))):
        yield Part(f'SensorPost{i}',(.024,.024,ceiling-floor),STEEL,
                   (model.center_x+sx*.30*model.length,model.center_y+sy*.30*model.width,
                    (floor+ceiling)/2),corner=.003)
    if info['lidar']:
        # The head and cap are clamped to opposing plates. Keep the beam plane empty.
        yield from _lidar_parts(info['lidar'])
    cameras = list(info['cameras'])
    if info['camera']:
        cameras.append(dict(name='Front',origin=info['camera'],yaw_deg=0))
    for cam in cameras:
        front = cam['name']=='Front'
        name = 'Sensor'+cam['name']
        x,y,z = cam['origin']
        yaw = radians(cam['yaw_deg'])
        u,v = round(cos(yaw)),round(sin(yaw))
        axis = rotation(1,u*pi/2) if u else rotation(0,-v*pi/2)
        # Sealed flat viewport: camera pitch is internal, not an exposed tilted barrel.
        width,depth,height,port = (.076,.042,.045,.015) if front else (.070,.025,.042,.010)
        cx,cy = x-u*(port+depth/2),y-v*(port+depth/2)
        size = (depth,width) if u else (width,depth)
        shim = z-height/2-floor
        yield Part(name+'Adapter',(*size,shim),STEEL,(cx,cy,floor+shim/2),corner=.004)
        yield Part(name+'Camera',(*size,height),GRAPHITE,(cx,cy,z),corner=.005)
        yield Part(name+'Lens',(.027,.027,port),(.03,.25,.39),
                   (x-u*port/2,y-v*port/2,z),axis,True)


def _lidar_parts(origin):
    from vehicle_core.visual import Part, STEEL, AMBER
    x,y,z = origin
    for name,a,b,color in [('Base',-.026,-.013,(.055,.085,.12)),
                           ('Ring',-.013,-.010,AMBER),('Cap',.010,.028,STEEL)]:
        yield Part('SensorLidar'+name,(.09,.09,b-a),color,(x,y,z+(a+b)/2),cylinder=True)


def parts(model):
    from vehicle_core.visual import Part, rotation, GRAPHITE, STEEL, AMBER
    from math import pi
    info = layout(model)
    if not info:
        return
    for scan in info['scanners']:
        x,y,z = scan['origin']
        name = 'Sensor'+scan['name']
        lift = (model.design.front_lift_mm if scan['name']=='FrontLeft' else model.design.rear_lift_mm)/1000
        if lift:
            yield Part(name+'Spacer',(.075,.075,lift),STEEL,(x,y,z-.021-lift/2),corner=.017)
        yield Part(name+'Bracket',(.075,.075,.006),GRAPHITE,(x,y,z-.018),corner=.017)
        yield Part(name+'Foot',(.072,.072,.006),AMBER,(x,y,z-.012),cylinder=True)
        if model.design.integrated_sensors or model.design.mounted_navigation:
            from vehicle_core.visual import frame_bottom
            # A split head leaves the laser plane open. Attach its cap to the belt ceiling.
            bottom = frame_bottom(model)
            top = bottom+.198*(model.height-bottom)-.003
            sign = 1 if scan['name']=='FrontLeft' else -1
            cx = model.center_x+sign*(model.length-POCKET)/2
            cy = model.center_y+sign*(model.width-POCKET)/2
            yield Part(name+'Bridge',(POCKET,POCKET,.003),STEEL,(cx,cy,top+.0015),corner=.003)
            yield Part(name+'Guard',(.075,.075,top-z-.009),AMBER,(x,y,(top+z+.009)/2),cylinder=True)
            continue
        yield Part(name+'Window',(.069,.069,.018),(.03,.09,.13),(x,y,z),cylinder=True)
        yield Part(name+'Guard',(.075,.075,.010),AMBER,(x,y,z+.014),cylinder=True)
    bay = optical_bay(model)
    if bay:
        yield from _bay_parts(model,info,bay)
        return
    for camera in info['cameras']:
        x,y,z = camera['origin']
        angle = radians(camera['yaw_deg'])
        u,v = round(cos(angle)),round(sin(angle))
        name = 'Sensor'+camera['name']
        # Recessed neck reaches the Front layer (98.2% length / 97% width).
        neck = .009*model.length if u else .015*model.width
        yield Part(name+'Adapter',(neck,.048,.012) if u else (.048,neck,.012),STEEL,
                   (x-u*(.035+neck/2), y-v*(.035+neck/2), z))
        size = (.025,.070,.042) if u else (.070,.025,.042)
        yield Part(name+'Camera',size,GRAPHITE,(x-u*.0225,y-v*.0225,z),corner=.005)
        yield Part(name+'Lens',(.027,.027,.010),(.03,.25,.39),(x-u*.005,y-v*.005,z),
                   rotation(1,u*pi/2) if u else rotation(0,-v*pi/2),True)
    if info['mount'] is None:
        return
    x,y,z = info['mount']
    h = model.design.mast_height_mm/1000
    dark = (.055,.085,.12)
    yield Part('SensorMount',(.076,.080,.008),STEEL,(x,y,z+.004),corner=.006)
    length = h-.034
    yield Part('SensorMast',(.030,.036,length),GRAPHITE,(x,y,z+.008+length/2),corner=.004)
    if info['camera']:
        cz = z+h-.080
        pitch = radians(info['pitch_deg'])
        yield Part('SensorCameraRGB',(.042,.076,.045),dark,(x+.036,y,cz),corner=.005)
        for name,dia,start,end,color in [('Barrel',.034,.057,.069,STEEL),('Lens',.026,.069,.072,(.025,.35,.62))]:
            offset = (start+end)/2-.057
            yield Part('SensorCamera'+name,(dia,dia,end-start),color,
                       (x+.057+offset*cos(pitch),y,cz-offset*sin(pitch)),rotation(1,pi/2+pitch),True)
    if info['lidar']:
        yield from _lidar_parts(info['lidar'])
