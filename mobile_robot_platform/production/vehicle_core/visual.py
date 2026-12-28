"""Local visual primitives in metres, with XYZW quaternions and Z-axis cylinders."""
from dataclasses import dataclass, replace
from functools import lru_cache
from math import cos, degrees, hypot, pi, sin, sqrt
from vehicle_core.model import Pose, wrap
from vehicle_core.casters import layout, modules

PALETTE = ((38, 170, 255), (50, 218, 150), (186, 131, 255), (255, 145, 42), (245, 95, 137),
           (240, 210, 50), (36, 215, 223), (181, 205, 81), (227, 120, 75))


def vehicle_color(settings):
    roster = settings.get('fleet', {}).get('roster')
    return PALETTE[roster.index(settings['robot'])%len(PALETTE)] if roster else None


def goal_errors(model, base, target):
    point = model.center(base)
    return hypot(point.x-target.x, point.y-target.y)*1000, abs(degrees(wrap(point.yaw-target.yaw)))


def map_parts(model, positions, steers, pose, color=None, casters=None, detail="full"):
    orientation = rotation(2, pose.yaw)
    for part in base_parts(model, positions, steers, casters):
        if detail == 'compact':
            name = part.name.split('/')[-1]
            if '/' in part.name:
                if not name.startswith(('Tire','Tread','Roller','Fork','Housing','Plate','Crown','LeftCheek','RightCheek','Index')):
                    continue
                if name.startswith('Roller'):
                    part = replace(part,corner=0.)
            elif not name.startswith(('Chassis','LowerGuard','Cabinet','Belt','Front','Deck','Payload','Grip','Sensor')):
                continue
            if part.pattern or part.wall:
                part = replace(part,pattern=(),wall=0.)
        x, y, z = part.position
        center = pose.compose(Pose(x, y, 0.))
        tint = part.color
        if color and part.name in ('Front', 'Chassis'):
            tint = tuple(value/255 for value in color)
        yield replace(part, position=(center.x, center.y, z), rotation=multiply(orientation, part.rotation),
                      color=tint)


def observer_profile(template, case):
    text = template.replace('__VEHICLE_BASE__', case.frame('base_link'))
    if case.settings.get('native_sensors',{}).get('rgb'):
        text = text.replace('  Global Options:', '''    - Class: rviz_default_plugins/Image
      Name: Front RGB
      Enabled: true
      Value: true
      Topic:
        Value: camera/front/image_raw
        Reliability Policy: Best Effort
        Durability Policy: Volatile
  Global Options:''',1)
    if 'fleet' in case.settings or case.settings.get('parked'):
        for name in ('Fleet vehicles and turns','Static scene returns'):
            text = text.replace(f'{name}\n      Enabled: false\n      Value: false',
                                f'{name}\n      Enabled: true\n      Value: true')
    roster = case.settings.get('fleet', {}).get('roster')
    if not roster:
        return text.replace('  Global Options:', '''    - Class: rviz_default_plugins/MarkerArray
      Name: Predicted occupancy
      Enabled: true
      Value: true
      Topic:
        Value: prediction
        Reliability Policy: Reliable
        Durability Policy: Volatile
  Global Options:''',1)
    start = '    - Class: rviz_default_plugins/'
    displays, footer = text.split('  Global Options:', 1)
    head, *blocks = displays.split(start)
    # Fleet displays all use map coordinates. Keep sensor/TF overlays scoped to the observer.
    body = [head] + [start + block for block in blocks if not any(
        f'Value: {topic}\n' in block for topic in ('vehicle_model', 'plan', 'gt_path','diagnostics_view'))]
    for i,name in enumerate(roster):
        rgb = PALETTE[i%len(PALETTE)]
        for kind, label, topic in [('MarkerArray', 'Model and error', 'vehicle_model'),
                                   ('MarkerArray', 'Safety and diagnostics', 'diagnostics_view'),
                                   ('Path', 'Plan', 'plan'), ('Path', 'Travelled', 'gt_path'),
                                   ('MarkerArray', 'Prediction', 'prediction')]:
            style = ''
            if kind == 'Path':
                color = '; '.join(str(channel) for channel in rgb)
                style = f'      Color: {color}\n      Alpha: {1.0 if topic == "plan" else 0.5}\n'
            body.append(f'{start}{kind}\n      Name: {name} {label}\n      Enabled: true\n      Value: true\n'
                        f'{style}      Topic:\n        Value: /{name}/{topic}\n'
                        '        Reliability Policy: Reliable\n        Durability Policy: Volatile\n')
    return ''.join(body) + '  Global Options:' + footer


@dataclass(frozen=True)
class Part:
    name: str
    size: tuple
    color: tuple
    position: tuple = (0., 0., 0.)
    rotation: tuple = (0., 0., 0., 1.)
    cylinder: bool = False
    corner: float = 0.
    sphere: bool = False
    wall: float = 0.
    pattern: tuple = ()


def multiply(left, right):
    lx, ly, lz, lw = left
    rx, ry, rz, rw = right
    return (lw*rx + lx*rw + ly*rz - lz*ry, lw*ry - lx*rz + ly*rw + lz*rx,
            lw*rz + lx*ry - ly*rx + lz*rw, lw*rw - lx*rx - ly*ry - lz*rz)


def transform_point(origin, orientation, local):
    """Rotate an XYZ vector by a unit quaternion, then translate it."""
    x, y, z, w = orientation
    dx, dy, dz, _ = multiply(multiply(orientation, (*local, 0.)), (-x, -y, -z, w))
    ox, oy, oz = origin
    return ox + dx, oy + dy, oz + dz


def rotation(axis, angle):
    values = [0., 0., 0., cos(angle / 2)]
    values[axis] = sin(angle / 2)
    return tuple(values)


STEEL = (.47, .55, .61)
GRAPHITE = (.075, .105, .135)
DARK = (.024, .037, .051)
SHELL = (.78, .83, .86)
AMBER = (1., .59, .055)


def mounting_pattern(model):
    """Provisional centres in base coordinates, and through bore diameter (m)."""
    return [(model.center_x+sx*.36*model.length, model.center_y+sy*.34*model.width,
             min(model.design.hole_mm/1000, model.width*.024, model.length*.02))
            for sx in (-1,1) for sy in (-1,1)]


def frame_bottom(model):
    radius = max(w.radius for w in model.wheels)
    return min(2.4*radius, radius+model.height/2)


def axle_drive(i,wheel,side,cy,l,w,z):
    """Study layout of a coaxial gearmotor and resilient drive mounting."""
    x,r = wheel.x,wheel.radius
    h = min(.46*z,1.14*r)
    axis = rotation(0,-pi/2)
    def cylinder(name,diam,a,b,color):
        return Part(name+str(i),(diam,diam,(b-a)*w),color,(x,cy+side*(a+b)*w/2,r),axis,True)
    yield cylinder('Motor',.79*h,-.5,-.09,STEEL)
    yield cylinder('DriveCollar',.87*h,-.09,-.035,DARK)
    yield cylinder('DriveFlange',.96*h,-.035,.03,STEEL)
    yield Part('Gearbox'+str(i),(l,.47*w,h),GRAPHITE,
               (x,cy+side*.265*w,r),corner=min(.008,.12*w))
    yield Part('Axle'+str(i),(.34*h,.34*h,.006),STEEL,(x,cy+side*(w/2+.003),r),axis,True)
    foot = min(.009,.1*(z-r-h/2))
    low = r+h/2
    span = z-low-2*foot
    for name,height in (('DriveFoot',z-foot/2),('DriveShoe',low+foot/2)):
        yield Part(name+str(i),(l,.47*w,foot),STEEL,(x,cy+side*.265*w,height))
    for j,sign in enumerate((-1,1)):
        cx = x+sign*.26*l
        d = min(.32*l,.36*w)
        # Elastomer stack with end washers, in its nominal loaded position.
        for k,(a,b,f,color) in enumerate(((0,.1,1,GRAPHITE),(.1,.44,.87,AMBER),
                                        (.44,.56,1,STEEL),(.56,.90,.87,AMBER),(.9,1,1,GRAPHITE))):
            yield Part(f'Spring{i}_{j}_{k}',(f*d,f*d,(b-a)*span),color,
                       (cx,cy+side*.265*w,low+foot+(a+b)*span/2),cylinder=True)


def body_parts(model):
    if model.name == 'carter':
        yield from _reference_body(model)
        return
    from vehicle_core.sensor_mount import parts as sensor_parts, optical_bay
    yield from sensor_parts(model)
    L, W, H = model.length, model.width, model.height
    x, y = model.center_x, model.center_y
    z = frame_bottom(model)
    if H <= z:
        # A shallow envelope can still be used in a layout study.
        yield from _reference_body(model)
        return
    h = H-z
    opt = model.design
    r = min(opt.corner_mm/1000, L*.08, W*.10)
    accent = {'differential':(.035,.39,.71), 'mecanum':(.02,.55,.47),
              'orthogonal_omni':(.40,.28,.75), 'dual_steer':(.92,.30,.045)}[model.name]
    def layer(name, a, b, length, width, rgb, radius=r):
        return Part(name,(L*length,W*width,h*(b-a)),rgb,(x,y,z+h*(a+b)/2),
                    corner=min(radius,.45*min(L*length,W*width)))
    yield layer('Chassis',0,.054,1,1,accent)
    if opt.low_front or opt.low_rear:
        from vehicle_core.sensor_mount import skirt_boxes
        for i,(x0,y0,x1,y1) in enumerate(skirt_boxes(model)):
            for name,lo,hi,rgb in [('Isolator',.054,.082,DARK),('LowerGuard',.082,.175,GRAPHITE),('Belt',.175,.198,AMBER)]:
                yield Part(name+str(i),(x1-x0,y1-y0,h*(hi-lo)),rgb,
                           ((x0+x1)/2,(y0+y1)/2,z+h*(lo+hi)/2),corner=.003)
    else:
        yield layer('Isolator',.054,.082,.97,.96,DARK)
        yield layer('LowerGuard',.082,.175,1,1,GRAPHITE)
        yield layer('Belt',.175,.198,.989,.986,AMBER)
    bay = optical_bay(model)
    cabinet_top,deck_base = .81,.925
    if bay:
        floor,ceiling = bay
        cabinet_top,deck_base = (floor-.006-z)/h,(ceiling-z)/h
    yield replace(layer('Cabinet',.198,cabinet_top,.952,.92,SHELL),wall=min(opt.wall_mm/1000,r*.9))
    if bay:
        yield layer('Gasket',cabinet_top,(floor-z)/h,1,1,DARK)
    else:
        yield layer('Gasket',.81,.837,.949,.91,DARK)
        yield layer('Front',.837,.925,.982,.97,accent)
    mx,my,d = mounting_pattern(model)[-1]
    # Flush traction strips define the load datum. Keep the four bores clear.
    grip = min(.003,.018*h)
    plate = layer('Deck',deck_base,1-grip/h,.96,.94,GRAPHITE)
    yield replace(plate,pattern=(mx-x,my-y,d))
    for i in range(opt.grip_count):
        v = (i-(opt.grip_count-1)/2)*.49/(opt.grip_count-1)
        yield Part('Grip'+str(i),(.86*L,.28*W/opt.grip_count,grip),
                   (.19,.23,.26),(x,y+v*W,H-grip/2),corner=min(.005,.10*W/opt.grip_count))
    for sign,tag in ((1,'Left'),(-1,'Right')):
        yield Part(tag+'Track',(.59*L,.042*W,grip),STEEL,(x,y+sign*.34*W,H-grip/2))
    # Crossmembers sit beneath the chassis, clear of wheel travel.
    keepout = [w.bounds() for w in (*model.wheels,*layout(model))]
    def clear(cx,cy,l,w):
        return not any(abs(cx-(a+c)/2)<(c-a+l)/2+.003 and abs(cy-(b+e)/2)<(e-b+w)/2+.003
                       for a,b,c,e in keepout)
    for i,sign in enumerate((-1,1)):
        cx = x+sign*.102*L
        if model.name=='differential':
            # Place the crossmembers in the longer bay opposite the drive axle.
            cx = x+(1 if x >= 0 else -1)*(.02 if sign<0 else .17)*L
        if clear(cx,y,.042*L,.72*W):
            keepout.append((cx-.021*L,y-.36*W,cx+.021*L,y+.36*W))
            yield Part('Crossmember'+str(i),(.042*L,.72*W,.13*z),STEEL,(cx,y,z*.935))
    for i,wheel in enumerate(model.wheels):
        # Inboard gearmotor study volumes. Skip rather than intersect a wheel
        # on nonstandard layouts; engineering review flags omitted drives.
        side = 1 if wheel.y>y else -1
        w = min(.19*W,wheel.radius*1.28)
        l = min(.135*L,wheel.radius*1.36)
        cx = wheel.x
        a,b,c,e = wheel.bounds()
        cy = (b-w/2-.006) if side>0 else (e+w/2+.006)
        if (abs(cx-x)+l/2 > L*.46 or abs(cy-y)+w/2>W*.45 or
                not clear(cx,cy,l,w) or abs(cy-y)<w/2+.003):
            continue
        if model.name in ('differential','mecanum'):
            yield from axle_drive(i,wheel,side,cy,l,w,z)
        else:
            height = min(z*.46,1.14*wheel.radius)
            yield Part('DriveFoot'+str(i),(l,w,height*.15),STEEL,(cx,cy,z-.075*height))
            yield Part('Gearbox'+str(i),(l,w*.47,height*.85),GRAPHITE,
                       (cx,cy+side*.265*w,z-.575*height),corner=min(.008,.12*w))
            yield Part('Motor'+str(i),(.72*height,.72*height,.53*w),STEEL,
                       (cx,cy-side*.235*w,z-.575*height),rotation(0,pi/2),True)
        keepout.append((cx-l/2,cy-w/2,cx+l/2,cy+w/2))
    # Packaging volumes are referenced to the belt plane, below the upper gasket.
    yield Part('BatteryTray',(.78*L,.73*W,.035*h),STEEL,(x,y,z+.2155*h))
    bx = opt.battery_fraction*L
    yield Part('Battery', (bx,.58*W,.38*h),GRAPHITE,
               (x-.35*L+bx/2,y,z+.423*h),corner=min(r*.45,.035*L))
    yield Part('BatteryLid',(bx,.58*W,.022*h),DARK,
               (x-.35*L+bx/2,y,z+.624*h),corner=min(r*.45,.035*L))
    for i,s in enumerate((-1,1)):
        yield Part('Terminal'+str(i),(.043*W,.043*W,.046*h),
                   (.91,.07,.035) if s>0 else STEEL,(x-.35*L+bx*.83,y+s*.19*W,z+.658*h),cylinder=True)
        yield Part('BatteryBand'+str(i),(.024*L,.58*W,.013*h),AMBER,
                   (x-.35*L+bx*(.4+s*.21),y,z+.6415*h))
    yield Part('Controller',(.19*L,.54*W,.31*h),GRAPHITE,(x+.238*L,y,z+.388*h))
    for i in range(8):
        yield Part('Fin'+str(i),(.011*L,.485*W,.054*h),STEEL,
                   (x+(.158+.023*i)*L,y,z+.570*h))
    for i in range(len(model.wheels)):
        # Driver positions follow channel count. These are electrical drive boxes.
        pitch = .60*W/len(model.wheels)
        yield Part('Driver'+str(i),(.065*L,.82*pitch,.29*h),(.16,.35,.49),
                   (x+.088*L,y-.30*W+(i+.5)*pitch,z+.378*h))
    # Service covers stand proud of the cabinet, inside the guard's footprint.
    for s, tag in ((1,'Left'),(-1,'Right')):
        for i, (cx, length) in enumerate(((-.245,.30),(.165,.48))):
            yield Part(f'{tag}Seal{i}',(length*L,.008*W,.49*h),GRAPHITE,
                       (x+cx*L,y+s*.464*W,z+.50*h))
            yield Part(f'{tag}Door{i}',((length-.012)*L,.012*W,.468*h),SHELL,
                       (x+cx*L,y+s*.474*W,z+.50*h))
        for i in range(opt.vent_count):
            yield Part(f'{tag}Vent{i}',(.165*L,.003*W,.014*h),GRAPHITE,
                       (x-.245*L,y+s*.4815*W,z+(.365+.285*i/opt.vent_count)*h))
        yield Part(tag+'Latch',(.10*L,.006*W,.031*h),DARK,
                   (x+.165*L,y+s*.483*W,z+.647*h))
        for i in (-1,1):
            yield Part(tag+('Upper' if i>0 else 'Lower')+'Hinge',(.016*L,.012*W,.065*h),STEEL,
                       (x+.396*L,y+s*.486*W,z+(.50+i*.145)*h))
        yield Part(tag+'Light',(.009*L,.19*W,.033*h),GRAPHITE,
                   (x+.4805*L,y+s*.276*W,z+.68*h))
        yield Part(tag+'RearLight',(.009*L,.16*W,.034*h),(.91,.085,.035),
                   (x-.4805*L,y+s*.27*W,z+.68*h))
    yield Part('Fascia',(.012*L,.69*W,.21*h),DARK,(x+.482*L,y,z+.446*h))
    yield Part('Status',(.003*L,.32*W,.023*h),(.08,.82,.95),(x+.4895*L,y,z+.446*h))
    yield Part('ChargingPanel',(.012*L,.46*W,.19*h),DARK,(x-.482*L,y,z+.42*h))
    for s, tag in ((1,'Positive'),(-1,'Negative')):
        yield Part(tag+'Pad',(.005*L,.09*W,.124*h),(.84,.54,.18),
                   (x-.4905*L,y+s*.105*W,z+.42*h))
    # Front maintenance controls. The emergency mushroom and optical windows
    # are packaging features only; they have no electrical or ROS connection.
    axial = rotation(1,pi/2)
    d = min(opt.emergency_mm/1000, W*.112, h*.108)
    for label,diam,offset,depth,rgb in (
            ('EStopCollar',1.52,.478,.004,(1.,.73,.025)),
            ('EStopStem',.57,.483,.006,DARK),
            ('EStopMushroom',1.,.490,.008,(.89,.035,.025)),
            ('EStopCap',.85,.495,.002,(1.,.095,.045))):
        yield Part(label,(diam*d,diam*d,depth*L),rgb,(x+offset*L,y,z+.686*h),axial,True)
    for side,label in ((1,'Left'),(-1,'Right')):
        for j in range(opt.light_segments):
            pitch = .176*W/opt.light_segments
            loc = side*(.188*W+(j+.5)*pitch)
            yield Part(label+'LED'+str(j),(.002*L,pitch*.82,.021*h),(.10,.92,1.),
                       (x+.486*L,y+loc,z+.68*h))
        for j in range(2):
            for k in range(2):
                u = (-.365,-.126,.0,.33)[2*j+k]
                diameter = min(.008,.018*L,.03*h)
                yield Part(label+'Fastener'+str(j*2+k),(diameter,diameter,.003*W),STEEL,
                           (x+u*L,y+side*.4815*W,z+.70*h),rotation(0,pi/2),True)
        for i in range(3):
            yield Part(label+'Reflector'+str(i),(.048*L,.006*W,.035*h),
                       AMBER if i%2==0 else SHELL,(x+(.211+.057*i)*L,y+side*.483*W,z+.328*h))
        yield Part(label+'Bumper',(.009*L,.235*W,.054*h),DARK,
                   (x+.4805*L,y+side*.225*W,z+.251*h),corner=min(.003,.003*L))
        yield Part(label+'Skid',(.70*L,.013*W,.048*h),GRAPHITE,
                   (x,y+side*.4665*W,z+.226*h))
        yield Part(label+'Rail',(.68*L,.006*W,.016*h),STEEL,
                   (x,y+side*.476*W,z+.226*h))
    if opt.optical_windows:
        for side,label in ((1,'Left'),(-1,'Right')):
            for ring,scale,base,t,rgb in (('Bezel',1.,.4895,.003,STEEL),
                    ('Glass',.79,.492,.002,(.026,.108,.17)),('Lens',.48,.4935,.001,(.09,.31,.40))):
                dia = min(h*.114,W*.114)*scale
                yield Part(label+ring,(dia,dia,L*t),rgb,(x+base*L,y+side*.251*W,z+.446*h),axial,True)
    yield Part('RearConsole',(.009*L,.35*W,.136*h),GRAPHITE,(x-.4805*L,y,z+.657*h))
    for i in range(5):
        yield Part('ChargeLED'+str(i),(.003*L,.032*W,.043*h),
                   (.12,.84,.55) if i<4 else (.2,.28,.31),(x-.4865*L,y+(.079-.04*i)*W,z+.657*h))
    if model.payload:
        l,w,t,dx,dy = model.payload
        yield Part('Payload',(l,w,t),(.74,.47,.22),(x+dx,y+dy,H+t/2))


def _reference_body(model):
    colors = {'differential': (0.06, 0.38, 0.58), 'mecanum': (0.05, 0.57, 0.45),
              'orthogonal_omni': (0.46, 0.30, 0.75), 'dual_steer': (0.91, 0.38, 0.07),
              'carter': (0.56, 0.64, 0.69)}
    bottom = min(max(2 * wheel.radius for wheel in model.wheels), model.height * 0.4)
    top = model.height + model.bottom_z
    if model.payload:
        length, width, height, dx, dy = model.payload
        yield Part('Payload', (length,width,height), (.74,.47,.22),
                   (model.center_x+dx, model.center_y+dy, top+height/2))
    thickness = (top - bottom) * 0.08
    yield Part('Chassis', (model.length, model.width, top - bottom - thickness), colors[model.name],
               (model.center_x, model.center_y, (top + bottom - thickness) / 2))
    yield Part('Deck', (model.length * 0.9, model.width, thickness), (0.15, 0.19, 0.23),
               (model.center_x - model.length * 0.05, model.center_y, top - thickness / 2))
    yield Part('Front', (model.length * 0.1, model.width, thickness), colors[model.name],
               (model.center_x + model.length * 0.45, model.center_y, top - thickness / 2))


def roller_train(model, wheel):
    """Local +Y is the axle. Constrain each roller and its lugs to one sector."""
    r,w = wheel.radius,wheel.width
    n = model.design.roller_count
    mecanum = bool(wheel.roller_hand)
    angle = wheel.roller_inclination
    sa,ca = abs(sin(angle)),abs(cos(angle))
    radius = min(w*(.215 if mecanum else .184),r*.144,.59*r*sin(pi/n))
    rows = (0.,) if mecanum else (-.207,.207)
    if mecanum:
        # Bound the diameter by the common normal of adjacent skew axes.
        normal = r*sin(pi/n)*ca/hypot(ca,sa*cos(pi/n))
        radius = min(radius,.94*normal/(1+normal/r))
    run = r-radius
    core = run-radius-.012*r
    if mecanum:
        half = min((.418*w-.82*radius*sa)/ca,
                   .32*r/sa,sqrt(1.05*radius*run)/sa)
    else:
        half = .865*min(core*sin(pi/n),sqrt(.54*radius*run))
    drop = max(.19*radius,.64*half*half*sa*sa/run)
    yield Part('Tire',(2*core,2*core,.68*w),GRAPHITE,rotation=rotation(0,-pi/2),cylinder=True)
    for row,offset in enumerate(rows):
        for i in range(n):
            idx = str(i+row*n)
            theta = (i+row*.5)*2*pi/n
            radial = rotation(1,-theta)
            q = multiply(radial,rotation(0,angle-pi/2))
            def at(distance, height=run, *, theta=theta, offset=offset, angle=angle):
                tangent = distance*sin(angle)
                return (height*cos(theta)-tangent*sin(theta),offset*w+distance*cos(angle),
                        height*sin(theta)+tangent*cos(theta))
            color = (.095,.12,.145) if mecanum else (.22,.275,.31)
            yield Part('Roller'+idx,(2*radius,2*radius,2*half),color,at(0),q,True,drop)
            # Bearing blocks run radially from the carrier to the pin at each end.
            depth = min(.24*radius,.19*half)
            for s,label in ((-1,'A'),(1,'B')):
                seat = s*(half+.55*depth)
                foot = sqrt(max(0.,core**2-(seat*sa)**2))
                yield Part('Lug'+label+idx,(run-foot,.60*radius,depth),
                           STEEL,at(seat,(run+foot)/2),q)
                yield Part('Bush'+label+idx,(.60*radius,.60*radius,depth),STEEL,at(seat),q,True)
                yield Part('Pin'+label+idx,(.31*radius,.31*radius,.19*depth),GRAPHITE,
                           at(s*(half+1.145*depth)),q,True)


def wheel_parts(model, wheel):
    w,r = wheel.width,wheel.radius
    axis = rotation(0,-pi/2)
    if model.name=='carter':
        yield Part('Tire',(2*r,2*r,w),DARK,rotation=axis,cylinder=True)
        return
    rollers = wheel.roller_hand or model.name=='orthogonal_omni'
    if rollers:
        yield from roller_train(model,wheel)
    else:
        # Split the running band at two relieved grooves. The centre disk
        # supports both sidewalls and locates the bolted flange.
        yield Part('Tire',(2*r,2*r,.28*w),DARK,rotation=axis,cylinder=True)
    for side,label in ((1,'Left'),(-1,'Right')):
        def disc(name, diam, start, end, color, *, side=side, label=label):
            return Part(name+label,(diam*r,diam*r,(end-start)*w),color,
                        (0.,side*(start+end)*w/2,0.),axis,True)
        if not rollers:
            yield disc('Groove',1.91,.14,.162,GRAPHITE)
            yield disc('Shoulder',2.,.162,.327,(.105,.135,.145))
            yield disc('Sidewall',1.92,.327,.34,DARK)
        if wheel.roller_hand:
            yield disc('Carrier',1.36,.34,.354,(.69,.74,.78))
            yield disc('Inset',1.30,.354,.366,GRAPHITE)
        else:
            yield disc('Rim',1.26,.34,.366,STEEL)
        if rollers:
            pitch = .485*r
            holes = tuple(v for i in range(model.design.hub_bolts)
                          for a in [i*2*pi/model.design.hub_bolts]
                          for v in (pitch*cos(a),pitch*sin(a),.185*r))
            yield replace(disc('Flange',1.2,.366,.393,(.68,.74,.78)),pattern=holes)
        else:
            yield disc('Flange',1.14,.366,.393,(.22,.29,.35))
        yield disc('Hub',.71,.393,.405,(.085,.38,.43) if wheel.roller_hand else STEEL)
        yield disc('Seal',.48,.405,.416,DARK)
        yield disc('Cap',.34,.416,.426,(.72,.76,.79))
        for i in range(model.design.hub_bolts):
            a = (i+.5)*2*pi/model.design.hub_bolts
            def bolt(name, diam, lo, hi, color, *, label=label, i=i, a=a, side=side):
                return Part(label+name+str(i),(diam*r,diam*r,(hi-lo)*w),color,
                            (.465*r*cos(a),side*(lo+hi)*w/2,.465*r*sin(a)),axis,True)
            yield bolt('Stud',.125,.393,.408,GRAPHITE if i else AMBER)
            yield bolt('Socket',.061,.408,.411,DARK)
        if not rollers:
            yield Part('Index'+label,(.14*r,.004*w,.048*r),AMBER,(.72*r,side*.342*w,0.))


def fork_parts(wheel, model):
    """Stationary relative to the steering joint, never spin with the tyre."""
    r,w = wheel.radius,wheel.width
    gap = frame_bottom(model)-2*r
    if model.name == 'carter' or gap <= 0:
        return
    if model.name in ('differential','mecanum'):
        side = -1 if wheel.y>model.center_y else 1
        yield Part('OutputHub',(.33*r,.33*r,.074*w),STEEL,
                   (0.,side*.463*w,0.),rotation(0,pi/2),True)
        return
    cap = min(gap*.3, .012)
    base = r+gap*.20
    for side,label in ((1,'Left'),(-1,'Right')):
        if not wheel.steer_rate and side*(wheel.y-model.center_y)>0:
            continue
        # Inboard support on fixed wheels. Twin cheeks on rotating bogies.
        start = .19*r
        yield Part('Fork'+label,(.38*r,.07*w,base-start),GRAPHITE,
                   (0.,side*.465*w,(base+start)/2))
        for name,diam,lo,hi,color in (('Bearing',.38,.447,.48,STEEL),
                                      ('DustSeal',.29,.48,.49,DARK),('AxleEnd',.19,.49,.50,STEEL)):
            yield Part(name+label,(diam*r,diam*r,(hi-lo)*w),color,
                       (0.,side*(lo+hi)*w,0.),rotation(0,pi/2),True)
        yield Part('Neck'+label,(.38*r,.017*w,start),GRAPHITE,
                   (0.,side*.4385*w,start/2))
    if wheel.steer_rate:
        yield Part('Bridge',(.6*r,w,.45*cap),GRAPHITE,(0.,0.,base+.225*cap))
        for name,factor,lo,hi,color in (('Turntable',.89,.45,.78,STEEL),('RaceSeal',.76,.78,1.,DARK)):
            d = 2*factor*wheel.joint_radius
            yield Part(name,(d,d,(hi-lo)*cap),color,(0.,0.,base+(lo+hi)*cap/2),cylinder=True)
        for i in range(4):
            a = i*pi/2
            d = .12*wheel.joint_radius
            yield Part('RaceBolt'+str(i),(d,d,cap*.25),AMBER if not i else STEEL,
                       (.8*wheel.joint_radius*cos(a),.8*wheel.joint_radius*sin(a),base+.325*cap),cylinder=True)
    else:
        yield Part('Bridge',(.50*r,w,cap),GRAPHITE,(0.,0.,base+cap/2))
    if not wheel.steer_rate:
        height = r+gap-base-cap
        yield Part('Mount',(.50*r,w,height),STEEL,(0.,0.,base+cap+height/2))


def housing(wheel, model):
    gap = frame_bottom(model) - 2*wheel.radius
    height = gap*.80-min(gap*.3,.012)
    return Part('Housing', (2*wheel.joint_radius, 2*wheel.joint_radius, height),
                STEEL, (0.,0.,wheel.radius+gap-height/2), cylinder=True)


@lru_cache(maxsize=32)
def _static_body(model):
    return tuple(body_parts(model))


@lru_cache(maxsize=128)
def _wheel_geometry(model, wheel):
    return tuple(fork_parts(wheel,model)),tuple(wheel_parts(model,wheel))


def base_parts(model, positions, steers, casters=None):
    mounts = layout(model)
    if casters is not None and len(casters)!=len(mounts):
        raise ValueError('caster state count does not match layout')
    yield from _static_body(model)
    for i,c in enumerate(mounts):
        yaw,spin = casters[i] if casters is not None else (0.,0.)
        joint = rotation(2,yaw)
        rotor = multiply(joint,rotation(1,spin))
        fixed,yoke,tire = modules(c)
        pivot = (c.x,c.y,0.)
        axle = (c.x-c.trail*cos(yaw),c.y-c.trail*sin(yaw),c.radius)
        for origin,q,parts in ((pivot,(0.,0.,0.,1.),fixed),(pivot,joint,yoke),(axle,rotor,tire)):
            for part in parts:
                yield replace(part, name=c.name+'/'+part.name,
                              position=transform_point(origin, q, part.position),
                              rotation=multiply(q, part.rotation))
    for index, wheel in enumerate(model.wheels):
        origin = (wheel.x, wheel.y, wheel.radius)
        if wheel.steer_rate and frame_bottom(model)>2*wheel.radius:
            mount = housing(wheel,model)
            yield replace(mount, name=wheel.name + '/Housing',
                          position=(wheel.x,wheel.y,wheel.radius+mount.position[2]))
        joint = rotation(2, wheel.yaw + steers[index])
        rotor = multiply(joint, rotation(1, wheel.motor_sign * positions[index]))
        fork,rotating = _wheel_geometry(model,wheel)
        for orientation, parts in ((joint,fork),(rotor,rotating)):
            for part in parts:
                yield replace(part, name=wheel.name + '/' + part.name,
                              position=transform_point(origin, orientation, part.position),
                              rotation=multiply(orientation, part.rotation))
