"""Passive offset swivel castors. SI, +X forward. No drive command channel."""
from dataclasses import dataclass
from math import atan2, ceil, cos, hypot, pi, sin
from functools import lru_cache
from vehicle_core.model import Pose, wrap


@dataclass(frozen=True)
class Caster:
    name: str
    x: float
    y: float
    radius: float
    width: float
    trail: float
    height: float

    @property
    def sweep(self):
        # Tyre far corner, axle hardware and fixed mounting plate.
        return max(hypot(self.trail+self.radius,self.width/2),
                   hypot(self.trail+.022,self.width/2+.024),hypot(.054,.044))

    def bounds(self):
        d = self.sweep
        return self.x-d,self.y-d,self.x+d,self.y+d


@lru_cache(maxsize=64)
def layout(model):
    if model.name not in ('differential','dual_steer'):
        return ()
    from vehicle_core.visual import frame_bottom
    d = model.design
    r,w,t,h = d.caster_diameter_mm/2000,d.caster_width_mm/1000,d.caster_trail_mm/1000,frame_bottom(model)
    if h-2*r < .040:
        raise ValueError('caster fork needs 40 mm above the tyre')
    if model.steering:
        return _checked(model,tuple(Caster(name,model.center_x+sign*.30*model.length,
                        model.center_y-sign*.285*model.width,r,w,t,h)
                        for sign,name in ((-1,'CasterRear'),(1,'CasterFront'))))
    dx = d.caster_wheelbase_mm/2000 or .36*model.length
    dy = d.caster_track_mm/2000 or .28*model.width
    ends = ((-1, 'Rear'),) if d.caster_rear_only else ((-1, 'Rear'), (1, 'Front'))
    # Keep each pair symmetric. Only an automatic track may move inboard.
    for step in range(1 if d.caster_track_mm else ceil(dy*1000)):
        offset = dy-step*.001
        mounts = tuple(Caster('Caster'+end+side,model.center_x+sx*dx,
                              model.center_y+sy*offset,r,w,t,h)
                       for sx,end in ends
                       for sy,side in ((1,'Left'),(-1,'Right')))
        try:
            return _checked(model,mounts)
        except ValueError as exc:
            if not step:
                reason = str(exc)
            if offset <= mounts[0].sweep+.0015:
                break
    raise ValueError(reason)


def _checked(model,mounts):
    for i,c in enumerate(mounts):
        dx,dy = abs(c.x-model.center_x),abs(c.y-model.center_y)
        if min(model.length/2-dx,model.width/2-dy) < c.sweep+.003:
            raise ValueError('caster swivel sweep exceeds body clearance')
        for other in model.wheels:
            x0,y0,x1,y1 = other.bounds()
            if hypot(max(x0-c.x,0,c.x-x1),max(y0-c.y,0,c.y-y1)) < c.sweep+.003:
                raise ValueError('caster swivel sweep conflicts with '+other.name)
        for other in mounts[:i]:
            if hypot(c.x-other.x,c.y-other.y) < other.sweep+c.sweep+.003:
                raise ValueError('caster swivel sweep conflicts with '+other.name)
    return mounts


def advance(c, angles, before, after):
    """Integrate no lateral scrub at the trailing axle using actual pivot travel."""
    yaw,spin = angles
    delta = wrap(after.yaw-before.yaw)
    distance = hypot(after.x-before.x,after.y-before.y)+hypot(c.x,c.y)*abs(delta)
    if not distance:
        return angles
    steps = max(1,ceil(distance/(.25*c.trail)))
    pivot = Pose(c.x,c.y,0.)
    old = before.compose(pivot)
    heading = before.yaw+yaw
    for i in range(1,steps+1):
        k = i/steps
        new = Pose(before.x+(after.x-before.x)*k,before.y+(after.y-before.y)*k,
                   before.yaw+delta*k).compose(pivot)
        dx,dy = new.x-old.x,new.y-old.y
        forward = dx*cos(heading)+dy*sin(heading)
        side = dy*cos(heading)-dx*sin(heading)
        half = atan2(side,2*c.trail+forward)
        spin += (forward*cos(half)+side*sin(half))/c.radius
        heading += 2*half
        old = new
    return wrap(heading-after.yaw),spin


@lru_cache(maxsize=128)
def modules(c):
    """Fixed plate, rotating yoke, rolling wheel in their respective frames."""
    from vehicle_core.visual import Part, rotation, GRAPHITE, STEEL, DARK, AMBER
    r,w,t,h = c.radius,c.width,c.trail,c.height
    zinc = (.60,.66,.70)
    axis = rotation(0,-pi/2)
    fixed = [Part('Plate',(.108,.088,.007),zinc,(0.,0.,h-.0035),corner=.008),
             Part('RaceOuter',(.079,.079,.009),STEEL,(0.,0.,h-.0115),cylinder=True)]
    for i,x in enumerate((-.041,.041)):
        for j,y in enumerate((-.032,.032)):
            fixed.append(Part(f'Bolt{i}{j}',(.013,.013,.005),GRAPHITE,(x,y,h-.0095),cylinder=True))
    # Split the stationary and swivelling bearing races at z = h - 16 mm.
    crown = h-.033
    yoke = [Part('RaceInner',(.069,.069,.009),GRAPHITE,(0.,0.,h-.0205),cylinder=True),
            Part('Crown',(.062,w+.018,.008),zinc,(0.,0.,crown+.004),corner=.006)]
    length = hypot(crown-r,t)
    # Tilted fork cheeks terminate on the axle rather than above the wheel.
    wheel = [Part('Tread',(2*r,2*r,w-.004),(.12,.155,.18),rotation=axis,cylinder=True)]
    for sign,tag in ((-1,'Right'),(1,'Left')):
        y = sign*(w/2+.005)
        yoke.extend([
            Part(tag+'Cheek',(.031,.006,length),zinc,(-t/2,y,(crown+r)/2),rotation(1,atan2(t,crown-r))),
            Part(tag+'Boss',(.039,.039,.006),zinc,(-t,y,r),axis,True),
            Part(tag+'Spacer',(.025,.025,.002),STEEL,(-t,sign*(w/2+.001),r),axis,True),
            Part(tag+'Washer',(.028,.028,.003),GRAPHITE,(-t,sign*(w/2+.0095),r),axis,True),
            Part(tag+'AxleCap',(.019,.019,.007),STEEL,(-t,sign*(w/2+.0145),r),axis,True)])
        wheel.append(Part(tag+'Rim',(1.43*r,1.43*r,.002),(.69,.73,.76),
                          (0.,sign*(w/2-.001),0.),axis,True))
        for i in range(6):
            a = (i+.5)*pi/3
            wheel.append(Part(tag+'Recess'+str(i),(.24*r,.24*r,.0008),GRAPHITE if i else AMBER,
                              (.49*r*cos(a),sign*(w/2+.0004),.49*r*sin(a)),axis,True))
    return tuple(fixed),tuple(yoke),tuple(wheel)
