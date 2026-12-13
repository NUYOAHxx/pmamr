"""Shared polygonal parts for the studio and USD. Templates in millimetres.
Wheel frame: +Y axle, +X rolling, origin on axle. Frame/casters use floor Z.
"""
from functools import lru_cache
from math import cos, sin, pi, sqrt

INK, RUBBER, RIM, ALLOY, WHITE = 0x253D50, 0x2D3944, 0x597287, 0xABBFCC, 0xDBE6ED
DRIVE, BRASS, MOTOR, TREAD = 0x009F97, 0xFA9838, 0x167D89, 0x415264
Z, Y = (0, 0, 1), (0, 1, 0)


def add(a, b, s=1):
    return tuple(x+s*y for x, y in zip(a, b))


def cross(a, b):
    x, y, z = a
    i, j, k = b
    return y*k-z*j, z*i-x*k, x*j-y*i


def unit(a):
    norm = sqrt(sum(i*i for i in a))
    return tuple(i/norm for i in a)


class Parts(dict):
    def loft(self, name, color, rings):
        vertices, faces, colors = self.setdefault(name, ([], [], []))
        n, start = len(rings[0]), len(vertices)
        for ring in rings:
            vertices.extend(tuple(round(v, 6) for v in p) for p in ring)
        faces.append(list(reversed(range(start, start+n))))
        for row in range(len(rings)-1):
            for j in range(n):
                a, b = start+row*n+j, start+row*n+(j+1)%n
                faces.append([a, b, b+n, a+n])
        faces.append(list(range(len(vertices)-n, len(vertices))))
        colors.extend([color]*(len(faces)-len(colors)))

    def box(self, name, color, center, size, bevel=0, yaw=0):
        x, y, z = center
        a, b, h = (i/2 for i in size)
        k = bevel
        outline = [(a,-b+k),(a,b-k),(a-k,b),(-a+k,b),(-a,b-k),(-a,-b+k),
                   (-a+k,-b),(a-k,-b)] if k else [(a,-b),(a,b),(-a,b),(-a,-b)]
        c, s = cos(yaw), sin(yaw)
        self.loft(name, color, [[(x+c*u-s*v,y+s*u+c*v,z+t) for u,v in outline]
                                for t in (-h,h)])

    def lathe(self, name, color, center, axis, profile, n=24):
        d = unit(axis)
        u = unit(cross(d, Z if abs(d[2]) < .9 else Y))
        v = cross(d, u)
        circle = [add(tuple(cos(t*2*pi/n)*x for x in u), v, sin(t*2*pi/n))
                  for t in range(n)]
        self.loft(name, color, [[add(add(center,d,t),p,r) for p in circle]
                                for t,r in profile])

    def cyl(self, name, color, center, axis, radius, length, n=24):
        self.lathe(name,color,center,axis,[(-length/2,radius),(length/2,radius)],n)


def frame(flat=False):
    p = Parts()
    p.box('pan', RIM, (0,0,233), (788,486,6), 39)
    for s in (-1,1):
        p.box('rail', INK, (0,s*212,248), (722,38,24), 6)
        p.box('rail', ALLOY, (0,s*232,248), (696,2,9))
        p.box('bumper', DRIVE if s>0 else INK, (s*380,0,248), (27,393,24), 7)
        for x in (-335,-250,0,250,335):
            p.cyl('bolt', ALLOY, (x,s*212,262.3), Z, 6,4.6,6)
            p.cyl('bolt', INK, (x,s*212,264.8), Z, 3,.4,6)
        for x in (() if flat else (-368,368)):
            p.box('skid', INK, (x,s*132,220), (36,130,20), 7)
            p.box('skid', BRASS, (x,s*132,208), (27,96,4), 5)
            for y in (-55,55):
                p.cyl('bolt',WHITE,(x,s*132+y,208),Z,4,4,6)
    for x in (-330,-250,0,250,330):
        p.box('crossmember',ALLOY,(x,0,248),(36,386,24),3)
    for y in (() if flat else (-70,70)):
        p.box('stiffener', INK, (0,y,219), (346,19,22), 4)
        p.box('stiffener', ALLOY, (0,y,207), (327,12,2))
    return p


def casing():
    p = Parts()
    for z,l,w,h,color in [(280,810,510,30,INK),(310,780,486,30,ALLOY),
                          (335,752,464,20,DRIVE),(475,730,450,260,WHITE),
                          (613,744,460,16,INK),(635.5,760,470,29,WHITE)]:
        p.box('housing',color,(0,0,z),(l,w,h),40)
    for s in (-1,1):
        p.box('light',DRIVE,(368,s*120,495),(6,86,31),2)
        for j in range(6):
            p.box('vent',RIM,(-254+26*j,s*227,435),(14,4,71))
    return p


def caster():
    p = Parts()
    p.box('plate',ALLOY,(0,0,225),(94,94,10),10)
    for x in (-34,34):
        for y in (-34,34):
            p.cyl('bolt',INK,(x,y,217),Z,6,6,6)
    # Telescopic post and elastomer stack above the swivel race.
    for z,r,h,c in [(211,36,18,INK),(194,29,16,BRASS),(175,24,22,ALLOY),
                    (155,31,18,INK),(139,39,14,ALLOY),(126,34,12,BRASS)]:
        p.cyl('swivel',c,(0,0,z),Z,r,h,32)
    p.box('fork',RIM,(-10,0,114),(64,53,12),6)
    for s in (-1,1):
        p.box('fork',ALLOY,(-23,s*23,78),(31,7,60),2)
        p.cyl('fork',ALLOY,(-24,s*23,48),Y,15,7)
        p.cyl('hub',BRASS,(-24,s*17,48),Y,26,4)
        p.cyl('bolt',INK,(-24,s*29,48),Y,9,5,6)
    p.cyl('axle',INK,(-24,0,48),Y,7,56)
    p.lathe('tire',RUBBER,(-24,0,48),Y,[(-15,44),(-11,48),(11,48),(15,44)],40)
    return p


def rotor(kind, hand=0):
    p = Parts()
    if kind=='plain':
        p.lathe('tire',RUBBER,(0,0,0),Y,[(-23,73),(-19,79),(-15,80),(15,80),
                                          (19,79),(23,73)],64)
    else:
        omni = kind=='omni'
        p.cyl('core',INK,(0,0,0),Y,56,38,48)
        for s in (-1,1):
            p.cyl('flange',ALLOY,(0,s*20.5,0),Y,58,3,48)
        # At bottom tangent = -X. Mecanum pin is parallel to (1,hand,0).
        # Free surface velocity is perpendicular to the pin, not along it.
        count = 10 if omni else 14
        for row in (0,1) if omni else (0,):
            y = (row*2-1)*12 if omni else 0
            for i in range(count):
                a = pi+(i+row*.5)*2*pi/count
                normal, tangent = (sin(a),0,cos(a)), (cos(a),0,-sin(a))
                d = unit(add(tangent,Y,-hand))
                center = add((0,y,0),normal,69.8)
                half = 16.5 if omni else 21
                # Crown falls towards the ends to keep the radial envelope.
                profile = [(t,sqrt(80**2-(t*(1 if omni else .73))**2)-69.8)
                           for t in (half*j/3 for j in range(-3,4))]
                p.lathe('roller',TREAD,center,d,profile,16)
                p.cyl('pin',BRASS,center,d,2.6,45 if omni else 60,10)
                if omni:
                    mid = a+pi/count
                    spoke = (sin(mid),0,cos(mid))
                    p.cyl('clevis',ALLOY,add((0,y,0),spoke,64),spoke,2.3,22,10)
                    continue
                for s in (-1,1):
                    end = add(center,d,s*29)
                    p.cyl('clevis',ALLOY,add(end,normal,-10.5),normal,3,21,10)
    for s in (-1,1):
        p.cyl('rim',DRIVE,(0,s*23,0),Y,49,2,40)
        p.cyl('boss',INK,(0,s*24.5,0),Y,28,1,32)
        for i in range(8):
            a = i*pi/4
            p.cyl('stud',WHITE if i else BRASS,(38*sin(a),s*24.5,38*cos(a)),Y,4,1,6)
    return p


def mount(side, steer=False, sprung=False):
    p = Parts()
    def shaft(name,c,y,r,h):
        p.cyl(name,c,(0,side*y,0),Y,r,h,32)
    shaft('axle',ALLOY,0,11,64)
    shaft('bearing',RIM,29,21,6)
    shaft('reducer',ALLOY,47,31,30)
    shaft('reducer',INK,64,29,4)
    shaft('motor',MOTOR,81 if steer else 100,24,30 if steer else 68)
    shaft('encoder',INK,99 if steer else 138,20,6 if steer else 8)
    for i in range(3 if steer else 7):
        shaft('fin',DRIVE,70+i*9,26,3)
    if steer:
        for s in (-1,1):
            p.box('fork',RIM,(0,s*29,44),(32,6,88),2)
            p.cyl('fork',RIM,(0,s*29,0),Y,16,6)
        shaft('cap',BRASS,-35,11,6)
        p.box('bridge',ALLOY,(0,0,94),(74,76,12),9)
        for z,r,h,c in [(104,41,8,INK),(111,53,6,DRIVE),(117,56,6,ALLOY),
                        (129,51,18,MOTOR),(142,46,8,INK)]:
            p.cyl('slew',c,(0,0,z),Z,r,h,40)
        p.box('plate',ALLOY,(0,0,148),(110,110,4),12)
        for x in (-45,45):
            for y in (-45,45):
                p.cyl('bolt',INK,(x,y,143),Z,5,6,6)
    else:
        shaft('cap',ALLOY,-29,16,8)
        shaft('cap',INK,-35,9,4)
        p.box('carrier',RIM,(0,side*47,54),(47,26,72),3)
        p.box('carrier',ALLOY,(0,side*47,95),(100,60,10),7)
        for x in (-33,33):
            p.cyl('guide',INK,(x,side*47,123),Z,9,46)
            if sprung:
                for j in range(6):
                    p.cyl('spring',BRASS,(x,side*47,104+j*7),Z,15,4)
            else:
                p.cyl('sleeve',ALLOY,(x,side*47,123),Z,14,38)
        p.box('plate',INK,(0,side*47,148),(112,74,4),8)
        for x in (-44,44):
            for y in (-25,25):
                p.cyl('bolt',WHITE,(x,side*47+y,143),Z,5,6,6)
    return p


@lru_cache(None)
def templates():
    steer = mount(-1,steer=True)
    fixed = {name:steer.pop(name) for name in ('plate','bolt')}
    return dict(frame=frame(), deck=frame(True), shell=casing(), caster=caster(), plain=rotor('plain'),
                omni=rotor('omni'), negative=rotor('mec',-1), positive=rotor('mec',1),
                steer=steer, fixed=fixed, inward=mount(1), outward=mount(-1),
                springL=mount(-1,sprung=True), springR=mount(1,sprung=True))


def body_layout(drive, length, width, height, radius, casters=None, flat=False):
    k = .001
    yield 'frame', 'deck' if flat else 'frame', (0,0,0), (length/810,width/510,k)
    h = max(0,height-265*k)/385
    yield 'shell', 'shell', (0,0,265*(k-h)), (length/810,width/510,h)
    if drive in ('diff','dual_steer'):
        if casters is None:
            casters = [(i*length*(275 if drive=='diff' else 250)/810, j*width*140/510)
                       for i in (1,-1) for j in (1,-1) if drive=='diff' or i!=j]
        for x,y in casters:
            label = ('front' if x>0 else 'rear')+('_left' if y>0 else '_right')
            yield 'caster_'+label,'caster',(x,y,0),(k,k,k)


def mount_scale(radius, width):
    return .001,width/50,(.230-radius)/150


def wheel_layout(drive, left, hand, radius, width):
    rotor_key, mount_key = {
        'diff': ('plain','springL' if left else 'springR'),
        'dual_steer': ('plain','steer'),
        'omni4': ('omni','inward'),
        'mecanum': ('negative' if hand==-1 else 'positive','outward' if left else 'inward')
    }[drive]
    yield 'rotor',rotor_key,(0,0,0),(radius/80,width/50,radius/80)
    yield 'mount',mount_key,(0,0,0),mount_scale(radius,width)
