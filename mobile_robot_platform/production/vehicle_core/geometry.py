"""Closed, outward-facing local surfaces in metres. Cylinders use local +Z."""
from functools import lru_cache
from math import cos, sin, pi


@lru_cache(maxsize=256)
def surface(size, cylinder=False, corner=0., sphere=False, wall=0., pattern=(), segments=24):
    x,y,z = (a/2 for a in size)
    if min(x,y,z) <= 0 or not 0 <= corner < min(x,y):
        raise ValueError('invalid part size or vertical edge fillet')
    angles = [2*pi*i/segments for i in range(segments)]
    if cylinder and pattern:
        return drilled_flange(x,z,pattern,segments)
    if pattern:
        return drilled_plate(x,y,z,corner,pattern,segments//4)
    if sphere:
        points = [(0.,0.,-z)]
        faces = []
        for j in range(1,segments//2):
            phi = pi*j/segments*2-pi/2
            points.extend((x*cos(t)*cos(phi),y*sin(t)*cos(phi),z*sin(phi)) for t in angles)
        top = len(points)
        points.append((0.,0.,z))
        for i in range(segments):
            k = (i+1)%segments
            faces.extend([(0,1+k,1+i),(top,top-segments+i,top-segments+k)])
            for base in range(1,top-segments,segments):
                faces.append((base+i,base+k,base+k+segments,base+i+segments))
        return tuple(points), tuple(faces)
    if cylinder and corner:
        # A crowned roller uses corner as the radial drop at both ends.
        # Piecewise conical stations are shared with the CAD loft.
        points = []
        faces = []
        for j in range(9):
            u = j/4-1
            radius = x-corner*u*u
            points.extend((radius*cos(t),radius*sin(t),z*u) for t in angles)
            if j:
                for i in range(segments):
                    a,b = (j-1)*segments+i,(j-1)*segments+(i+1)%segments
                    faces.append((a,b,b+segments,a+segments))
        faces.extend((tuple(reversed(range(segments))),tuple(range(8*segments,9*segments))))
        return tuple(points),tuple(faces)
    if cylinder:
        outline = [(x*cos(t),y*sin(t)) for t in angles]
    elif corner:
        outline = []
        steps = segments//4
        for j,(sx,sy) in enumerate(((1,1),(-1,1),(-1,-1),(1,-1))):
            for i in range(steps+1):
                t = (j+i/steps)*pi/2
                outline.append((sx*(x-corner)+corner*cos(t),sy*(y-corner)+corner*sin(t)))
    else:
        outline = [(-x,-y),(x,-y),(x,y),(-x,y)]
    n = len(outline)
    points = tuple((u,v,w) for w in (-z,z) for u,v in outline)
    if wall:
        if not 0 < wall < corner:
            raise ValueError('wall exceeds bend radius')
        inside,_ = surface((size[0]-2*wall,size[1]-2*wall,size[2]),corner=corner-wall,segments=segments)
        faces = []
        for i in range(n):
            j = (i+1)%n
            faces.extend(((i,j,j+n,i+n),(j+2*n,i+2*n,i+3*n,j+3*n),
                          (i+n,j+n,j+3*n,i+3*n),(j,i,i+2*n,j+2*n)))
        return points+inside,tuple(faces)
    faces = [tuple(reversed(range(n))),tuple(range(n,2*n))]
    faces.extend((i,(i+1)%n,(i+1)%n+n,i+n) for i in range(n))
    return points, tuple(faces)


@lru_cache(maxsize=256)
def triangles(size, cylinder=False, corner=0., sphere=False, wall=0., pattern=()):
    vertices,faces = surface(size,cylinder,corner,sphere,wall,pattern)
    return tuple(vertices[i] for f in faces for j in range(1,len(f)-1) for i in (f[0],f[j],f[j+1]))


def drilled_flange(radius,z,pattern,segments):
    """One circular opening per sector. Weld both shared radial edges."""
    from math import atan2
    count = len(pattern)//3
    pitch,_,diameter = pattern[:3]
    alpha = pi/count
    if diameter/2>=min(radius-pitch,pitch*sin(alpha)):
        raise ValueError('wheel flange bore exceeds sector')
    pts,faces,ids = [],[],{}
    def point(x,y,h):
        key = (round(x,12),round(y,12),h)
        if key not in ids:
            ids[key] = len(pts)
            pts.append((x,y,h))
        return ids[key]
    steps = max(3,segments//4)
    outline = [(radius*j/steps*cos(alpha),-radius*j/steps*sin(alpha)) for j in range(steps)]
    outline += [(radius*cos(alpha*j/steps),radius*sin(alpha*j/steps)) for j in range(-steps,steps)]
    outline += [(radius*j/steps*cos(alpha),radius*j/steps*sin(alpha)) for j in range(steps,0,-1)]
    for i in range(count):
        c,s = cos(2*i*alpha),sin(2*i*alpha)
        rings = []
        for x,y in outline:
            angle = atan2(y,x-pitch)
            inner = (pitch+diameter/2*cos(angle),diameter/2*sin(angle))
            rings.append([point(c*u-s*v,s*u+c*v,h) for h in (-z,z) for u,v in ((x,y),inner)])
        for j,(a,b) in enumerate(zip(rings,rings[1:]+rings[:1], strict=True)):
            faces.extend(((a[2],b[2],b[3],a[3]),(a[1],b[1],b[0],a[0]),(a[1],a[3],b[3],b[1])))
            if steps<=j<3*steps:
                faces.append((a[0],b[0],b[2],a[2]))
    return tuple(pts),tuple(faces)


def drilled_plate(x,y,z,corner,pattern,steps):
    """Mirror four annular quadrants and weld the two centre seams."""
    from math import atan2,ceil
    u,v,d = pattern
    if min(u,v,x-u,y-v) <= d/2:
        raise ValueError('deck bore outside plate')
    points,faces,lookup = [],[],{}
    def index(point):
        if point not in lookup:
            lookup[point] = len(points)
            points.append(point)
        return lookup[point]
    outline = [(0.,0.),(x,0.)]
    for i in range(steps+1):
        angle = i*pi/(2*steps)
        outline.append((x-corner+corner*cos(angle),y-corner+corner*sin(angle)))
    outline.append((0.,y))
    rings = []
    for a,b in zip(outline,outline[1:]+outline[:1], strict=True):
        start,end = [atan2(py-v,px-u) for px,py in (a,b)]
        da = (end-start)%(2*pi)
        count = max(1,ceil(da*2*steps/pi))
        dx,dy = b[0]-a[0],b[1]-a[1]
        for j in range(count):
            t = start+da*j/count
            c,s = cos(t),sin(t)
            f = ((a[0]-u)*s-(a[1]-v)*c)/(dy*c-dx*s)
            outer = (a[0]+dx*f,a[1]+dy*f) if j else a
            rings.append((outer,(u+d*c/2,v+d*s/2)))
    for sx,sy in ((1,1),(-1,1),(-1,-1),(1,-1)):
        ids = [[index((sx*px,sy*py,h)) for h in (-z,z) for px,py in ring] for ring in rings]
        for a,b in zip(ids,ids[1:]+ids[:1], strict=True):
            walls = [(a[2],b[2],b[3],a[3]),(a[1],b[1],b[0],a[0]),(a[1],a[3],b[3],b[1])]
            if not any(points[a[0]][k]==points[b[0]][k]==0 for k in (0,1)):
                walls.append((a[0],b[0],b[2],a[2]))
            faces.extend(f if sx==sy else f[::-1] for f in walls)
    return tuple(points),tuple(faces)
