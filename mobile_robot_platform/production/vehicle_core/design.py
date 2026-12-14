"""Generate offline engineering review files from the same parts as Kit and RViz."""
import argparse
import csv
import json
from dataclasses import asdict
from math import sqrt
from itertools import combinations
from pathlib import Path
from struct import pack, unpack

from vehicle_core.model import MODELS, load_model
from vehicle_core.visual import base_parts, frame_bottom, mounting_pattern, multiply
from vehicle_core.geometry import surface
from vehicle_core.casters import layout


def mm(v):
    return [round(a*1000,6) for a in v]


def vertex(part, local):
    q = part.rotation
    inv = tuple(-v for v in q[:3])+(q[3],)
    offset = multiply(multiply(q, (*local,0.)),inv)
    return tuple(a+b for a,b in zip(part.position,offset))


def parts_for(model):
    if model.name not in MODELS:
        raise ValueError('Official Carter requires its own asset and dimensional review')
    if model.height-frame_bottom(model) < .08 or min(model.width,model.length) < .20:
        raise ValueError('insufficient space for this review cabinet or mounting pattern')
    count = len(model.wheels)
    parts = list(base_parts(model,[0.]*count,[0.]*count))
    if {p.name for p in parts if p.name.endswith('/Tread')} != {c.name+'/Tread' for c in layout(model)}:
        raise ValueError('review passive support placement for this footprint')
    if sum(p.name.startswith('Motor') for p in parts)!=count:
        raise ValueError('insufficient inboard drive space; check wheel positions and frame')
    # Axis-aligned boxes only. Contact at a common face is intentional.
    boxes = [p for p in parts if not (p.cylinder or p.sphere or p.wall or '/' in p.name)]
    for first,second in combinations(boxes,2):
        if all(abs(a-b)<(u+v)/2-1e-8 for a,b,u,v in zip(first.position,second.position,first.size,second.size)):
            raise ValueError(f'overlapping packaging volumes: {first.name}, {second.name}')
    if len({p.name for p in parts}) != len(parts):
        raise ValueError('duplicate part identifier')
    a,b,c,d = model.envelope
    for p in parts:
        points,_ = surface(p.size,p.cylinder,p.corner,p.sphere,p.wall,p.pattern)
        for pt in points:
            x,y,z = vertex(p,pt)
            if not (a-1e-8<=x<=c+1e-8 and b-1e-8<=y<=d+1e-8 and -1e-8<=z<=model.envelope_height+1e-8):
                raise ValueError('part outside envelope: '+p.name)
    return parts


def normal(a,b,c):
    x,y,z = (u-v for u,v in zip(b,a))
    i,j,k = (u-v for u,v in zip(c,a))
    n = (y*k-z*j,z*i-x*k,x*j-y*i)
    length = sqrt(sum(v*v for v in n))
    return tuple(v/length for v in n)


def glb(parts):
    """glTF metres with +Y up. One mesh node per part at its assembly datum."""
    doc = dict(asset=dict(version='2.0',generator='MRP design review'),scene=0,
               scenes=[dict(nodes=[0])], nodes=[dict(name='Base',rotation=[-sqrt(.5),0.,0.,sqrt(.5)],
               children=list(range(1,len(parts)+1)))],meshes=[],accessors=[],bufferViews=[],materials=[])
    binary = bytearray()
    def accessor(values):
        start = len(binary)
        raw = pack('<'+'f'*len(values)*3,*(x for v in values for x in v))
        binary.extend(raw)
        doc['bufferViews'].append(dict(buffer=0,byteOffset=start,byteLength=len(raw),target=34962))
        floats = unpack('<'+'f'*len(values)*3,raw)
        doc['accessors'].append(dict(bufferView=len(doc['bufferViews'])-1,componentType=5126,
            count=len(values),type='VEC3',min=[min(floats[i::3]) for i in range(3)],
            max=[max(floats[i::3]) for i in range(3)]))
        return len(doc['accessors'])-1
    meshes,colors = {},{}
    for p in parts:
        if p.color not in colors:
            colors[p.color] = len(colors)
            doc['materials'].append(dict(pbrMetallicRoughness=dict(
                baseColorFactor=[v**2.2 for v in p.color]+[1.],metallicFactor=.20,roughnessFactor=.48)))
        key = p.size,p.cylinder,p.corner,p.sphere,p.wall,p.pattern,p.color
        if key not in meshes:
            pts,faces = surface(*key[:6],segments=40)
            vertices,normals = [],[]
            for face in faces:
                n = normal(*(pts[i] for i in face[:3]))
                for j in range(1,len(face)-1):
                    for i in (face[0],face[j],face[j+1]):
                        vertices.append(pts[i])
                        normals.append(tuple(v/(p.size[0]/2) for v in pts[i]) if p.sphere else n)
            meshes[key] = len(meshes)
            doc['meshes'].append(dict(primitives=[dict(material=colors[p.color],
                attributes=dict(POSITION=accessor(vertices),NORMAL=accessor(normals)))]))
        doc['nodes'].append(dict(name=p.name,mesh=meshes[key],translation=p.position,rotation=p.rotation))
    doc['buffers'] = [dict(byteLength=len(binary))]
    header = json.dumps(doc,separators=(',',':')).encode()
    header += b' '*(-len(header)%4)
    return (pack('<4sIIII',b'glTF',2,28+len(header)+len(binary),len(header),0x4e4f534a)+header
            +pack('<II',len(binary),0x004e4942)+binary)


MACRO = '''# MRP concept assembly. In FreeCAD run this macro, inspect Report view, then save.
import FreeCAD as App
import Part
from pathlib import Path
import json
data = json.loads(DATA)
doc = App.newDocument("MRP_"+data["model"])
V = App.Vector
items = []
def plate(a,b,h,r):
    solid = Part.makeBox(a,b,h,V(-a/2,-b/2,-h/2))
    if r:
        edges = [e for e in solid.Edges if e.BoundBox.ZLength > h*.99]
        solid = solid.makeFillet(r,edges)
    return solid

for row in data["parts"]:
    name = row["name"]
    a,b,h = row["size"]
    r = row["corner"]
    x,y,z = row["position"]
    if row["sphere"]:
        shape = Part.makeSphere(a/2)
    elif row["cylinder"] and r:
        stations = [i/4-1 for i in range(9)]
        rings = [Part.Wire([Part.makeCircle(a/2-r*u*u,V(0,0,h*u/2))]) for u in stations]
        shape = Part.makeLoft(rings,True,True)
    elif row["cylinder"]:
        shape = Part.makeCylinder(a/2,h,V(0,0,-h/2))
    else:
        shape = plate(a,b,h,r)
    if row["cylinder"] and row["pattern"]:
        holes = row["pattern"]
        for i in range(0,len(holes),3):
            cx,cy,d = holes[i:i+3]
            shape = shape.cut(Part.makeCylinder(d/2,h+2,V(cx,cy,-h/2-1)))
    if name == "Cabinet":
        t = row["wall"]
        shape = shape.cut(plate(a-2*t,b-2*t,h+2,r-t))
    if name == "Deck":
        for cx,cy,d in data["mounts"]:
            shape = shape.cut(Part.makeCylinder(d/2,h+2,V(cx-x,cy-y,-h/2-1)))
    if not shape.isValid() or shape.Volume <= 0:
        raise RuntimeError("Invalid solid "+name)
    obj = doc.addObject("Part::Feature",name.replace("/","_"))
    obj.Label = name
    obj.Shape = shape
    obj.Placement = App.Placement(V(x,y,z),App.Rotation(*row["rotation"])).multiply(shape.Placement)
    obj.ViewObject.ShapeColor = tuple(row["color"])
    items.append(obj)
doc.recompute()
Gui.activeDocument().activeView().viewAxonometric()
Gui.activeDocument().activeView().fitAll()
# Explicit export beside the user's chosen project. Never overwrite an existing file.
def export_review(folder):
    root = Path(folder)
    root.mkdir(parents=True,exist_ok=False)
    doc.saveAs(str(root/"assembly.FCStd"))
    Part.export(items,str(root/"assembly.step"))
    pairs = []
    for i,a in enumerate(items):
        for b in items[i+1:]:
            if a.Shape.BoundBox.intersect(b.Shape.BoundBox):
                volume = a.Shape.common(b.Shape).Volume
                if volume > .001:
                    pairs.append([a.Label,b.Label,volume])
    (root/"overlap_mm3.json").write_text(json.dumps(pairs,indent=2))
    App.Console.PrintMessage("Review intersections: "+str(len(pairs))+chr(10))
# To save files, uncomment the next line and choose a NEW destination.
# export_review(Path.home()/("MRP_review_"+data["model"]))
'''


def deck_dxf(model,deck):
    """Closed R2000 millimetre plan. Origin is deck centre, not the drive axle."""
    from math import tan,pi
    x,y,_ = (n/2 for n in mm(deck.size))
    r = round(deck.corner*1000,6)
    lines = []
    def groups(*values):
        lines.extend(map(str,values))
    groups(0,'SECTION',2,'HEADER',9,'$ACADVER',1,'AC1015',9,'$INSUNITS',70,4,0,'ENDSEC',
           0,'SECTION',2,'ENTITIES')
    groups(0,'LWPOLYLINE',5,'10',100,'AcDbEntity',8,'0',100,'AcDbPolyline',90,8,70,1)
    for i,(a,b) in enumerate(((-x+r,-y),(x-r,-y),(x,-y+r),(x,y-r),
                              (x-r,y),(-x+r,y),(-x,y-r),(-x,-y+r))):
        groups(10,round(a,6),20,round(b,6),42,tan(pi/8) if i%2 else 0.)
    for i,(a,b,d) in enumerate(mounting_pattern(model)):
        groups(0,'CIRCLE',5,str(11+i),100,'AcDbEntity',8,'0',100,'AcDbCircle',
               10,round((a-model.center_x)*1000,6),20,round((b-model.center_y)*1000,6),
               30,0.,40,round(d*500,6))
    groups(0,'ENDSEC',0,'EOF')
    return '\n'.join(lines)+'\n'


def export(selection,folder):
    model = load_model(selection)
    parts = parts_for(model)
    folder.mkdir(parents=True,exist_ok=False)
    rows = [dict(asdict(p),size=mm(p.size),position=mm(p.position),corner=round(p.corner*1000,6),wall=round(p.wall*1000,6),pattern=mm(p.pattern)) for p in parts]
    data = dict(model=model.name,units='mm',mounts=[mm(v) for v in mounting_pattern(model)],
                envelope=mm(model.envelope),parts=rows)
    (folder/'assembly.FCMacro').write_text(MACRO.replace('json.loads(DATA)','json.loads('+repr(json.dumps(data))+')'))
    (folder/'vehicle.glb').write_bytes(glb(parts))
    deck = next(p for p in parts if p.name=='Deck')
    (folder/'deck.dxf').write_text(deck_dxf(model,deck),encoding='ascii')
    selection = dict(selection,design=asdict(model.design))
    (folder/'vehicle.json').write_text(json.dumps(selection,indent=2))
    (folder/'resolved.json').write_text(json.dumps(dict(units='m, rad, design lengths in mm',
        vehicle=model.snapshot(),design=selection['design'],envelope_mm=mm(model.envelope),
        deck_thickness_mm=mm(deck.size)[2]),indent=2))
    with (folder/'parts.csv').open('w',newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['part','primitive','X_mm','Y_mm','Z_mm','L_mm','W_mm','H_mm','corner_R_mm','wall_mm','qx','qy','qz','qw'])
        for row in rows:
            writer.writerow([row['name'],'crowned_roller' if row['cylinder'] and row['corner'] else 'sphere' if row['sphere'] else 'cylinder' if row['cylinder'] else 'box',
                                 *row['position'],*row['size'],row['corner'],row['wall'],*row['rotation']])
    with (folder/'interfaces.csv').open('w',newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['name','X_mm','Y_mm','Z_mm','diameter_mm','width_mm','yaw_rad','steer_min_rad','steer_max_rad','hand'])
        for w in model.wheels:
            writer.writerow([w.name,*mm((w.x,w.y,w.radius,2*w.radius,w.width)),w.yaw,w.steer_min,w.steer_max,w.roller_hand])
        for i,(x,y,d) in enumerate(mounting_pattern(model)):
            writer.writerow(['DeckHole'+str(i),*mm((x,y,model.height,d)),'','','','',''])
    with (folder/'casters.csv').open('w',newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['name','pivot_x_mm','pivot_y_mm','mount_z_mm','diameter_mm','width_mm','trail_mm','sweep_radius_mm'])
        for c in layout(model):
            writer.writerow([c.name,*mm((c.x,c.y,c.height,2*c.radius,c.width,c.trail,c.sweep))])
    return data


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--out',type=Path,required=True)
    cli.add_argument('--config',type=Path,help='vehicle selection JSON or a course containing vehicle')
    args = cli.parse_args()
    if args.config:
        data = json.loads(args.config.read_text())
        selections = [data.get('vehicle',data)]
    else:
        selections = [dict(model=name) for name in MODELS]
    if args.out.exists():
        cli.error('choose a new output directory')
    if any(s.get('model') not in MODELS for s in selections):
        cli.error('Carter has its own official geometry')
    designs = [export(s,args.out/s['model']) for s in selections]
    from vehicle_core.viewer import write_viewer
    write_viewer(args.out/'index.html',designs)
    print('Review models:',args.out.resolve())


if __name__=='__main__':
    main()
