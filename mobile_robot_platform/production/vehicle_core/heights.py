"""Conservative height-dependent screening overlay. Never replace the ROS map."""
from dataclasses import replace
from math import cos, sin
from pathlib import Path
from vehicle_core.course import digest, read_json, require, under, vector
from vehicle_core.model import Pose


def binding(settings):
    return [settings[k] for k in ('map_from_world','floor_z_m','coverage')]


def projection(path, usd, settings, model, grid, cache):
    key = ('profile',path,usd)
    if key not in cache:
        data = read_json(path)
        deps = data['dependencies']
        require(data['schema']==1 and str(usd) in deps and
                all(Path(p).is_absolute() and digest(Path(p))==v for p,v in deps.items()),
                'USD dependencies changed, export a fresh height profile')
        roots = settings['coverage']['obstacle_roots']
        boxes = data['boxes']
        require(all(any(under(p,r) for p in boxes) for r in roots) and
                all(any(under(p,r) for r in roots) for p in boxes),'height coverage mismatch')
        for b in boxes.values():
            vector(b,6,'world bounds')
            require(all(b[i]<=b[i+3] for i in range(3)), 'invalid collider bounds')
        cache[key] = data
    data = cache[key]
    require(data['binding']==binding(settings),'height profile registration changed')
    z = settings['floor_z_m']
    # Only explicitly audited floors are excluded. Keep the sill band for other objects.
    low = z+model.bottom_z
    high = low+model.envelope_height
    active = tuple(p for p,b in data['boxes'].items() if b[5]>=low and b[2]<=high)
    lookup = (key,id(grid),active)
    if lookup in cache:
        return cache[lookup]
    frame = Pose(*settings['map_from_world'])
    c,s = cos(frame.yaw),sin(frame.yaw)
    r = grid.resolution/2
    pad = r*(abs(c)+abs(s))
    cells = bytearray(grid.data)
    for name in active:
        x,y,_,u,v,_ = data['boxes'][name]
        mid = frame.compose(Pose((x+u)/2,(y+v)/2,0.))
        a,b = (u-x)/2,(v-y)/2
        dx,dy = abs(c)*a+abs(s)*b,abs(s)*a+abs(c)*b
        i,j = grid.coordinates(mid.x-dx-r,mid.y-dy-r)
        k,l = grid.coordinates(mid.x+dx+r,mid.y+dy+r)
        for row in range(max(j,0),min(l+1,grid.height)):
            ty = grid.origin[1]+(2*row+1)*r-mid.y
            for col in range(max(i,0),min(k+1,grid.width)):
                tx = grid.origin[0]+(2*col+1)*r-mid.x
                if abs(c*tx+s*ty)<=a+pad and abs(c*ty-s*tx)<=b+pad:
                    cells[row*grid.width+col] = 101
    cache[lookup] = replace(grid,data=bytes(cells))
    return cache[lookup]


def capture(stage,usd,settings):
    from pxr import UsdGeom, Usd, UsdPhysics
    from isaac_runtime.scene import local_dependencies
    require(UsdGeom.GetStageUpAxis(stage)=='Z' and abs(UsdGeom.GetStageMetersPerUnit(stage)-1)<1e-8,
            'need Z-up metre USD')
    # Kit may install viewport cameras in the session layer. Limit checks to
    # paths affecting the measured scene, including their ancestors.
    cov = settings['coverage']
    audited = cov['obstacle_roots']+cov['floor_colliders']+[a['prim'] for a in settings['registration_anchors']]
    for layer in stage.GetLayerStack():
        if layer==stage.GetRootLayer():
            break
        def check(path):
            if path.IsPrimPath():
                name = str(path)
                require(not any(under(name,p) or under(p,name) for p in audited),
                        'remove session override on audited geometry: '+name)
        layer.Traverse('/',check)
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(),[UsdGeom.Tokens.default_,UsdGeom.Tokens.render,UsdGeom.Tokens.proxy,UsdGeom.Tokens.guide])
    boxes,floors = {},set()
    for prim in stage.Traverse():
        name = str(prim.GetPath())
        require(not prim.IsInstance() and not prim.IsA(UsdGeom.PointInstancer) and prim.IsLoaded() and not prim.HasAPI(UsdPhysics.RigidBodyAPI) and
                not any(a.ValueMightBeTimeVarying() for a in prim.GetAttributes()
                        if a.GetName().startswith(('xformOp','points','extent','physics:collisionEnabled'))),
                'unloaded, animated or rigid prim: '+name)
        if not prim.HasAPI(UsdPhysics.CollisionAPI) or not UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get():
            continue
        if name in cov['floor_colliders']:
            from vehicle_core.clearance import floor_matches
            box = bounds.ComputeWorldBound(prim).ComputeAlignedRange()
            require(not box.IsEmpty() and floor_matches(box.GetMax()[2],settings['floor_z_m'],
                    settings.get('floor_clearance_m',.01)), 'floor height mismatch: '+name)
            floors.add(name)
            continue
        require(any(under(name,r) for r in cov['obstacle_roots']),'unclassified collider: '+name)
        box = bounds.ComputeWorldBound(prim).ComputeAlignedRange()
        require(not box.IsEmpty(),'missing bounds: '+name)
        boxes[name] = vector(list(box.GetMin())+list(box.GetMax()),6,name)
    require(floors==set(cov['floor_colliders']) and all(any(under(n,r) for n in boxes)
            for r in cov['obstacle_roots']),'missing floor or obstacle')
    return dict(schema=1,binding=binding(settings),dependencies=local_dependencies(usd),boxes=boxes)
