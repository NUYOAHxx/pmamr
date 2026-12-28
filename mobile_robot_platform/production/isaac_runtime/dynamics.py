"""Full Kit PhysX validation bench. Drive recorded wheel targets, never body poses."""
from bisect import bisect_right
from contextlib import ExitStack
import json
from math import atan2,cos,degrees,hypot,sin,tan
from pathlib import Path

from vehicle_core.course import digest,read_json,require,verify_run,write_json
from vehicle_core.model import Pose,raw_pose,wrap
from vehicle_core.casters import layout
from vehicle_core.visual import roller_train
from vehicle_core.geometry import surface as mesh_surface


from vehicle_core.physics import COM, INERTIA, principal, parameters


def prepare(config,root):
    from evaluation.verify import evaluate
    data = read_json(config)
    source = (config.parent/data['run']).resolve()
    case = verify_run(source)
    require('fleet' not in case.settings and not case.settings.get('parked'),'use a solo run without parked vehicles')
    parameters(case.model,data['physics'])
    proof = evaluate(source)
    require(proof['status']=='passed','only verified wheel commands may drive the bench')
    root.mkdir(mode=0o700)
    write_json(root/'dynamics.json',dict(run=str(source),physics=data['physics'],raw=proof['raw_sha256'],
                                         manifest=digest(source/'manifest.json')))


class Trace:
    def __init__(self,path):
        with path.open() as stream:
            self.rows = [row for row in map(json.loads,stream) if row['phase'] in ('nav','nav_stop','fine','insert','settle','exit','turn','depart')]
        require(self.rows and self.rows[-1]['phase'] in ('settle','exit','turn','depart'),'no complete drive trace')
        self.times = [(r['stamp_ns']-self.rows[0]['stamp_ns'])/1e9 for r in self.rows]

    def at(self,t):
        return self.rows[max(0,bisect_right(self.times,t)-1)]


def wheel_slip(before,after,wheel,dt):
    # Project measured wheel-centre displacement onto its rolling direction.
    # Local Y component of inverse(previous quaternion) * current quaternion.
    a,b,c,d = before['rotation']
    x,y,z,w = after['rotation']
    dy = d*y-b*w-c*x+a*z
    real = a*x+b*y+c*z+d*w
    rate = wrap(2*atan2(dy,real))/dt
    dx,dy = [(v-u)/dt for u,v in zip(before['position'][:2],after['position'][:2], strict=True)]
    axis_x,axis_y = 2*(a*b-c*d),1-2*(a*a+c*c)
    rolling = axis_y*dx-axis_x*dy
    lateral = axis_x*dx+axis_y*dy
    slip = wheel.radius*rate-rolling-wheel.roller_hand*tan(wheel.roller_angle)*lateral
    return dict(omega_rad_s=rate,slip_m_s=slip)


def build(stage,case,p,root='/MRP_PhysX'):
    from pxr import Gf,UsdGeom,UsdPhysics as P,UsdShade
    m = case.model
    start = case.map_from_world.inverse().compose(m.base(case.start))
    parameters(m,p)
    require(not stage.GetPrimAtPath(root),'physical vehicle root in use')
    UsdGeom.Xform.Define(stage,root)
    mat = UsdShade.Material.Define(stage,root+'/Rubber')
    surface = P.MaterialAPI.Apply(mat.GetPrim())
    surface.CreateStaticFrictionAttr(float(p['static_mu']))
    surface.CreateDynamicFrictionAttr(float(p['dynamic_mu']))
    surface.CreateRestitutionAttr(0.)
    bodies = []
    def rigid(name,x,y,z,yaw,mass):
        point = start.compose(Pose(x,y,yaw))
        obj = UsdGeom.Xform.Define(stage,root+'/'+name)
        obj.AddTranslateOp().Set(Gf.Vec3d(point.x,point.y,case.settings['floor_z_m']+z+.003))
        obj.AddRotateZOp().Set(degrees(point.yaw))
        prim = obj.GetPrim()
        P.RigidBodyAPI.Apply(prim)
        P.MassAPI.Apply(prim).CreateMassAttr(float(mass))
        if bodies:
            P.FilteredPairsAPI.Apply(prim).CreateFilteredPairsRel().SetTargets([b.GetPath() for b in bodies])
        bodies.append(prim)
        return prim
    def shape(body,kind,size,off=(0,0,0),rubber=False,name='Geometry'):
        obj = kind.Define(stage,str(body.GetPath())+'/'+name)
        obj.AddTranslateOp().Set(Gf.Vec3d(*off))
        if kind==UsdGeom.Cube:
            obj.CreateSizeAttr(1.)
            obj.AddScaleOp().Set(Gf.Vec3f(*size))
        else:
            obj.CreateRadiusAttr(size[0])
            if kind==UsdGeom.Cylinder:
                obj.CreateAxisAttr('Y')
                obj.CreateHeightAttr(size[1])
        P.CollisionAPI.Apply(obj.GetPrim())
        if rubber:
            UsdShade.MaterialBindingAPI.Apply(obj.GetPrim()).Bind(mat,materialPurpose='physics')
    def joint(kind,name,parent,child,anchor,yaw=0.,axis=None):
        j = kind.Define(stage,root+'/J_'+name)
        j.CreateBody0Rel().SetTargets([parent.GetPath()])
        j.CreateBody1Rel().SetTargets([child.GetPath()])
        j.CreateLocalPos0Attr(Gf.Vec3f(*anchor))
        j.CreateLocalPos1Attr(Gf.Vec3f(0))
        j.CreateLocalRot0Attr(Gf.Quatf(cos(yaw/2),0,0,sin(yaw/2)))
        if axis:
            j.CreateAxisAttr(axis)
        return j
    body = rigid('Base',0,0,0,0,p['body_kg'])
    if COM <= p.keys():
        mass = P.MassAPI(body)
        mass.CreateCenterOfMassAttr(Gf.Vec3f(m.center_x+p["com_x_mm"]*.001,
                                             m.center_y+p["com_y_mm"]*.001,p["com_z_mm"]*.001))
        if INERTIA <= p.keys():
            values,axes = principal(p)
            mass.CreateDiagonalInertiaAttr(Gf.Vec3f(*values.tolist()))
            rotation = Gf.Matrix3d(*axes.T.flatten().tolist()).ExtractRotation().GetQuat()
            mass.CreatePrincipalAxesAttr(Gf.Quatf(rotation))
    from vehicle_core.sensor_mount import body_boxes, parts as mount_parts
    for key,(x0,y0,z0,x1,y1,z1) in body_boxes(m):
        shape(body,UsdGeom.Cube,(x1-x0,y1-y0,z1-z0),
              ((x0+x1)/2,(y0+y1)/2,(z0+z1)/2),name=key)
    for part in mount_parts(m):
        path = str(body.GetPath())+'/'+part.name
        if part.cylinder:
            sensor = UsdGeom.Cylinder.Define(stage,path)
            sensor.CreateRadiusAttr(part.size[0]/2)
            sensor.CreateHeightAttr(part.size[2])
            sensor.CreateAxisAttr('Z')
        else:
            sensor = UsdGeom.Cube.Define(stage,path)
            sensor.CreateSizeAttr(1.)
        sensor.AddTranslateOp().Set(Gf.Vec3d(*part.position))
        if part.cylinder:
            sensor.AddOrientOp().Set(Gf.Quatf(part.rotation[3],Gf.Vec3f(*part.rotation[:3])))
        else:
            sensor.AddScaleOp().Set(Gf.Vec3f(*part.size))
        P.CollisionAPI.Apply(sensor.GetPrim())
    if m.payload:
        l,w,h,dx,dy = m.payload
        xyz = m.center_x+dx,m.center_y+dy,m.height+h/2
        cargo = rigid('Cargo',*xyz,0,p['cargo_kg'])
        shape(cargo,UsdGeom.Cube,(l,w,h))
        joint(P.FixedJoint,'Cargo',body,cargo,xyz)
    controls = []
    for wheel in m.wheels:
        name,r = wheel.name,wheel.radius
        origin = wheel.x,wheel.y,r
        parent,anchor,yaw,steering = body,origin,wheel.yaw,None
        if wheel.steer_rate:
            parent = rigid(name+'Steer',*origin,yaw,.2)
            shape(parent,UsdGeom.Sphere,(.01,))
            j = joint(P.RevoluteJoint,name+'Steer',body,parent,origin,yaw,'Z')
            j.CreateLowerLimitAttr(degrees(wheel.steer_min))
            j.CreateUpperLimitAttr(degrees(wheel.steer_max))
            steering = P.DriveAPI.Apply(j.GetPrim(),'angular')
            steering.CreateStiffnessAttr(200.)
            steering.CreateDampingAttr(20.)
            steering.CreateMaxForceAttr(float(p['torque_nm']))
            anchor,yaw = (0.,0.,0.),0.
        rollers = bool(wheel.roller_hand or m.name=='orthogonal_omni')
        rotor = rigid(name,*origin,wheel.yaw,p['wheel_kg']*(.8 if rollers else 1.))
        shape(rotor,UsdGeom.Cylinder,(r*(.74 if rollers else 1.),wheel.width),rubber=True)
        j = joint(P.RevoluteJoint,name, parent,rotor,anchor,yaw,'Y')
        motor = P.DriveAPI.Apply(j.GetPrim(),'angular')
        motor.CreateDampingAttr(float(p['drive_damping']))
        motor.CreateMaxForceAttr(float(p['torque_nm']))
        controls.append((motor.CreateTargetVelocityAttr(0.),steering.CreateTargetPositionAttr(0.) if steering else None))
        if rollers:
            # Use the same barrel shape, stagger and axle orientation as the design.
            parts = [part for part in roller_train(m,wheel) if part.name.startswith('Roller')]
            for part in parts:
                dx,dy,dz = part.position
                label = name+part.name
                c,s = cos(wheel.yaw),sin(wheel.yaw)
                roller = rigid(label,wheel.x+dx*c-dy*s,wheel.y+dx*s+dy*c,r+dz,
                               wheel.yaw,p['wheel_kg']*.2/len(parts))
                geom = UsdGeom.Mesh.Define(stage,str(roller.GetPath())+'/Geometry')
                points,faces = mesh_surface(part.size,cylinder=True,corner=part.corner)
                geom.CreatePointsAttr([Gf.Vec3f(*v) for v in points])
                geom.CreateFaceVertexCountsAttr([len(f) for f in faces])
                geom.CreateFaceVertexIndicesAttr([i for f in faces for i in f])
                geom.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
                frame = Gf.Quatf(part.rotation[3],Gf.Vec3f(*part.rotation[:3]))
                geom.AddOrientOp().Set(frame)
                P.CollisionAPI.Apply(geom.GetPrim())
                P.MeshCollisionAPI.Apply(geom.GetPrim()).CreateApproximationAttr('convexHull')
                UsdShade.MaterialBindingAPI.Apply(geom.GetPrim()).Bind(mat,materialPurpose='physics')
                j = joint(P.RevoluteJoint,label,rotor,roller,part.position,axis='Z')
                j.GetLocalRot0Attr().Set(frame)
                j.CreateLocalRot1Attr(frame)
    for c in layout(m):
        # No motor or position target on either passive degree of freedom.
        pivot = (c.x,c.y,c.height-.016)
        fork = rigid(c.name+'Fork',*pivot,0.,.35)
        shape(fork,UsdGeom.Cube,(.062,c.width+.018,.008),(0.,0.,-.013))
        joint(P.RevoluteJoint,c.name+'Swivel',body,fork,pivot,axis='Z')
        rotor = rigid(c.name+'Wheel',c.x-c.trail,c.y,c.radius,0.,.45)
        shape(rotor,UsdGeom.Cylinder,(c.radius,c.width-.004),rubber=True)
        joint(P.RevoluteJoint,c.name+'Roll',fork,rotor,(-c.trail,0.,c.radius-pivot[2]),axis='Y')
    return str(body.GetPath()),controls


class Bench:
    def __init__(self,host,root):
        self.host,self.root,self.stack = host,root,ExitStack()
        self.fault,self.closed,self.channels = None,False,{}
        self.start = self.previous = None
        self.complete = False
        self.peak = self.travel = self.peak_slip = self.peak_rate = 0.
        self.rotors = {}
        self.steps = 0
        self.claimed = False

    def arm(self):
        require(not any((self.root/name).exists() for name in ('physx.jsonl', 'bench_result.json')),
                'bench evidence already exists')
        (self.root/'bench.started').touch(exist_ok=False)
        self.claimed = True
        cfg = read_json(self.root/'dynamics.json')
        source = Path(cfg['run'])
        self.case = verify_run(source)
        from evaluation.verify import evaluate
        require(evaluate(source)['status']=='passed' and 'fleet' not in self.case.settings
                and not self.case.settings.get('parked'),'invalid solo reference')
        require(digest(source/'manifest.json')==cfg['manifest'] and digest(source/'raw_gt.jsonl')==cfg['raw'],
                'changed reference evidence')
        self.trace = Trace(source/'raw_gt.jsonl')
        self.host.check_stage(self.case.assets['usd'])
        self.host.attach(self.stack)
        self.stream = self.stack.enter_context((self.root/'physx.jsonl').open('x'))
        with self.host.edit():
            self.body,self.controls = build(self.host.stage,self.case,parameters(self.case.model,cfg['physics']))
        self.host.subscribe(self.stack,self.physics)

    def physics(self,dt):
        if self.fault or self.complete:
            return
        try:
            import omni.physx
            self.host.check_active()
            now = self.host.sim_seconds()
            if self.start is None:
                self.start = now
            require(0<dt<=.05 and (not self.steps or abs(now-self.last-dt)<1e-5),'bench physics clock mismatch')
            self.last = now
            self.steps += 1
            t = now-self.start-1.
            target = self.trace.at(t)
            with self.host.edit():
                for i,(motor,steer) in enumerate(self.controls):
                    rate = target['wheel_rad_s'][i]*self.case.model.wheels[i].motor_sign if t>=0 else 0.
                    require(motor.Set(degrees(rate)),'wheel drive target write failed')
                    if steer is not None:
                        require(steer.Set(degrees(target['steer_rad'][i])),'steer target write failed')
            state = omni.physx.get_physx_interface().get_rigidbody_transformation(self.body)
            require(state['ret_val'],'no PhysX chassis transform')
            slips = {}
            for wheel in self.case.model.wheels:
                rotor = omni.physx.get_physx_interface().get_rigidbody_transformation('/MRP_PhysX/'+wheel.name)
                require(rotor['ret_val'],'wheel transform missing')
                current = dict(position=list(rotor['position']),rotation=list(rotor['rotation']))
                if wheel.name in self.rotors:
                    data = wheel_slip(self.rotors[wheel.name],current,wheel,dt)
                    slips[wheel.name] = data
                    if t>=0:
                        self.peak_slip = max(self.peak_slip,abs(data['slip_m_s']))
                        self.peak_rate = max(self.peak_rate,abs(data['omega_rad_s']))
                self.rotors[wheel.name] = current
            raw = dict(xyz=list(state['position']),xyzw=list(state['rotation']))
            point = self.case.model.center(raw_pose(raw))
            expected = self.case.model.center(raw_pose(target))
            error = hypot(point.x-expected.x,point.y-expected.y)
            if self.previous and t>=0:
                self.travel += hypot(point.x-self.previous.x,point.y-self.previous.y)
            self.previous = point
            self.peak = max(self.peak,error)
            self.stream.write(json.dumps(dict(raw,elapsed_s=t,wheels=slips,reference_seq=target['seq'],error_m=error,
                yaw_error_rad=wrap(point.yaw-expected.yaw)),allow_nan=False)+'\n')
            require(abs(raw['xyz'][2]-self.case.settings['floor_z_m'])<.1 and
                    hypot(*raw['xyzw'][:2])<.25,'chassis fell, climbed or tilted excessively')
            if t>self.trace.times[-1]+1.:
                require(self.travel>.02 and self.peak_rate>.1,'no driven physical movement observed')
                self.complete = True
        except Exception as exc:
            self.fault = str(exc) or type(exc).__name__

    def update(self):
        if self.fault or self.complete:
            self.close(self.fault)
        else:
            self.host.check_active()
            if self.steps:
                require(self.host.playing(),'bench paused')

    def close(self,reason=None):
        if not self.closed:
            self.closed,self.fault = True,reason
            self.stack.close()
            if not self.claimed:
                return
            if not self.complete and not reason:
                self.fault = reason = 'bench stopped before completion'
            write_json(self.root/'bench_result.json',dict(status='failed' if reason else 'recorded',
                       fault=reason,travel_m=self.travel,peak_tracking_error_m=self.peak,
                       peak_wheel_slip_m_s=self.peak_slip,steps=self.steps))


if __name__=='__main__':
    import argparse
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--config',required=True,type=Path)
    cli.add_argument('--root',required=True,type=Path)
    args = cli.parse_args()
    prepare(args.config.resolve(),args.root.resolve())
