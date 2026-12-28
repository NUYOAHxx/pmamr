"""Drive the original PhysX joints. Never author chassis poses after insertion."""
from math import atan2, degrees, isfinite, pi
from pathlib import Path
from tempfile import TemporaryDirectory

from isaac_runtime.supplier import insert, convert_urdf
from vehicle_core.course import require, supplier_file
from vehicle_core.model import wrap
from vehicle_core.joint_drive import multiply, inverse, project


def quat(q):
    return [*q.GetImaginary(),q.GetReal()]


def read_body(path):
    import omni.physx
    return omni.physx.get_physx_interface().get_rigidbody_transformation(path)


class JointDrive:
    def __init__(self,scene,spec):
        from pxr import Usd, UsdGeom, UsdPhysics
        from vehicle_core.physics import bindings
        self.tmp = None
        stage,model,base = scene.stage,scene.model,scene.start
        self.stage,self.layer = stage,stage.GetEditTarget()
        self.model = model
        if 'physics' in spec:
            from isaac_runtime.dynamics import build
            self.mapping = bindings(model)
            self.body,controls = build(stage,scene.case,spec["physics"],scene.robot_path)
            self.attrs = {attr.GetPrim().GetName():attr for pair in controls for attr in pair if attr is not None}
            identity = dict(source='design',physics=spec['physics'])
        else:
            identity = self._supplier(scene,spec)
        transform = UsdGeom.Xformable(stage.GetPrimAtPath(self.body)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        transform.Orthonormalize()
        self.reference = dict(body_xyz=list(transform.ExtractTranslation()),body_xyzw=quat(transform.ExtractRotationQuat()),
                              base=[base.x,base.y,base.yaw],floor=scene.floor_z)
        self.axes = {}
        for key,row in self.mapping.items():
            joint = UsdPhysics.RevoluteJoint(self.attrs[row['name']].GetPrim())
            a,b = (str(rel.GetTargets()[0]) for rel in (joint.GetBody0Rel(),joint.GetBody1Rel()))
            require(all(stage.GetPrimAtPath(p).HasAPI(UsdPhysics.RigidBodyAPI) for p in (a,b)),
                    '关节必须连接两个可读取的刚体 · '+row['name'])
            self.axes[key] = (a,b,quat(joint.GetLocalRot0Attr().Get()),quat(joint.GetLocalRot1Attr().Get()),
                              'XYZ'.index(joint.GetAxisAttr().Get()),row['sign'])
        self.evidence = dict(mode='physical',body=self.body,reference=self.reference,joints=self.mapping,**identity)
        self.last = None
        self.positions = [0.]*len(model.wheels)
        self.angles = [0.]*len(model.wheels)
        self.steer_wait = 0.
        self.stall = [0.]*len(model.wheels)
        self.reverse = [0.]*len(model.wheels)

    def _supplier(self,scene,spec):
        source = supplier_file(spec)
        if source.suffix.lower()=='.urdf':
            self.tmp = TemporaryDirectory()
            source = convert_urdf(source,Path(self.tmp.name))
        self.mapping = spec["joints"]
        center = self.model.center(scene.start)
        rates,steering = {},{}
        for key,row in self.mapping.items():
            (steering if key.endswith('_steer') else rates)[row['name']] = 0
        d = dict(physics_scene=scene.case.settings['physics_scene_prim'], map_from_world=[0,0,0],
                 anchors=[],start_world=[center.x,center.y,center.yaw],rotation=spec['rotation'],
                 floor=scene.floor_z,body=spec['body'],rates=rates,steering=steering,
                 dimensions=[self.model.length,self.model.width,self.model.height])
        self.body, self.attrs = insert(self.stage,source,d,scene.robot_path)
        return dict(source='supplier',name=Path(spec['path']).name,sha256=spec['sha256'],rotation=spec['rotation'])

    def observe(self,dt):
        states = {}
        def read(path):
            if path not in states:
                s = read_body(path)
                require(s and s.get('ret_val'), '原车刚体反馈中断 · '+path)
                xyz,q = list(s['position']),list(s['rotation'])
                require(len(xyz)==3 and len(q)==4 and all(map(isfinite,xyz+q))
                        and abs(sum(v*v for v in q)-1)<1e-5,'原车刚体反馈异常')
                states[path] = xyz,q
            return states[path]
        xyz,q = read(self.body)
        self.data = dict(body_xyz=xyz,body_xyzw=q)
        self.raw = project(self.data,self.reference)
        values = {}
        for key,(a,b,q0,q1,axis,sign) in self.axes.items():
            rel = multiply(inverse(multiply(read(a)[1],q0)),multiply(read(b)[1],q1))
            values[key] = sign*wrap(2*atan2(rel[axis],rel[3]))
        last = self.last or values
        self.rates,self.turn_rates = [],[]
        for i,w in enumerate(self.model.wheels):
            spin = wrap(values[w.name]-last[w.name])
            require(abs(spin)<pi*.95, '原车轮角采样跳变')
            self.positions[i] += spin
            self.rates.append(spin/dt if dt else 0.)
            key = w.name+'_steer'
            self.angles[i] = values.get(key,0.)
            self.turn_rates.append(wrap(self.angles[i]-last.get(key,0.))/dt if dt else 0.)
        self.last = values

    def write(self,actual,previous,dt):
        self.data.update(target_rates=list(actual.rates),target_angles=list(actual.steers),
                         target_steer_rates=[(a-b)/dt for a,b in zip(actual.steers,previous.steers, strict=True)])
        try:
            self.guard(previous,actual,dt)
            for i,w in enumerate(self.model.wheels):
                for key,value in ((w.name,actual.rates[i]),(w.name+'_steer',actual.steers[i])):
                    if key in self.mapping:
                        row = self.mapping[key]
                        require(isfinite(value) and self.attrs[row['name']].Set(degrees(value)*row['sign']),
                                '无法写入物理关节 · '+key)
        except Exception:
            self.stop()
            raise

    def guard(self,previous,actual,dt):
        # Observations correspond to the previous target, including during reversal.
        for i,(target,rate) in enumerate(zip(previous.rates,self.rates,strict=True)):
            name = self.mapping[self.model.wheels[i].name]['name']
            self.stall[i] = self.stall[i]+dt if abs(target)>1 and abs(rate)<.05 else 0.
            self.reverse[i] = self.reverse[i]+dt if abs(target)>.5 and abs(rate)>.15 and target*rate<0 else 0.
            require(self.stall[i]<1.,'驱动轮堵转 · '+name+'，请检查驱动增益、制动器和关节映射')
            require(self.reverse[i]<.5,'轮速持续反向 · '+name+'，请检查轴向和驱动响应')
        error = max(abs(target-angle) for target,angle in zip(actual.steers,self.angles, strict=True))
        self.steer_wait = self.steer_wait+dt if error>.02 and actual.steers==previous.steers else 0.
        require(self.steer_wait<2.,'转向未对正，请检查舵关节和零位')

    def stop(self):
        from pxr import Usd
        with Usd.EditContext(self.stage,self.layer):
            failed = []
            for w in self.model.wheels:
                name = self.mapping[w.name]['name']
                try:
                    if not self.attrs[name].Set(0.):
                        failed.append(name)
                except Exception:
                    failed.append(name)
            require(not failed,'关节停轮失败 · '+','.join(failed))
