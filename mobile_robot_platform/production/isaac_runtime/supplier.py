"""Direct supplier trial. Open, author, drive and release the robot only inside Kit."""
from contextlib import ExitStack
import json
from math import degrees, hypot, isfinite
from pathlib import Path

from vehicle_core.course import digest, read_json, require, write_json
from vehicle_core.model import Pose

FORMATS = {".usd",".usda",".usdc",".usdz",".urdf"}
ROOT = "/MRP_Supplier"


def validate(d):
    require(d["mode"] in ("settle","drive") and 1<=d["duration"]<=30 and d["rotation"] in (0,90,180,270),
            "原车试验参数无效")
    rates = d["rates"]
    require(isinstance(rates,dict) and len(rates)<=32 and all(
        isinstance(k,str) and k.strip()==k and 0<len(k)<=128 and "/" not in k
        and type(v) in (int,float) and 0<abs(v)<=10 for k,v in rates.items()),
        "请填写唯一的关节名称及非零转速，范围 ±10 rad/s")
    require(bool(rates)==(d["mode"]=="drive"),"驱动试验需要填写轮关节转速，静置试验不发送转速")
    require(len(d["start_world"])==3 and all(isfinite(v) for v in [*d["start_world"],d["floor"]]),
            "起点无效")


def verify(root):
    config = read_json(root/"dynamics.json")
    d = config["supplier"]
    validate(d)
    require(config["usd"]==d["usd"] and Path(d["robot"]).suffix.lower() in FORMATS,"试验来源无效")
    for k,label in [("robot","车辆"),("usd","场景")]:
        path = Path(d[k])
        expected = d["robot_sha256" if k=="robot" else "scene_sha256"]
        require(path.is_absolute() and not path.is_symlink() and path.is_file() and digest(path)==expected,
                label+"根文件缺失或已变化，请重新准备原车试验")
    return d


def convert_urdf(path, folder):
    try:
        from isaacsim.asset.importer.urdf import _urdf
    except ImportError as exc:
        raise ValueError("请在 Isaac Sim 中启用 isaacsim.asset.importer.urdf 扩展") from exc
    dest = folder/"imported"/"robot.usd"
    dest.parent.mkdir()
    config = _urdf.ImportConfig()
    config.fix_base = False
    config.merge_fixed_joints = False
    config.import_inertia_tensor = True
    config.create_physics_scene = False
    config.make_default_prim = True
    importer = _urdf.acquire_urdf_interface()
    robot = importer.parse_urdf(str(path.parent),path.name,config)
    importer.import_robot(str(path.parent),path.name,robot,config,str(dest))
    require(dest.is_file(),"Isaac Sim 未生成车辆 USD，请检查 URDF、网格依赖和导入器日志")
    return dest


def insert(stage, path, d, prefix=ROOT):
    from pxr import Usd, UsdGeom as G, UsdPhysics as P, Gf
    require(not stage.GetPrimAtPath(prefix),"厂商试验路径已被占用")
    require(G.GetStageUpAxis(stage)=="Z" and abs(G.GetStageMetersPerUnit(stage)-1)<1e-8,
            "厂房必须为米制且 Z 向上")
    require(P.Scene.Get(stage,d["physics_scene"]),"厂房缺少指定的物理场景")
    transform = Pose(*d["map_from_world"])
    for anchor in d["anchors"]:
        p = stage.GetPrimAtPath(anchor["prim"])
        require(p and p.IsA(G.Xformable),"缺少场景配准锚点 "+anchor["prim"])
        v = G.Xformable(p).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
        mapped = transform.compose(Pose(v[0],v[1],0))
        require(hypot(mapped.x-anchor["map_xy"][0],mapped.y-anchor["map_xy"][1])<=.002,"场景配准偏差超过 2 mm")
    source = Usd.Stage.Open(str(path))
    require(source and not source.GetCompositionErrors(),"无法组合车辆图层，请核对依赖")
    root = source.GetDefaultPrim()
    if not root:
        roots = [p for p in source.GetPseudoRoot().GetChildren() if p.IsA(G.Xformable) and not p.IsA(G.Camera)]
        require(len(roots)==1,"车辆 USD 需要明确的 defaultPrim")
        root = roots[0]
    require(root.IsA(G.Xformable),"车辆根节点必须支持位置变换")
    require(P.GetStageKilogramsPerUnit(source)==P.GetStageKilogramsPerUnit(stage),"车辆和厂房质量单位不一致")
    # Physics distances and drive limits are not all affected by an ancestor scale.
    require(abs(G.GetStageMetersPerUnit(source)-1)<1e-8,"原车动力学试验需要米制 USD，请先统一物理单位")
    wrapper = G.Xform.Define(stage,prefix)
    xyz = wrapper.AddTranslateOp()
    x,y,yaw = d["start_world"]
    heading = wrapper.AddRotateZOp()
    heading.Set(d["rotation"])
    if G.GetStageUpAxis(source)=="Y":
        wrapper.AddRotateXOp().Set(90.)
    ref = stage.DefinePrim(prefix+"/Vehicle")
    require(ref.GetReferences().AddReference(str(path),root.GetPath()),"车辆引用失败")
    stage.Load(ref.GetPath())
    require(not stage.GetCompositionErrors(),"车辆或场景引用不完整")
    bodies,colliders,controls,children = [],[],{},set()
    for p in Usd.PrimRange(ref,Usd.TraverseInstanceProxies()):
        require(not p.IsA(P.Scene),"车辆根节点内不能包含第二个物理场景")
        if p.IsA(G.Xformable):
            require(not G.Xformable(p).GetResetXformStack(),"车辆含重置父变换的节点，无法保证放置位置")
        if p.HasAPI(P.RigidBodyAPI) and P.RigidBodyAPI(p).GetRigidBodyEnabledAttr().Get():
            require(not P.RigidBodyAPI(p).GetKinematicEnabledAttr().Get(),"原车含运动学刚体，不能执行动态测试")
            bodies.append(p)
        if p.HasAPI(P.CollisionAPI) and P.CollisionAPI(p).GetCollisionEnabledAttr().Get():
            colliders.append(p)
        if not p.IsA(P.Joint):
            continue
        joint = P.Joint(p)
        targets = [rel.GetTargets() for rel in (joint.GetBody0Rel(),joint.GetBody1Rel())]
        require(all(len(paths)==1 and paths[0].HasPrefix(ref.GetPath()) and stage.GetPrimAtPath(paths[0])
                    for paths in targets),"存在悬空或固定到世界的关节 "+str(p.GetPath()))
        children.add(targets[1][0])
        for kind in ("angular","linear"):
            if p.HasAPI(P.DriveAPI,kind):
                drive = P.DriveAPI(p,kind)
                attr = drive.GetTargetVelocityAttr()
                if attr and attr.Get():
                    require(not p.IsInstanceProxy() and drive.CreateTargetVelocityAttr().Set(0.),
                            "无法复位原驱动目标")
        name = p.GetName()
        if name in d.get("steering",{}):
            require(name not in controls and p.IsA(P.RevoluteJoint) and not p.IsInstanceProxy()
                    and joint.GetJointEnabledAttr().Get() and p.HasAPI(P.DriveAPI,"angular"),
                    "舵关节重名、不可编辑或缺少角驱动 "+name)
            drive = P.DriveAPI(p,"angular")
            require(drive.GetStiffnessAttr().Get()>0 and drive.GetDampingAttr().Get()>0
                    and drive.GetMaxForceAttr().Get()>0, "舵关节需要带阻尼的位置驱动 "+name)
            controls[name] = drive.CreateTargetPositionAttr()
            controls[name].Set(0.)
        if name in d["rates"]:
            require(name not in controls and p.IsA(P.RevoluteJoint) and not p.IsInstanceProxy()
                    and joint.GetJointEnabledAttr().Get() and p.HasAPI(P.DriveAPI,"angular"),
                    "轮关节重名、不可编辑或缺少角驱动 "+name)
            drive = P.DriveAPI(p,"angular")
            require(drive.GetDampingAttr().Get()>0 and drive.GetMaxForceAttr().Get()>0
                    and drive.GetStiffnessAttr().Get()==0, "请将轮关节设为速度驱动 "+name)
            controls[name] = drive.CreateTargetVelocityAttr()
    require(bodies and colliders,"车辆需要实际刚体和碰撞体，未生成替代车辆")
    body_paths = {p.GetPath() for p in bodies}
    require(all(any(a in body_paths for a in p.GetPath().GetPrefixes()) for p in colliders),
            "车辆碰撞体必须隶属于动态刚体")
    required = set(d["rates"]) | set(d.get("steering",{}))
    require(set(controls)==required,"找不到轮关节或转向关节 "+"、".join(required-controls.keys()))
    # Place the collision envelope, independent of the vendor root pivot.
    cache = G.BBoxCache(Usd.TimeCode.Default(),["default","render","proxy","guide"],False,True)
    bounds = Gf.Range3d()
    for p in colliders:
        if p.IsA(G.Boundable):
            bounds.UnionWith(cache.ComputeWorldBound(p).ComputeAlignedRange())
    require(not bounds.IsEmpty(),"无法确定车辆碰撞外廓")
    center,low = bounds.GetMidpoint(),bounds.GetMin()
    if "dimensions" in d:
        require(all(0 < actual <= configured+.0001 for actual,configured in zip(bounds.GetSize(),d["dimensions"], strict=True)),
                "原车碰撞体超出设置的车体尺寸，请检查方向、长宽高与附件")
    heading.Set(degrees(yaw)+d["rotation"])
    delta = Pose(x,y,yaw).compose(Pose(-center[0],-center[1],0))
    xyz.Set(Gf.Vec3d(delta.x,delta.y,d["floor"]+.003-low[2]))
    if "body" in d:
        matches = [p for p in bodies if p.GetName()==d["body"]]
        require(len(matches)==1,"底盘刚体名称不存在或重复 · "+d["body"])
        return str(matches[0].GetPath()),controls
    # Prefer the articulation base, otherwise the heaviest authored body.
    body = max(bodies,key=lambda p: (p.HasAPI(P.ArticulationRootAPI),p.GetPath() not in children,
               (P.MassAPI(p).GetMassAttr().Get() or 0) if p.HasAPI(P.MassAPI) else 0))
    return str(body.GetPath()),controls


class NativeTrial:
    supplier_trial = True
    def __init__(self,host,root):
        self.host,self.root,self.stack = host,root,ExitStack()
        self.closed = self.claimed = self.complete = False
        self.channels,self.fault,self.steps = {},None,0
        self.start = self.first = self.previous = None
        self.elapsed = self.travel = self.shift = self.motion = self.drift = 0.
        self.test_start = None
        self.phase = "等待启动"

    def arm(self):
        self.d = verify(self.root)
        self.host.check_stage(Path(self.d["usd"]))
        (self.root/"bench.started").touch(exist_ok=False)
        self.claimed = True
        path = Path(self.d["robot"])
        if path.suffix.lower()==".urdf":
            path = convert_urdf(path,self.root)
        self.host.attach(self.stack)
        with self.host.edit():
            self.body,self.controls = insert(self.host.stage,path,self.d)
        self.stream = self.stack.enter_context((self.root/"physx.jsonl").open("x"))
        self.host.subscribe(self.stack,self.physics)

    def status(self):
        return dict(model=Path(self.d["robot"]).name,phase=self.phase,seconds=self.elapsed,
                    travel=self.travel,body=self.body,rates=self.d["rates"],motion=self.motion,drift=self.drift)

    def physics(self,dt):
        if self.fault or self.complete:
            return
        try:
            import omni.physx
            self.host.check_active()
            now = self.host.sim_seconds()
            if self.start is None:
                self.start = now
            require(0<dt<=.05 and (not self.steps or abs(now-self.last-dt)<1e-5),"PhysX 时钟异常")
            self.last = now
            self.steps += 1
            self.elapsed = now-self.start
            t = self.elapsed-1
            active = 0<=t<self.d["duration"]
            self.phase = "落地稳定" if t<0 else ("驱动" if self.controls else "静置") if active else "停轮观察"
            with self.host.edit():
                for name,attr in self.controls.items():
                    require(attr.Set(degrees(self.d["rates"][name]) if active else 0.),"写入轮速失败")
            state = omni.physx.get_physx_interface().get_rigidbody_transformation(self.body)
            require(state["ret_val"],"未获得原车刚体反馈")
            point = list(state["position"])
            if self.first is None:
                self.first = point
            if self.previous:
                distance = hypot(point[0]-self.previous[0],point[1]-self.previous[1])
                self.travel += distance
                if self.test_start is not None and t-dt < self.d["duration"]:
                    self.motion += distance
            if active and self.test_start is None:
                self.test_start = point
            if self.test_start is not None:
                self.drift = max(self.drift,hypot(point[0]-self.test_start[0],point[1]-self.test_start[1]))
            self.previous = point
            self.shift = hypot(point[0]-self.first[0],point[1]-self.first[1])
            self.stream.write(json.dumps(dict(self.status(),xyz=point,xyzw=list(state["rotation"])),allow_nan=False)+"\n")
            require(abs(point[2]-self.first[2])<.3,"原车高度变化异常，请检查地面和碰撞体")
            if t>=self.d["duration"]+1:
                require(not self.controls or self.motion>.002,"未观察到车体移动，请复核驱动配置和轮速方向")
                self.complete = True
        except Exception as exc:
            self.fault = str(exc) or type(exc).__name__

    def update(self):
        if self.fault or self.complete:
            self.close(self.fault)
        else:
            self.host.check_active()
            require(not self.steps or self.host.playing(),"原车试验时间线已暂停")

    def close(self,reason=None):
        if self.closed:
            return
        self.closed = True
        self.fault = reason or self.fault or (None if self.complete else "原车试验提前结束")
        self.stack.close()
        if self.claimed:
            write_json(self.root/"bench_result.json",dict(status="failed" if self.fault else "recorded",
                       fault=self.fault,travel_m=self.travel,displacement_m=self.shift,steps=self.steps,
                       test_travel_m=self.motion,max_offset_m=self.drift,body=getattr(self,"body","")))
