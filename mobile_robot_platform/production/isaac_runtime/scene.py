"""USD stage, raw world pose and PhysX query adapter for Isaac Sim 5.1.0."""
from copy import copy
from types import SimpleNamespace
from math import cos, degrees, radians, sin
from pathlib import Path
import time

import carb
import omni.physx
import omni.usd
from isaacsim.core.utils.stage import is_stage_loading
from pxr import Gf, Sdf, Tf, Usd, UsdGeom, UsdPhysics, UsdUtils

from vehicle_core.course import DT, digest, require, under
from vehicle_core.clearance import chassis_probes, floor_matches, validate_machines
from vehicle_core.model import Pose, raw_pose
from vehicle_core.perception import SCAN_RANGE_MIN, SCAN_RANGE_MAX, sample_rings, scan_heights
from vehicle_core.visual import body_parts, housing, wheel_parts, fork_parts, frame_bottom
from vehicle_core.geometry import surface
from vehicle_core.casters import layout, modules
from vehicle_core.traffic import parked_vehicles


def local_dependencies(root):
    """Check authored layer links before composing the stage, then hash resolved assets."""
    pending = [root]
    seen = set()
    while pending:
        path = pending.pop()
        if path in seen:
            continue
        seen.add(path)
        sublayers, references, payloads = UsdUtils.ExtractExternalReferences(str(path))
        for reference in sublayers + references + payloads:
            require('://' not in reference and not reference.startswith('anon:'), f'non-local USD reference: {reference}')
            target = (path.parent / reference).resolve(strict=True)
            if target.suffix.lower() in ('.usd', '.usda', '.usdc'):
                pending.append(target)
    layers, assets, unresolved = UsdUtils.ComputeAllDependencies(Sdf.AssetPath(str(root)))
    require(not unresolved, f'unresolved USD dependencies: {unresolved}')
    dependencies = {str(root), *(layer.realPath for layer in layers), *assets}
    manifest = {}
    for resolved in sorted(dependencies):
        path = Path(resolved)
        require(path.is_absolute() and path.is_file(), f'non-local or non-file USD dependency: {resolved}')
        manifest[str(path.resolve())] = digest(path)
    return manifest


def preview(stage, model, center, floor):
    """Visual-only instance on the caller's temporary layer. No physics or case edits."""
    from math import hypot, pi
    require(UsdGeom.GetStageUpAxis(stage) == UsdGeom.Tokens.z and
            abs(UsdGeom.GetStageMetersPerUnit(stage)-1.) < 1e-9, 'preview requires Z-up metres')
    vehicle = Scene.__new__(Scene)
    vehicle.stage, vehicle.model, vehicle.floor_z = stage, model, floor
    vehicle.world_from_map = Pose(0., 0., 0.)
    vehicle.insert_vehicle(SimpleNamespace(robot='Preview', start=center, goal=center))
    x0,y0,x1,y1 = model.envelope
    radius = max(hypot(*corner) for corner in model.footprint)
    for key, points, color in (
            ('Envelope', [(x0,y0),(x1,y0),(x1,y1),(x0,y1),(x0,y0)], (1., .65, .05)),
            ('Turn', [(radius*cos(i*pi/48), radius*sin(i*pi/48)) for i in range(97)], (.1,.9,1.))):
        curve = UsdGeom.BasisCurves.Define(stage, vehicle.robot_path+'/'+key)
        curve.CreateTypeAttr(UsdGeom.Tokens.linear)
        curve.CreateCurveVertexCountsAttr([len(points)])
        curve.CreatePointsAttr([Gf.Vec3f(x,y,.025) for x,y in points])
        curve.CreateWidthsAttr([.009])
        curve.SetWidthsInterpolation(UsdGeom.Tokens.constant)
        curve.CreateDisplayColorAttr([Gf.Vec3f(*color)])


# Kit and Replicator create these ancestors separately, before the typed prim.
_RENDER_SCOPES = {'/Render', '/Render/OmniverseKit', '/Render/OmniverseKit/HydraTextures',
                  '/Render/Products', '/Render/Vars', '/Render/Settings'}


_RENDER_TYPES = {'RenderProduct', 'RenderSettings', 'RenderVar'}


def _render_property(prim, name):
    return (name in prim.GetPrimDefinition().GetPropertyNames() or
            name.startswith(('omni:kit:', 'omni:render:', 'omni:rtx:', 'rtx:', 'outputs:')))


def _viewport_product(prim, detail=None):
    path = prim.GetPath()
    if (str(path.GetParentPath()) != '/Render/OmniverseKit/HydraTextures'
            or not path.name.startswith('omni_kit_widget_viewport_')
            or prim.GetTypeName() not in ('', 'Scope', 'RenderProduct')):
        return False
    # Allow known rendering schemas only. USD registers CollisionAPI as PhysicsCollisionAPI.
    schemas = prim.GetPrimTypeInfo().GetAppliedAPISchemas()
    ok = all(s.startswith('OmniRtx') for s in schemas)
    if detail is not None:
        detail.append(('schemas', sorted(schemas)))
    if not ok:
        return False
    for prop in prim.GetAuthoredProperties():
        if not _viewport_property(prim, prop.GetName()):
            if detail is not None:
                detail.append(('property', prop.GetName()))
            return False
    return True


def _viewport_property(prim, key):
    return (key in ('orderedVars', 'viewPickingId', 'viewportHandle')
            or key.startswith('viewport:') or _render_property(prim, key))


def _render_prim(prim):
    if _viewport_product(prim):
        return True
    kind = prim.GetTypeName()
    if kind in ('', 'Scope') and str(prim.GetPath()) in _RENDER_SCOPES:
        return not prim.GetPrimTypeInfo().GetAppliedAPISchemas() and not prim.GetAuthoredProperties()
    return (kind in _RENDER_TYPES and
            not prim.GetPrimTypeInfo().GetAppliedAPISchemas() and
            all(_render_property(prim, prop.GetName()) for prop in prim.GetAuthoredProperties()))


class Scene:
    def __init__(self, app, case, others=(), *, existing_stage=None):
        self.case = case
        self.model = case.model
        self.floor_z = case.settings['floor_z_m']
        self.floor_clearance = case.settings['floor_clearance_m']
        self.coverage = case.settings['coverage']
        self.floors = set(self.coverage['floor_colliders'])
        self.obstacles = self.coverage['obstacle_roots']
        self.dependencies = local_dependencies(case.assets['usd'])
        if 'height_profile' in case.assets:
            from vehicle_core.course import read_json
            profile = read_json(case.assets['height_profile'])
            require(profile['dependencies']==self.dependencies,'height profile dependency mismatch')
        self.stage = existing_stage
        self.render_paths = []
        if existing_stage is None:
            context = omni.usd.get_context()
            require(context.open_stage(str(case.assets['usd'])), 'Isaac could not open the local USD')
            deadline = time.monotonic() + 120
            while is_stage_loading():
                require(app.is_running() and time.monotonic() < deadline, 'USD loading timed out')
                app.update()
            self.stage = context.get_stage()
        require(UsdGeom.GetStageUpAxis(self.stage) == UsdGeom.Tokens.z and
                abs(UsdGeom.GetStageMetersPerUnit(self.stage) - 1.0) < 1e-9,
                'formal USD must be Z-up with one metre per stage unit')
        physics = case.settings['physics_scene_prim']
        self.world_from_map = case.map_from_world.inverse()
        self.static_margin = case.settings['clearance_m']['static']
        self.vehicles = {case.robot: self}
        for other in others:
            child = copy(self)
            child.case, child.model = other, other.model
            self.vehicles[other.robot] = child
        self.parked = parked_vehicles(case.settings)
        parked_visuals = []
        for name, (model, base) in self.parked.items():
            child = copy(self)
            child.model = model
            row = next(r for r in case.settings['parked'] if r['robot'] == name)
            child.case = SimpleNamespace(robot=name, settings=row, start=model.center(base), goal=model.center(base))
            parked_visuals.append(child)
        self.parked_visuals = parked_visuals
        # The stage and coverage rules are shared. Only the vertical band varies.
        # Never reuse an audit across different heights or separate attachments.
        audits = {}
        for vehicle in (*self.vehicles.values(), *parked_visuals):
            band = vehicle.model.bottom_z, vehicle.model.envelope_height
            if band not in audits:
                audits[band] = vehicle.audit_static_stage(physics)
            vehicle.collisions = audits[band]
        if 'height_profile' in case.assets:
            observed = {name for group in self.collisions['obstacles'].values() for name in group}
            require(set(profile['boxes'])==observed,'height profile collider set differs from current stage')
            bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(),[UsdGeom.Tokens.default_,UsdGeom.Tokens.render,
                                                              UsdGeom.Tokens.proxy,UsdGeom.Tokens.guide])
            for name,expected in profile['boxes'].items():
                b = bounds.ComputeWorldBound(self.stage.GetPrimAtPath(name)).ComputeAlignedRange()
                actual = list(b.GetMin())+list(b.GetMax())
                require(not b.IsEmpty() and all(abs(a-v)<1e-6 for a,v in zip(actual,expected, strict=True)),
                        'changed height bounds: '+name)
        # KitHost already scopes attached vehicle writes to its temporary course layer.
        if existing_stage is None:
            self.stage.SetEditTarget(Usd.EditTarget(self.stage.GetSessionLayer()))
        for vehicle in (*self.vehicles.values(), *parked_visuals):
            vehicle.insert_vehicle(vehicle.case)
        roots = tuple(v.robot_path for v in self.vehicles.values() if v.physical)
        for vehicle in (*self.vehicles.values(), *parked_visuals):
            vehicle.dynamic_roots = roots
        self.changed_environment = None
        if existing_stage is not None:
            self._watch_stage()
            return
        from isaacsim.core.api import SimulationContext
        self.simulation = SimulationContext(physics_dt=DT, rendering_dt=DT,
                                            physics_prim_path=physics, set_defaults=False)
        self.simulation.initialize_physics()
        self.simulation.play()
        self.simulation.step(render=False)
        self.simulation.step(render=False)
        self.verify_physics()
        self._watch_stage()

    def _watch_stage(self):
        self._render_state = self._render_subtree('/Render')
        self.stage_notice = Tf.Notice.Register(Usd.Notice.ObjectsChanged, self.on_change, self.stage)

    def verify_physics(self):
        physics = self.case.settings['physics_scene_prim']
        self.query = omni.physx.get_physx_scene_query_interface()
        for vehicle in self.parked_visuals:
            vehicle.query = self.query
            require(not vehicle.chassis_hits(vehicle.start), f'parked vehicle overlaps scene: {vehicle.robot_path}')
            center = vehicle.model.center(vehicle.start)
            floor = vehicle.overlap((center.x, center.y, self.floor_z), (0.03, 0.03, 0.03), center.yaw, mask_floor=False)
            require(self.floors.intersection(floor), f'missing floor under {vehicle.robot_path}')
        for vehicle in self.vehicles.values():
            vehicle.query = self.query
            vehicle.verify_vehicle(physics, vehicle.collisions)

    def insert_vehicle(self, case):
        self.start = self.world_from_map.compose(self.model.base(case.start))
        self.staging = self.world_from_map.compose(self.model.base(getattr(case, 'staging', case.start)))
        self.goal = self.world_from_map.compose(self.model.base(case.goal))
        self.robot_path = f'/MRP_{case.robot}'
        # A name collision alone never establishes ownership of an authored prim.
        require(not self.stage.GetPrimAtPath(self.robot_path), f'USD path already exists: {self.robot_path}')
        # Direct runtime writes are confined to the session layer. The vehicle is a
        # query-tested kinematic instance without a self-collider in the query scene.
        self.carter = None
        if self.model.name == 'carter':
            from isaac_runtime.carter import CarterAsset
            self.carter = CarterAsset(case)
        self.supplier = getattr(case, 'settings', {}).get('vehicle', {}).get('supplier_asset')
        self.physical = None
        vehicle = getattr(case,'settings',{}).get('vehicle',{})
        from vehicle_core.physics import physical
        if physical(vehicle) and hasattr(case,'model'):
            from isaac_runtime.joint_drive import JointDrive
            self.physical = JointDrive(self,self.supplier or vehicle)
            self.supplier_evidence = self.physical.evidence
            return
        self.create_vehicle()
        self.set_pose(self.staging)

    def verify_vehicle(self, physics, collisions):
        validate_machines(self.coverage, collisions['obstacles'])
        anchors = self.verify_registration()
        probes = self.verify_queries(collisions['obstacles'])
        for coords in self.case.settings.get('fleet',{}).get('pullouts',{}).get(self.case.robot,[]):
            center = self.world_from_map.compose(Pose(*coords))
            require(not self.chassis_hits(self.model.base(center)), 'pullout intersects static geometry')
            floor = self.overlap((center.x,center.y,self.floor_z),(.03,.03,.03),center.yaw,mask_floor=False)
            require(self.floors.intersection(floor),'pullout missing audited floor')
        self.preflight = {'coverage_ok': True, 'query_backend': 'omni.physx', 'vehicle_prim': self.robot_path,
                          'sweep_telemetry': True,
                          'scan_heights_m': scan_heights(self.model), 'floor_clearance_m': self.floor_clearance,
                          'physics_scene': physics, 'colliders': collisions, 'anchors': anchors, 'probes': probes,
                          'dependencies_sha256': self.dependencies}
        if self.physical and not self.supplier:
            self.preflight['design_physics'] = self.physical.evidence
        if self.supplier:
            self.preflight['supplier_visual'] = self.supplier_evidence
        if self.carter:
            self.preflight['carter'] = self.carter.evidence

    def _render_subtree(self, name):
        root = self.stage.GetPrimAtPath(name)
        if not root:
            return {}
        return {str(prim.GetPath()): _render_prim(prim) for prim in Usd.PrimRange.AllPrims(root)}

    def _render_change(self, path, name):
        if path.IsPropertyPath():
            prim = self.stage.GetPrimAtPath(name)
            if (prim and str(prim.GetPath().GetParentPath()) == '/Render/OmniverseKit/HydraTextures'
                    and prim.GetName().startswith('omni_kit_widget_viewport_')
                    and prim.GetTypeName() in ('', 'Scope', 'RenderProduct')):
                detail = []
                if _viewport_product(prim, detail):
                    return _viewport_property(prim, path.name)
                # 点名元凶（2026-12-25 视口预览绑定态复发）：拒绝时带 schema/属性证据
                self.changed_environment = (f'{path} —— 视口 prim 未过身份判据: '
                                            + '; '.join(f'{k}={v}' for k, v in detail))
                return True
            return (prim and prim.GetTypeName() in _RENDER_TYPES and _render_prim(prim)
                    and _render_property(prim, path.name))
        if not path.IsPrimPath():
            return False
        # A resync can replace or remove an entire subtree in one notice. Check
        # both versions so a deleted collider cannot disappear behind a safe parent.
        before = {p: ok for p, ok in self._render_state.items() if under(p, name)}
        after = self._render_subtree(name)
        for p in before:
            del self._render_state[p]
        self._render_state.update(after)
        return bool(before or after) and all(before.values()) and all(after.values())

    def on_change(self, notice, _sender):
        for path in list(notice.GetResyncedPaths()) + list(notice.GetChangedInfoOnlyPaths()):
            name = str(path.GetPrimPath())
            if under(name, '/Render') or name in self.render_paths:
                if self._render_change(path, name):
                    continue
            if not any(under(name, vehicle.robot_path) for vehicle in self.vehicles.values()):
                self.changed_environment = str(path)

    @staticmethod
    def collider_evidence(prim):
        # Describe authored USD geometry, not the probe's query box or a claim
        # about the shape ultimately cooked by PhysX.
        enabled = UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr()
        attrs = {'enabled': enabled}
        result = {'type': str(prim.GetTypeName()), 'enabled': bool(enabled.Get())}
        if prim.IsA(UsdGeom.Mesh):
            approximation = UsdPhysics.MeshCollisionAPI(prim).GetApproximationAttr()
            if approximation:
                attrs['approximation'] = approximation
            result['approximation'] = str(approximation.Get() or 'none') if approximation else 'unspecified'
        result['sources'] = {k: [spec.layer.identifier for spec in attr.GetPropertyStack()]
                             for k, attr in attrs.items()}
        return result

    def audit_static_stage(self, physics):
        seen = {root: [] for root in self.obstacles}
        visible = {root: [] for root in self.obstacles}
        floor_tops, scenes, geometry_evidence = {}, [], {}
        decorative = self.coverage['nonblocking_visual_roots']
        bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render,
                                                          UsdGeom.Tokens.proxy, UsdGeom.Tokens.guide])
        for root in self.floors.union(self.obstacles, decorative):
            require(self.stage.GetPrimAtPath(root).IsValid(), f'coverage path is missing: {root}')
        for prim in self.stage.Traverse():
            name = str(prim.GetPath())
            require(not prim.GetTypeName().startswith('OmniGraph'), f'USD stage contains an executable OmniGraph: {name}')
            require(not prim.IsInstance() and not prim.IsA(UsdGeom.PointInstancer) and prim.IsLoaded(),
                    f'formal static coverage requires loaded, de-instanced geometry: {name}')
            require(not prim.HasAPI(UsdPhysics.RigidBodyAPI), f'formal static coverage forbids rigid-body motion: {name}')
            if prim.IsA(UsdPhysics.Scene):
                scenes.append(name)
            if prim.IsA(UsdGeom.Xformable) or prim.HasAPI(UsdPhysics.CollisionAPI):
                require(not any(attr.ValueMightBeTimeVarying() for attr in prim.GetAttributes()),
                        f'formal collision geometry must be static: {name}')
            obstacle = next((root for root in self.obstacles if under(name, root)), None)
            if prim.IsA(UsdGeom.Gprim) and UsdGeom.Imageable(prim).ComputeVisibility() != UsdGeom.Tokens.invisible:
                require(name in self.floors or obstacle or any(under(name, root) for root in decorative),
                        f'visible geometry is outside the static coverage review: {name}')
                if obstacle:
                    box = bounds.ComputeWorldBound(prim).ComputeAlignedRange()
                    if not box.IsEmpty() and box.GetMax()[2] >= self.floor_z and box.GetMin()[2] <= self.floor_z + self.model.bottom_z + self.model.envelope_height:
                        visible[obstacle].append((name, box))
            if not prim.HasAPI(UsdPhysics.CollisionAPI):
                continue
            geometry_evidence[name] = self.collider_evidence(prim)
            if not geometry_evidence[name]['enabled']:
                continue
            if name in self.floors:
                box = bounds.ComputeWorldBound(prim).ComputeAlignedRange()
                require(not box.IsEmpty() and floor_matches(box.GetMax()[2], self.floor_z, self.floor_clearance),
                        f'floor top outside tolerance: {name}, nominal Z={self.floor_z}, trim={self.floor_clearance}')
                floor_tops[name] = float(box.GetMax()[2])
            else:
                require(obstacle is not None, f'unclassified enabled collider: {name}')
                seen[obstacle].append(name)
        require(scenes == [physics], f'expected one configured PhysicsScene {physics}, found {scenes}')
        require(set(floor_tops) == self.floors and all(seen.values()), 'each reviewed collider group needs enabled geometry')
        for root, geometry in visible.items():
            collider_boxes = [bounds.ComputeWorldBound(self.stage.GetPrimAtPath(name)).ComputeAlignedRange()
                              for name in seen[root]]
            for name, box in geometry:
                if name in seen[root]:
                    continue
                lo, hi = list(box.GetMin()), list(box.GetMax())
                lo[2], hi[2] = max(lo[2], self.floor_z + self.model.bottom_z), min(hi[2], self.floor_z + self.model.bottom_z + self.model.envelope_height)
                require(any(not collider.IsEmpty() and all(collider.GetMin()[i] - 0.002 <= lo[i] and
                            collider.GetMax()[i] + 0.002 >= hi[i] for i in range(3)) for collider in collider_boxes),
                        f'visible obstacle has no matching collider bounds in the chassis height band: {name}')
        return {'floors': sorted(floor_tops), 'floor_tops_m': floor_tops, 'obstacles': seen, 'geometry': geometry_evidence}

    def create_vehicle(self):
        root = UsdGeom.Xform.Define(self.stage, self.robot_path)
        self.translate = root.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)
        self.orient = root.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)
        self.prim = root.GetPrim()
        if self.carter:
            self.carter.insert(self.stage, self.robot_path + '/Official', self.model)
            return
        if self.supplier:
            from isaac_runtime.supplier_visual import insert
            self.supplier_evidence = insert(self.stage, self.robot_path + '/Supplier', self.supplier, self.model)
        if self.model.design.side_cameras or self.model.design.rear_camera:
            from vehicle_core.sensor_mount import layout as mounts
            for cam in mounts(self.model)['cameras']:
                camera = UsdGeom.Camera.Define(self.stage,self.robot_path+'/MRP_'+cam['name']+'RGB')
                camera.AddTranslateOp().Set(Gf.Vec3d(*cam['origin']))
                yaw = Gf.Rotation(Gf.Vec3d(0,0,1),cam['yaw_deg']).GetQuat()
                camera.AddOrientOp().Set(Gf.Quatf(yaw)*Gf.Quatf(.5,.5,-.5,-.5))
                camera.CreateHorizontalApertureAttr(20.)
                camera.CreateVerticalApertureAttr(11.25)
                camera.CreateFocalLengthAttr(10.)
                camera.CreateClippingRangeAttr(Gf.Vec2f(.02,200.))
        if self.model.design.front_camera:
            from isaac_runtime.sensors import install_camera
            install_camera(self.stage, self.robot_path, self.model)
        for part in body_parts(self.model):
            self.add_visual(self.robot_path, part)
        self.caster_ops = []
        for c in layout(self.model):
            base = self.robot_path+'/'+c.name
            mount = UsdGeom.Xform.Define(self.stage,base)
            mount.AddTranslateOp().Set(Gf.Vec3d(c.x,c.y,0.))
            fork = UsdGeom.Xform.Define(self.stage,base+'/Swivel')
            yaw = fork.AddRotateZOp(UsdGeom.XformOp.PrecisionDouble)
            rotor = UsdGeom.Xform.Define(self.stage,base+'/Swivel/Roll')
            rotor.AddTranslateOp().Set(Gf.Vec3d(-c.trail,0.,c.radius))
            roll = rotor.AddRotateYOp(UsdGeom.XformOp.PrecisionDouble)
            yaw.Set(0.)
            roll.Set(0.)
            self.caster_ops.append((yaw,roll))
            for parent,parts in zip((base,base+'/Swivel',base+'/Swivel/Roll'),modules(c), strict=True):
                for part in parts:
                    self.add_visual(parent,part)
        self.wheel_ops = []
        for wheel in self.model.wheels:
            path = self.robot_path + '/' + wheel.name
            mount = UsdGeom.Xform.Define(self.stage, path)
            mount.AddTranslateOp().Set(Gf.Vec3d(wheel.x, wheel.y, wheel.radius))
            mount.AddRotateZOp(UsdGeom.XformOp.PrecisionDouble).Set(degrees(wheel.yaw))
            if wheel.steer_rate and frame_bottom(self.model)>2*wheel.radius:
                self.add_visual(path, housing(wheel,self.model))
            joint = UsdGeom.Xform.Define(self.stage, path + '/Steer')
            steer = joint.AddRotateZOp(UsdGeom.XformOp.PrecisionDouble)
            steer.Set(0.0)
            for part in fork_parts(wheel,self.model):
                self.add_visual(path+'/Steer',part)
            spin_path = path + '/Steer/Spin'
            rotor = UsdGeom.Xform.Define(self.stage, spin_path)
            spin = rotor.AddRotateYOp(UsdGeom.XformOp.PrecisionDouble)
            spin.Set(0.0)
            self.wheel_ops.append((steer, spin))
            for part in wheel_parts(self.model, wheel):
                self.add_visual(spin_path, part)

    def add_visual(self, parent, part):
        if self.supplier and part.name != 'Payload':
            return
        path = parent + '/' + part.name
        if part.corner or part.pattern:
            geom = UsdGeom.Mesh.Define(self.stage,path)
            points,faces = surface(part.size,cylinder=part.cylinder,corner=part.corner,wall=part.wall,pattern=part.pattern)
            geom.CreatePointsAttr([Gf.Vec3f(*v) for v in points])
            geom.CreateFaceVertexCountsAttr([len(f) for f in faces])
            geom.CreateFaceVertexIndicesAttr([i for f in faces for i in f])
            geom.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        elif part.sphere:
            geom = UsdGeom.Sphere.Define(self.stage,path)
            geom.CreateRadiusAttr(part.size[0]/2)
        elif part.cylinder:
            geom = UsdGeom.Cylinder.Define(self.stage, path)
            geom.CreateAxisAttr(UsdGeom.Tokens.z)
            geom.CreateRadiusAttr(part.size[0] / 2)
            geom.CreateHeightAttr(part.size[2])
        else:
            geom = UsdGeom.Cube.Define(self.stage, path)
            geom.CreateSizeAttr(1.0)
        geom.AddTranslateOp().Set(Gf.Vec3d(*part.position))
        geom.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(
            Gf.Quatd(part.rotation[3], Gf.Vec3d(*part.rotation[:3])))
        if not (part.cylinder or part.sphere or part.corner):
            geom.AddScaleOp().Set(Gf.Vec3f(*part.size))
        geom.CreateDisplayColorAttr([Gf.Vec3f(*part.color)])

    def set_wheels(self, actuation, spins):
        if self.carter:
            return self.carter.set_wheels(actuation, spins)
        angles, rotations = [], []
        for wheel, (steer_op, spin_op), steer, spin in zip(self.model.wheels, self.wheel_ops, actuation.steers, spins, strict=True):
            require(steer_op.Set(degrees(steer)) and spin_op.Set(degrees(wheel.motor_sign * spin)),
                    f'could not write USD joint transforms for {wheel.name}')
            got_steer, got_spin = radians(steer_op.Get()), radians(spin_op.Get()) * wheel.motor_sign
            require(max(abs(steer - got_steer), abs(spin - got_spin)) <= 1e-9,
                    f'USD wheel joints differ from executable states for {wheel.name}')
            angles.append(got_steer)
            rotations.append(got_spin)
        return angles, rotations

    def set_casters(self, angles):
        require(len(angles)==len(self.caster_ops),'wrong caster count')
        for ops,pair in zip(self.caster_ops,angles, strict=True):
            for op,value in zip(ops,pair, strict=True):
                require(op.Set(degrees(value)) and abs(radians(op.Get())-value)<1e-8,
                        'passive caster transform failed')

    def set_pose(self, pose):
        self.translate.Set(Gf.Vec3d(pose.x, pose.y, self.floor_z))
        self.orient.Set(Gf.Quatd(cos(pose.yaw / 2), Gf.Vec3d(0, 0, sin(pose.yaw / 2))))

    def raw(self):
        if self.physical:
            return self.physical.raw
        xform = UsdGeom.Xformable(self.prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        q = xform.ExtractRotationQuat().GetNormalized()
        return {'xyz': list(xform.ExtractTranslation()), 'xyzw': [*q.GetImaginary(), q.GetReal()]}

    def pose(self):
        return raw_pose(self.raw())

    def verify_registration(self):
        evidence = []
        for anchor in self.case.settings['registration_anchors']:
            prim = self.stage.GetPrimAtPath(anchor['prim'])
            require(prim and prim.IsA(UsdGeom.Xformable), f"registration anchor missing: {anchor['prim']}")
            world = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()).ExtractTranslation()
            mapped = self.case.map_from_world.compose(Pose(world[0], world[1], 0.0))
            dx, dy = mapped.x - anchor['map_xy'][0], mapped.y - anchor['map_xy'][1]
            residual = (dx * dx + dy * dy) ** 0.5
            require(residual <= 0.002, f"registration residual {residual:.6f} m at {anchor['prim']}")
            evidence.append({'prim': anchor['prim'], 'world_xyz': list(world), 'residual_m': residual})
        return evidence

    def overlap(self, xyz, half, yaw, mask_floor=True):
        hits = set()

        def report(hit):
            name = str(hit.collision)
            require(name.startswith('/'), f'PhysX returned an unrecognized collider identity: {name}')
            hits.add(name)
            return True

        found = self.query.overlap_box(carb.Float3(*half), carb.Float3(*xyz),
                                       carb.Float4(0.0, 0.0, sin(yaw / 2), cos(yaw / 2)), report, False)
        require(isinstance(found, int) and bool(found) == bool(hits), 'PhysX overlap report and callback disagree')
        hits = {h for h in hits if not any(under(h,r) for r in self.dynamic_roots)}
        return sorted(hits - self.floors if mask_floor else hits)

    def chassis_hits(self, base, expansion=0.0):
        return chassis_probes(self.model, base, self.floor_z, self.floor_clearance,
                              expansion + self.static_margin, self.overlap)

    def ray(self, x, y, yaw, height):
        if self.dynamic_roots:
            # Dynamic peers are fused once via their registered footprint in Channel.publish.
            hits = []
            def report(hit):
                name, distance = str(hit.collision), float(hit.distance)
                require(name.startswith('/') and 0<=distance<=SCAN_RANGE_MAX,'invalid PhysX scan hit')
                if not any(under(name,r) for r in self.dynamic_roots):
                    hits.append((max(SCAN_RANGE_MIN,distance),name))
                return True
            self.query.raycast_all(carb.Float3(x,y,self.floor_z+height),carb.Float3(cos(yaw),sin(yaw),0.),
                                   SCAN_RANGE_MAX,report)
            return min(hits) if hits else (None,None)
        result = self.query.raycast_closest(carb.Float3(x, y, self.floor_z + height),
                                            carb.Float3(cos(yaw), sin(yaw), 0.0), SCAN_RANGE_MAX)
        if not result['hit']:
            return None, None
        hit = str(result['collision'])
        distance = float(result['distance'])
        require(hit.startswith('/') and 0 <= distance <= SCAN_RANGE_MAX, 'invalid PhysX raycast result')
        return max(SCAN_RANGE_MIN, distance), hit

    def scan(self, base):
        # Only these rings see the audited static scene. Peers are fused anew on every scan.
        if self.case.settings.get('low_rtf') and getattr(self,'_scan_base',None)==base:
            return [row[:] for row in self._static_rings]
        rings = sample_rings(self.model, base, self.ray)
        if self.case.settings.get('low_rtf'):
            self._scan_base, self._static_rings = base, [row[:] for row in rings]
        return rings

    def verify_queries(self, obstacles):
        evidence = []
        witnessed = set()
        self.probe_evidence = evidence
        for probe in self.coverage['overlap_probes']:
            x, y, z = probe['map_xyz']
            point = self.world_from_map.compose(Pose(x, y, 0.0))
            hits = self.overlap((point.x, point.y, z), probe['half_extents_m'], point.yaw)
            expected = probe['expected_obstacle_root']
            evidence.append({'probe': 'overlap', 'world_xyz': [point.x, point.y, z], 'hits': hits,
                             'half_extents_m': list(probe['half_extents_m']), 'expected_root': expected,
                             'yaw_rad': point.yaw})
            if expected is None:
                require(not hits, f'clear overlap probe hit {hits}')
            else:
                require(any(under(hit, expected) for hit in hits), f'nonfunctional overlap at {expected}: {hits}')
            witnessed.update(hits)
        audited = {name for colliders in obstacles.values() for name in colliders}
        require(witnessed == audited, f'overlap probes missed colliders {sorted(audited - witnessed)} or saw unaudited hits '
                                     f'{sorted(witnessed - audited)}')
        ray = self.coverage['ray_probe']
        point = self.world_from_map.compose(Pose(*ray['map_xy'], ray['map_yaw']))
        distance, hit = self.ray(point.x, point.y, point.yaw, self.model.scan_height)
        evidence.append({'probe': 'ray', 'distance_m': distance, 'hit': hit})
        lo, hi = ray['hit_distance_m']
        require(distance is not None and lo <= distance <= hi and under(hit, ray['expected_obstacle_root']),
                f'calibrated scan ray did not see the expected collider: {distance}, {hit}')
        endpoints = [('start', self.start), ('goal', self.goal)]
        seen = {tuple(self.case.settings.get('goal_center_map', []))}
        for index, visit in enumerate(self.case.settings.get('fleet', {}).get('patrol', [])):
            key = tuple(visit['goal_center_map'])
            if key not in seen:
                endpoints.append((f'visit{index}', self.world_from_map.compose(self.model.base(Pose(*key)))))
                seen.add(key)
        extra = self.case.settings.get("fleet",{}).get("standby")
        if extra:
            endpoints.append(("standby", self.world_from_map.compose(self.model.base(Pose(*extra["goal_center_map"])))))
        if getattr(self.case,'turn',0.):
            from vehicle_core.slot import departure
            gate = self.case.nav_goal
            pivot, end = departure(self.model,gate,self.case.turn)
            for name, center in [('gate',gate),('pivot',pivot),('departure',end)]:
                endpoints.append((name,self.world_from_map.compose(self.model.base(center))))
        from vehicle_core.slot import entry, departure
        alternatives = self.case.settings.get('comparison',{}).get('entry_options',[])[1:]
        for i,plan in enumerate(alternatives,1):
            gate = entry(self.case.goal,plan['back_m'],plan['lateral_m'])
            pivot,end = departure(self.model,gate,plan['turn_rad'])
            for label,center in [('gate',gate),('pivot',pivot),('departure',end)]:
                endpoints.append((label+str(i),self.world_from_map.compose(self.model.base(center))))
        if 'shared_start' in self.case.settings.get('fleet', {}):
            endpoints.append(('staging', self.staging))
        for label, pose in endpoints:
            hits = self.chassis_hits(pose)
            require(not hits, f'{label} overlaps scene collision geometry: {hits}')
            evidence.append({'probe': label, 'hits': hits})
            center = self.model.center(pose)
            floor_hits = self.overlap((center.x, center.y, self.floor_z), (0.03, 0.03, 0.03), center.yaw, mask_floor=False)
            require(set(floor_hits) & self.floors, f'no reviewed PhysX floor collider below {label}')
            evidence.append({'probe': f'floor_{label}', 'hits': floor_hits})
        return evidence
