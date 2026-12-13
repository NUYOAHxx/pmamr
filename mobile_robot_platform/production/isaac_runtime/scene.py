"""USD stage, raw world pose and PhysX query adapter for Isaac Sim 5.1.0."""
from math import cos, degrees, pi, radians, sin, sqrt
from pathlib import Path
import time

import carb
import omni.physx
import omni.usd
from isaacsim.core.api import SimulationContext
from isaacsim.core.utils.stage import is_stage_loading
from pxr import Gf, Sdf, Tf, Usd, UsdGeom, UsdPhysics, UsdUtils

from vehicle_core.course import DT, digest, require, under
from vehicle_core.model import Pose, raw_pose


SCAN_COUNT = 360
SCAN_RANGE_MIN = 0.03
SCAN_RANGE_MAX = 12.0
SCAN_PERIOD_STEPS = 6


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


class Scene:
    def __init__(self, app, case):
        self.case = case
        self.model = case.model
        self.floor_z = case.settings['floor_z_m']
        self.coverage = case.settings['coverage']
        self.floors = set(self.coverage['floor_colliders'])
        self.obstacles = self.coverage['obstacle_roots']
        self.dependencies = local_dependencies(case.assets['usd'])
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
        collisions = self.audit_static_stage(physics)
        self.world_from_map = case.map_from_world.inverse()
        self.start = self.world_from_map.compose(self.model.base(case.start))
        self.goal = self.world_from_map.compose(self.model.base(case.goal))
        self.robot_path = f'/MRP_{case.robot}'
        require(not self.stage.GetPrimAtPath(self.robot_path), f'USD path already exists: {self.robot_path}')
        # Direct runtime writes are confined to the session layer. The vehicle is a
        # query-tested kinematic instance without a self-collider in the query scene.
        self.stage.SetEditTarget(Usd.EditTarget(self.stage.GetSessionLayer()))
        self.carter = None
        if self.model.name == 'carter':
            from isaac_runtime.carter import CarterAsset
            self.carter = CarterAsset(case)
        self.create_vehicle()
        self.set_pose(self.start)
        self.simulation = SimulationContext(physics_dt=DT, rendering_dt=DT,
                                            physics_prim_path=physics, set_defaults=False)
        self.simulation.initialize_physics()
        self.simulation.play()
        self.simulation.step(render=False)
        self.simulation.step(render=False)
        self.query = omni.physx.get_physx_scene_query_interface()
        anchors = self.verify_registration()
        probes = self.verify_queries(collisions['obstacles'])
        self.preflight = {'coverage_ok': True, 'query_backend': 'omni.physx', 'vehicle_prim': self.robot_path,
                          'physics_scene': physics, 'colliders': collisions, 'anchors': anchors, 'probes': probes,
                          'dependencies_sha256': self.dependencies}
        if self.carter:
            self.preflight['carter'] = self.carter.evidence
        self.changed_environment = None
        self.stage_notice = Tf.Notice.Register(Usd.Notice.ObjectsChanged, self.on_change, self.stage)

    def on_change(self, notice, _sender):
        for path in list(notice.GetResyncedPaths()) + list(notice.GetChangedInfoOnlyPaths()):
            if not under(str(path.GetPrimPath()), self.robot_path):
                self.changed_environment = str(path)

    def audit_static_stage(self, physics):
        seen = {root: [] for root in self.obstacles}
        visible = {root: [] for root in self.obstacles}
        seen_floors, scenes = set(), []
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
                    if not box.IsEmpty() and box.GetMax()[2] >= self.floor_z and box.GetMin()[2] <= self.floor_z + self.model.bottom_z + self.model.height:
                        visible[obstacle].append((name, box))
            if not prim.HasAPI(UsdPhysics.CollisionAPI) or not UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get():
                continue
            if name in self.floors:
                box = bounds.ComputeWorldBound(prim).ComputeAlignedRange()
                require(not box.IsEmpty() and abs(box.GetMax()[2] - self.floor_z) <= 0.002,
                        f'floor collider must terminate at the reviewed floor elevation: {name}')
                seen_floors.add(name)
            else:
                require(obstacle is not None, f'unclassified enabled collider: {name}')
                seen[obstacle].append(name)
        require(scenes == [physics], f'expected one configured PhysicsScene {physics}, found {scenes}')
        require(seen_floors == self.floors and all(seen.values()), 'each reviewed collider group needs enabled geometry')
        for root, geometry in visible.items():
            collider_boxes = [bounds.ComputeWorldBound(self.stage.GetPrimAtPath(name)).ComputeAlignedRange()
                              for name in seen[root]]
            for name, box in geometry:
                if name in seen[root]:
                    continue
                lo, hi = list(box.GetMin()), list(box.GetMax())
                lo[2], hi[2] = max(lo[2], self.floor_z + self.model.bottom_z), min(hi[2], self.floor_z + self.model.bottom_z + self.model.height)
                require(any(not collider.IsEmpty() and all(collider.GetMin()[i] - 0.002 <= lo[i] and
                            collider.GetMax()[i] + 0.002 >= hi[i] for i in range(3)) for collider in collider_boxes),
                        f'visible obstacle has no matching collider bounds in the chassis height band: {name}')
        return {'floors': sorted(seen_floors), 'obstacles': seen}

    def create_vehicle(self):
        root = UsdGeom.Xform.Define(self.stage, self.robot_path)
        self.translate = root.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)
        self.orient = root.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)
        self.prim = root.GetPrim()
        if self.carter:
            self.carter.insert(self.stage, self.robot_path + '/Official', self.model)
            return
        chassis = UsdGeom.Cube.Define(self.stage, self.robot_path + '/Chassis')
        chassis.CreateSizeAttr(1.0)
        bottom = min(0.10, self.model.height / 4)
        chassis.AddTranslateOp().Set(Gf.Vec3d(self.model.center_x, self.model.center_y, (self.model.height + bottom) / 2))
        chassis.AddScaleOp().Set(Gf.Vec3f(self.model.length, self.model.width, self.model.height - bottom))
        chassis.CreateDisplayColorAttr([Gf.Vec3f(0.06, 0.38, 0.58)])
        self.wheel_ops = []
        for wheel in self.model.wheels:
            path = self.robot_path + '/' + wheel.name
            mount = UsdGeom.Xform.Define(self.stage, path)
            mount.AddTranslateOp().Set(Gf.Vec3d(wheel.x, wheel.y, wheel.radius))
            mount.AddRotateZOp(UsdGeom.XformOp.PrecisionDouble).Set(degrees(wheel.yaw))
            if wheel.steer_rate:
                self.cylinder(path + '/Housing', UsdGeom.Tokens.z, wheel.joint_radius, wheel.radius / 2)
            joint = UsdGeom.Xform.Define(self.stage, path + '/Steer')
            steer = joint.AddRotateZOp(UsdGeom.XformOp.PrecisionDouble)
            steer.Set(0.0)
            spin_path = path + '/Steer/Spin'
            rotor = UsdGeom.Xform.Define(self.stage, spin_path)
            spin = rotor.AddRotateYOp(UsdGeom.XformOp.PrecisionDouble)
            spin.Set(0.0)
            self.wheel_ops.append((steer, spin))
            rollers = wheel.roller_hand or self.model.name == 'orthogonal_omni'
            self.cylinder(spin_path + '/Tire', UsdGeom.Tokens.y, (0.74 if rollers else 1.0) * wheel.radius, wheel.width)
            if rollers:
                self.create_rollers(spin_path, wheel)

    def cylinder(self, path, axis, radius, length, color=0.08):
        geom = UsdGeom.Cylinder.Define(self.stage, path)
        geom.CreateAxisAttr(axis)
        geom.CreateRadiusAttr(radius)
        geom.CreateHeightAttr(length)
        geom.CreateDisplayColorAttr([Gf.Vec3f(color, color, color)])
        return geom

    def create_rollers(self, path, wheel):
        radius = min(wheel.width / 8, wheel.radius / 8)
        length = min(wheel.width / 2, wheel.radius / 4)
        angle = wheel.roller_angle if wheel.roller_hand else pi / 2
        run = sqrt((wheel.radius - radius)**2 - (length * sin(angle) / 2)**2)
        for index in range(8):
            theta = 2 * pi * index / 8
            roller = self.cylinder(f'{path}/Roller{index}', UsdGeom.Tokens.y, radius, length, 0.45)
            roller.AddTranslateOp().Set(Gf.Vec3d(run * cos(theta), 0, run * sin(theta)))
            hand = wheel.roller_hand or 1
            axis = Gf.Vec3d(-hand * sin(theta) * sin(angle), cos(angle), hand * cos(theta) * sin(angle))
            roller.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Rotation(Gf.Vec3d(0, 1, 0), axis).GetQuat())

    def set_wheels(self, actuation, spins):
        if self.carter:
            return self.carter.set_wheels(actuation, spins)
        angles, rotations = [], []
        for wheel, (steer_op, spin_op), steer, spin in zip(self.model.wheels, self.wheel_ops, actuation.steers, spins):
            require(steer_op.Set(degrees(steer)) and spin_op.Set(degrees(wheel.motor_sign * spin)),
                    f'could not write USD joint transforms for {wheel.name}')
            got_steer, got_spin = radians(steer_op.Get()), radians(spin_op.Get()) * wheel.motor_sign
            require(max(abs(steer - got_steer), abs(spin - got_spin)) <= 1e-9,
                    f'USD wheel joints differ from executable states for {wheel.name}')
            angles.append(got_steer)
            rotations.append(got_spin)
        return angles, rotations

    def set_pose(self, pose):
        self.translate.Set(Gf.Vec3d(pose.x, pose.y, self.floor_z))
        self.orient.Set(Gf.Quatd(cos(pose.yaw / 2), Gf.Vec3d(0, 0, sin(pose.yaw / 2))))

    def raw(self):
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
        return sorted(hits - self.floors if mask_floor else hits)

    def chassis_hits(self, base, expansion=0.0):
        center, half_x, half_y = self.model.envelope_pose(base)
        return self.overlap((center.x, center.y, self.floor_z + self.model.bottom_z + self.model.height / 2),
                            (half_x + expansion, half_y + expansion, self.model.height / 2), center.yaw)

    def ray(self, x, y, yaw):
        result = self.query.raycast_closest(carb.Float3(x, y, self.floor_z + self.model.scan_height),
                                            carb.Float3(cos(yaw), sin(yaw), 0.0), SCAN_RANGE_MAX)
        if not result['hit']:
            return None, None
        hit = str(result['collision'])
        distance = float(result['distance'])
        require(hit.startswith('/') and 0 <= distance <= SCAN_RANGE_MAX, 'invalid PhysX raycast result')
        return max(SCAN_RANGE_MIN, distance), hit

    def scan(self, base):
        center = self.model.center(base)
        return [self.ray(center.x, center.y, center.yaw - pi + i * (2 * pi / SCAN_COUNT))[0] for i in range(SCAN_COUNT)]

    def verify_queries(self, obstacles):
        evidence = []
        witnessed = set()
        for probe in self.coverage['overlap_probes']:
            x, y, z = probe['map_xyz']
            point = self.world_from_map.compose(Pose(x, y, 0.0))
            hits = self.overlap((point.x, point.y, z), probe['half_extents_m'], point.yaw)
            expected = probe['expected_obstacle_root']
            if expected is None:
                require(not hits, f'clear overlap probe hit {hits}')
            else:
                require(any(under(hit, expected) for hit in hits), f'nonfunctional overlap at {expected}: {hits}')
            witnessed.update(hits)
            evidence.append({'probe': 'overlap', 'world_xyz': [point.x, point.y, z], 'hits': hits})
        audited = {name for colliders in obstacles.values() for name in colliders}
        require(witnessed == audited, f'overlap probes missed colliders {sorted(audited - witnessed)} or saw unaudited hits '
                                     f'{sorted(witnessed - audited)}')
        ray = self.coverage['ray_probe']
        point = self.world_from_map.compose(Pose(*ray['map_xy'], ray['map_yaw']))
        distance, hit = self.ray(point.x, point.y, point.yaw)
        lo, hi = ray['hit_distance_m']
        require(distance is not None and lo <= distance <= hi and under(hit, ray['expected_obstacle_root']),
                f'calibrated scan ray did not see the expected collider: {distance}, {hit}')
        evidence.append({'probe': 'ray', 'distance_m': distance, 'hit': hit})
        for label, pose in (('start', self.start), ('goal', self.goal)):
            hits = self.chassis_hits(pose)
            require(not hits, f'{label} overlaps scene collision geometry: {hits}')
            evidence.append({'probe': label, 'hits': hits})
            center = self.model.center(pose)
            floor_hits = self.overlap((center.x, center.y, self.floor_z), (0.03, 0.03, 0.03), center.yaw, mask_floor=False)
            require(set(floor_hits) & self.floors, f'no reviewed PhysX floor collider below {label}')
            evidence.append({'probe': f'floor_{label}', 'hits': floor_hits})
        return evidence
