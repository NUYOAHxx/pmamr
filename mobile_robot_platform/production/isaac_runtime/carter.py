"""Compose and audit the pinned official Carter USD before inserting inert geometry."""
from math import degrees, radians
from pathlib import Path

from pxr import Ar, Gf, Sdf, Usd, UsdGeom, UsdPhysics

from vehicle_core.carter import BOUNDS, CALIBRATION_TOLERANCE, CHASSIS, REQUIRED_LAYERS, REQUIRED_MATERIALS, ROOT_PRIM, ROOT_SHA256
from vehicle_core.course import digest, require


STAGING = '/Carter'


def close_vector(observed, expected, tolerance, name):
    require(max(abs(a - b) for a, b in zip(observed, expected, strict=True)) <= tolerance,
            f'Carter {name} calibration mismatch: {list(observed)} vs {list(expected)}')


def local_path(name):
    path = Path(str(name))
    require(path.is_absolute() and path.is_file(), f'Carter USD dependency is not a resolved local file: {name}')
    return path.resolve()


def dependencies(stage, wrapper, path):
    paths = {path}
    for layer in stage.GetUsedLayers():
        if layer.identifier not in (wrapper.identifier, stage.GetSessionLayer().identifier):
            paths.add(local_path(layer.realPath))
    # Resolve selected, composed asset properties against the layer that authored them.
    # This also covers materials/textures that do not contribute a prim spec.
    for prim in Usd.PrimRange.Stage(stage, Usd.TraverseInstanceProxies()):
        for attr in prim.GetAttributes():
            if attr.GetTypeName() not in (Sdf.ValueTypeNames.Asset, Sdf.ValueTypeNames.AssetArray):
                continue
            paths.update(attribute_paths(attr))
    return {str(resolved): digest(resolved) for resolved in sorted(paths)}


def attribute_paths(attr):
    value = attr.Get()
    if not value:
        return set()
    items = [value] if isinstance(value, Sdf.AssetPath) else value
    result = set()
    for item in items:
        if item.path:
            require('://' not in item.path, f'Carter requires local asset properties: {item.path}')
            result.add(local_path(item.resolvedPath or Ar.GetResolver().Resolve(item.path)))
    return result


def mount_source(path, variants):
    require(digest(path) == ROOT_SHA256, 'Carter source changed after course validation')
    # Load only pinned local authoring. No fallback if the selected arcs cannot compose.
    source = Usd.Stage.Open(str(path), load=Usd.Stage.LoadNone)
    require(source and str(source.GetDefaultPrim().GetPath()) == ROOT_PRIM and
            UsdGeom.GetStageUpAxis(source) == UsdGeom.Tokens.z and UsdGeom.GetStageMetersPerUnit(source) == 1.,
            'Carter asset metadata does not match the audited official source')
    wrapper = Sdf.Layer.CreateAnonymous('mrp-carter-selected.usda')
    stage = Usd.Stage.Open(wrapper, load=Usd.Stage.LoadNone)
    root = stage.DefinePrim(STAGING, 'Xform')
    require(root.GetReferences().AddReference(str(path), ROOT_PRIM), 'could not reference official Carter profile')
    for name, value in variants.items():
        variant = root.GetVariantSet(name)
        require(value in variant.GetVariantNames() and variant.SetVariantSelection(value),
                f'Carter variant unavailable: {name}={value}')
    stage.Load()
    require(not stage.GetCompositionErrors(), f'Carter selected USD composition errors: {stage.GetCompositionErrors()}')
    require(all(root.GetVariantSet(name).GetVariantSelection() == value for name, value in variants.items()),
            'Carter variant composition differs from the selected profile')
    # Work in a detached, unplayed stage. No official schema or graph enters Kit's live stage.
    return stage, wrapper


def mesh_bounds(stage, prefix):
    # Exact vertex extrema avoid oversized local boxes on rotated wheel or sensor meshes.
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    low, high = [float('inf')] * 3, [-float('inf')] * 3
    for prim in Usd.PrimRange(stage.GetPrimAtPath(prefix), Usd.TraverseInstanceProxies()):
        path = str(prim.GetPath())
        if (not prim.IsA(UsdGeom.Mesh) or '/Colliders/' in path or
                UsdGeom.Imageable(prim).ComputeVisibility() == UsdGeom.Tokens.invisible or
                UsdGeom.Imageable(prim).ComputePurpose() == UsdGeom.Tokens.guide):
            continue
        xform = cache.GetLocalToWorldTransform(prim)
        for point in UsdGeom.Mesh(prim).GetPointsAttr().Get():
            xyz = xform.Transform(Gf.Vec3d(*point))
            for i in range(3):
                low[i], high[i] = min(xyz[i], low[i]), max(xyz[i], high[i])
    return low, high


def audit(stage, model, mapping):
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    for name in (STAGING, f'{STAGING}/{CHASSIS}'):
        transform = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(name))
        for got, expected in zip(transform, Gf.Matrix4d(1.), strict=True):
            close_vector(got, expected, 1e-7, f'{name} frame')
    bounds = mesh_bounds(stage, STAGING)
    for got, expected in zip(bounds, BOUNDS, strict=True):
        close_vector(got, expected, CALIBRATION_TOLERANCE, 'body bounds')
    evidence = {}
    for wheel in model.wheels:
        entry = mapping[wheel.name]
        joint_path, link_path = (f"{STAGING}/{entry[name]}" for name in ('joint', 'link'))
        joint = UsdPhysics.RevoluteJoint.Get(stage, joint_path)
        link = stage.GetPrimAtPath(link_path)
        require(joint and link and joint.GetAxisAttr().Get() == entry['axis'] and
                list(map(str, joint.GetBody0Rel().GetTargets())) == [f'{STAGING}/{CHASSIS}'] and
                list(map(str, joint.GetBody1Rel().GetTargets())) == [link_path], f'Carter joint/link mismatch: {joint_path}')
        mount = cache.GetLocalToWorldTransform(link)
        expected_origin = (wheel.x, wheel.y, wheel.radius)
        close_vector(mount.ExtractTranslation(), expected_origin, 1e-5, f'{wheel.name} link origin')
        close_vector(joint.GetLocalPos0Attr().Get(), expected_origin, 1e-5, f'{wheel.name} joint origin')
        close_vector(joint.GetLocalPos1Attr().Get(), (0, 0, 0), 1e-5, f'{wheel.name} driven pivot')
        close_vector(mount.TransformDir(Gf.Vec3d(0, 0, 1)), (0, entry['sign'], 0), 1e-5, f'{wheel.name} rolling axis')
        rotation = joint.GetLocalRot0Attr().Get()
        body_axis = Gf.Rotation(Gf.Quatd(rotation.GetReal(), Gf.Vec3d(*rotation.GetImaginary()))).TransformDir(Gf.Vec3d(0, 0, 1))
        close_vector(body_axis, (0, entry['sign'], 0), 1e-5, f'{wheel.name} chassis joint axis')
        tire = mesh_bounds(stage, f'{link_path}/visual/backtire')
        close_vector(((tire[1][2] - tire[0][2]) / 2, tire[1][1] - tire[0][1]),
                     (wheel.radius, wheel.width), CALIBRATION_TOLERANCE, f'{wheel.name} tire dimensions')
        evidence[wheel.name] = dict(entry, position_m=list(mount.ExtractTranslation()), tire_bounds_m=tire)
    return {'body_bounds_m': bounds, 'wheels': evidence}


def render_prim(kind):
    return kind in ('', 'Xform', 'Scope', 'Mesh', 'GeomSubset', 'Material', 'Shader', 'NodeGraph')


def detach_visuals(source):
    layer = source.Flatten()
    stage = Usd.Stage.Open(layer)
    while True:
        instances = [prim for prim in stage.Traverse() if prim.IsInstance()]
        if not instances:
            break
        for prim in instances:
            require(prim.SetInstanceable(False), f'cannot expose Carter instance {prim.GetPath()} for isolation')
    for prim in list(stage.Traverse()):
        if not prim or not prim.IsActive():
            continue
        kind = str(prim.GetTypeName())
        if not render_prim(kind) or '/Colliders' in str(prim.GetPath()):
            if any(child.IsA(UsdGeom.Mesh) for child in Usd.PrimRange(prim)):
                # Keep the transform ancestry of official sensor housings, not their sensor schemas.
                require(prim.SetTypeName('Xform'), f'cannot isolate Carter container {prim.GetPath()}')
                for prop in prim.GetAuthoredProperties():
                    if not prop.GetName().startswith(('xformOp', 'visibility', 'purpose')):
                        prim.RemoveProperty(prop.GetName())
            else:
                require(prim.SetActive(False), f'cannot deactivate Carter prim {prim.GetPath()}')
                continue
        # Preserve material/render APIs, discard drive, physics, and sensor schemas.
        schemas = [schema for schema in prim.GetAppliedSchemas()
                   if not schema.lower().startswith(('physics', 'physx', 'isaac', 'omnisensor'))]
        require(prim.SetMetadata('apiSchemas', Sdf.TokenListOp.CreateExplicit(schemas)),
                f'cannot isolate schemas on Carter prim {prim.GetPath()}')
        for name in prim.GetPropertyNames():
            if name.lower().startswith(('physics:', 'physx', 'isaac:', 'omnisensor:')):
                prim.RemoveProperty(name)
    require(all(not prim.HasAPI(api) for prim in stage.Traverse() for api in (
        UsdPhysics.CollisionAPI, UsdPhysics.RigidBodyAPI, UsdPhysics.ArticulationRootAPI)), 'Carter physics isolation failed')
    return layer


class CarterAsset:
    def __init__(self, case):
        path = case.assets['carter_usd']
        self.settings = case.settings['vehicle']['official_asset']
        source, wrapper = mount_source(path, self.settings['variants'])
        checks = audit(source, case.model, self.settings['drive_map'])
        files = dependencies(source, wrapper, path)
        for name, checksum in REQUIRED_LAYERS.items():
            require(files.get(str((path.parent / name).resolve())) == checksum,
                    f'Carter selected composition did not use the pinned layer: {name}')
        for name in REQUIRED_MATERIALS:
            material = local_path(path.parent / 'Materials' / name)
            files[str(material)] = digest(material)
        self.layer = detach_visuals(source)
        detached_bounds = mesh_bounds(Usd.Stage.Open(self.layer), STAGING)
        for got, before in zip(detached_bounds, checks['body_bounds_m'], strict=True):
            close_vector(got, before, 1e-7, 'isolated visual bounds')
        self.evidence = dict(checks, kind='official_usd_kinematic_comparison', root_sha256=ROOT_SHA256,
                             variants=self.settings['variants'], drive_map=self.settings['drive_map'],
                             dependencies_sha256=files, official_physics='isolated', official_sensors='not_run')

    def insert(self, stage, path, model):
        prim = stage.DefinePrim(path, 'Xform')
        require(prim.GetReferences().AddReference(self.layer.identifier, STAGING), 'cannot assemble detached Carter geometry')
        for prim in Usd.PrimRange(stage.GetPrimAtPath(path), Usd.TraverseInstanceProxies()):
            require(render_prim(prim.GetTypeName()) and not any(
                schema.lower().startswith(('physics', 'physx', 'isaac', 'omnisensor', 'omnigraph'))
                for schema in prim.GetAppliedSchemas()),
                    f'unsafe native Carter prim still active: {prim.GetPath()}')
        self.ops = []
        for wheel in model.wheels:
            entry = self.settings['drive_map'][wheel.name]
            link = UsdGeom.Xformable(stage.GetPrimAtPath(f"{path}/{entry['link']}"))
            op = link.AddRotateZOp(UsdGeom.XformOp.PrecisionDouble, 'mrpDrive')
            require(op.Set(0.), f"cannot initialize Carter wheel {entry['link']}")
            self.ops.append(op)

    def set_wheels(self, actuation, spins):
        require(not any(actuation.steers), 'Carter does not have driven steering joints')
        actual = []
        for op, spin in zip(self.ops, spins, strict=True):
            require(op.Set(degrees(spin)), 'cannot write Carter wheel spin')
            angle = radians(op.Get())
            require(abs(angle - spin) <= 1e-9, 'cannot read back Carter wheel spin')
            actual.append(angle)
        return [0., 0.], actual
