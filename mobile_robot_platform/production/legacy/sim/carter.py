"""Local Nova Carter reference adapter. Source layers remain read-only."""
from math import dist, isfinite
from pathlib import Path
import re

from .vehicle_usd import BASE, _meta, _name


def _local(root, parent, value):
    if not value or any(c in str(value) for c in ":\\@[]<>$`") or Path(value).is_absolute():
        raise ValueError(f"expected local relative asset: {value}")
    path = (parent/value).resolve()
    if not path.is_relative_to(root) or not path.is_file():
        raise ValueError(f"missing or outside root: {path}")
    return path


def _audit(root, source):
    """Inspect authored paths on each layer before stage composition."""
    from pxr import UsdUtils
    pending, seen = [source], set()
    while pending:
        path = pending.pop()
        if path in seen:
            continue
        seen.add(path)
        if path.suffix.lower() not in (".usd", ".usda", ".usdc"):
            raise ValueError(f"unsupported USD layer: {path}")
        layers, refs, payloads = UsdUtils.ExtractExternalReferences(str(path))
        for name in layers + refs + payloads:
            dep = _local(root, path.parent, name)
            if dep.suffix.lower() in (".usd", ".usda", ".usdc") or name in layers+payloads:
                pending.append(dep)
            elif dep.suffix.lower() not in (".png", ".jpg", ".jpeg", ".exr", ".tga",
                                            ".bmp", ".tif", ".tiff", ".hdr", ".dds"):
                raise ValueError(f"unsupported external dependency: {dep}")


def _match_wheel(stage, wheel, joint):
    from pxr import Gf, UsdGeom, Usd
    if not joint:
        raise ValueError(f"missing revolute joint {wheel.drive_joint}")
    bodies = joint.GetBody0Rel().GetTargets()
    targets = joint.GetBody1Rel().GetTargets()
    if len(bodies) != 1 or len(targets) != 1 or not stage.GetPrimAtPath(targets[0]):
        raise ValueError(f"missing joint bodies {wheel.drive_joint}")
    basis = Gf.Vec3f.Axis("XYZ".index(joint.GetAxisAttr().Get()))
    frames = ((bodies[0], joint.GetLocalPos0Attr(), joint.GetLocalRot0Attr()),
              (targets[0], joint.GetLocalPos1Attr(), joint.GetLocalRot1Attr()))
    for body, position, orientation in frames:
        frame = UsdGeom.Xformable(stage.GetPrimAtPath(body))
        if not frame:
            raise ValueError(f"missing joint frame {wheel.drive_joint}")
        world = frame.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        error = dist(world.Transform(position.Get()), wheel.xyz_m)
        if not isfinite(error) or error > 1e-5:
            raise ValueError(f"{wheel.id} anchor error {error:g} m")
        axis = world.TransformDir(orientation.Get().Transform(basis)).GetNormalized()
        if not dist(axis, tuple(wheel.drive_sign*x for x in wheel.axis)) <= 1e-5:
            raise ValueError(f"{wheel.id} axis mismatch")
    if any(isfinite(attr.Get()) for attr in
           (joint.GetLowerLimitAttr(), joint.GetUpperLimitAttr())):
        raise ValueError(f"{wheel.id} drive rotation is limited")


def reference(stage, vehicle, root, usd, prim, mapping):
    from pxr import Usd, UsdGeom, UsdPhysics
    source = _local(root, root, usd)
    _audit(root, source)
    asset = Usd.Stage.Open(str(source))
    if (not asset.HasAuthoredMetadata("metersPerUnit") or UsdGeom.GetStageMetersPerUnit(asset) != 1.
            or not asset.HasAuthoredMetadata("upAxis") or UsdGeom.GetStageUpAxis(asset) != "Z"):
        raise ValueError("Carter must declare metersPerUnit=1 and upAxis=Z")
    if not prim:
        if not asset.GetDefaultPrim():
            raise ValueError("missing Carter default prim")
        prim = str(asset.GetDefaultPrim().GetPath())
    if not re.fullmatch(r"(/[a-zA-Z_]\w*)+", prim) or not asset.GetPrimAtPath(prim):
        raise ValueError(f"missing Carter root {prim}")
    if asset.GetCompositionErrors():
        raise ValueError(f"Carter composition errors: {asset.GetCompositionErrors()}")
    path = BASE+"/Carter"
    instance = stage.DefinePrim(path)
    instance.GetReferences().AddReference(str(source), prim)
    if stage.GetCompositionErrors():
        raise ValueError(f"reference errors: {stage.GetCompositionErrors()}")
    # Instance proxies cannot be edited. Expand only within our override layer.
    for node in Usd.PrimRange(instance):
        if node.IsInstance():
            node.SetInstanceable(False)
    for node in Usd.PrimRange(instance, Usd.TraverseInstanceProxies()):
        if node.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI(node).CreateRigidBodyEnabledAttr(False)
        if node.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI(node).CreateCollisionEnabledAttr(False)
        if node.IsA(UsdPhysics.Joint):
            UsdPhysics.Joint(node).CreateJointEnabledAttr(False)
        if node.HasAPI(UsdPhysics.ArticulationRootAPI):
            node.RemoveAPI(UsdPhysics.ArticulationRootAPI)

    # Compare bounds in the declared center frame, including the offset.
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render", "proxy"])
    bounds = cache.ComputeWorldBound(instance)
    center = UsdGeom.Xformable(stage.GetPrimAtPath(BASE+"/center"))
    bounds.Transform(center.ComputeLocalToWorldTransform(Usd.TimeCode.Default()).GetInverse())
    measured = bounds.ComputeAlignedRange()
    e = vehicle.envelope
    half = (e.length_m/2, e.width_m/2, e.height_m/2)
    delta = tuple(v-sign*h for sign, edge in ((-1, measured.GetMin()), (1, measured.GetMax()))
                  for v, h in zip(edge, half))
    if not all(abs(x) <= 1e-5 for x in delta):
        raise ValueError(f"Carter envelope delta (min, max) m: {delta}")
    if not mapping or set(mapping) != {w.drive_joint for w in vehicle.wheels}:
        raise ValueError("expected one Carter mapping per drive joint")
    for wheel in vehicle.wheels:
        name = mapping[wheel.drive_joint]
        if not re.fullmatch(r"[a-zA-Z_]\w*(/[a-zA-Z_]\w*)*", name):
            raise ValueError(f"invalid relative joint path: {name}")
        joint = UsdPhysics.RevoluteJoint.Get(stage, path+"/"+name)
        _match_wheel(stage, wheel, joint)
        _meta(joint, "name", wheel.drive_joint)
        _meta(joint, "sign", wheel.drive_sign)
        _meta(joint, "maxRadps", wheel.drive_max_radps)
        instance.CreateRelationship("vehicle:"+_name(wheel.id)).SetTargets([joint.GetPath()])
