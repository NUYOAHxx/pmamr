"""OpenUSD authoring for kinematic vehicle selection. No Kit startup on import."""
from math import degrees, isfinite
from pathlib import Path
import os
import re

from core.config import ROOT
from core.models import Vehicle
from .geometry import check_geometry
from .chassis import templates, body_layout, wheel_layout, mount_scale

BASE = "/base_link"


def _name(key):
    # Encode only names which cannot safely be used verbatim. Reserve the prefix.
    if re.fullmatch("[a-zA-Z_][a-zA-Z_0-9]*", key) and not key.startswith("_id_"):
        return key
    return "_id_" + key.encode().hex()


def _meta(schema, name, value):
    from pxr import Sdf
    types = {int: Sdf.ValueTypeNames.Int, float: Sdf.ValueTypeNames.Double,
             str: Sdf.ValueTypeNames.String, bool: Sdf.ValueTypeNames.Bool}
    schema.GetPrim().CreateAttribute("vehicle:"+name, types[type(value)]).Set(value)


def _box(stage, path, size, color):
    from pxr import UsdGeom
    box = UsdGeom.Cube.Define(stage, path)
    box.CreateSizeAttr(1.)
    box.AddScaleOp().Set(size)
    box.CreateDisplayColorAttr([color])
    return box


def _joint(stage, key, parent, child, offset, axis, sign, rate):
    from pxr import UsdPhysics
    joint = UsdPhysics.RevoluteJoint.Define(stage, BASE+"/joints/"+_name(key))
    joint.CreateBody0Rel().SetTargets([parent])
    joint.CreateBody1Rel().SetTargets([child])
    joint.CreateLocalPos0Attr(offset)
    joint.CreateAxisAttr(axis)
    joint.CreateJointEnabledAttr(False)
    _meta(joint, "name", key)
    _meta(joint, "sign", sign)
    _meta(joint, "maxRadps", float(rate))
    return joint


def _parts(stage, parent, layout, floor=0):
    from pxr import UsdGeom, Vt
    for label, key, offset, scale in layout:
        path = parent+'/'+label
        group = UsdGeom.Xform.Define(stage,path)
        group.AddTranslateOp().Set((offset[0],offset[1],offset[2]+floor))
        if label=='rotor':
            group.AddRotateYOp().Set(0.)
        group.AddScaleOp(UsdGeom.XformOp.PrecisionDouble).Set(scale)
        for name,(points,faces,colors) in templates()[key].items():
            mesh = UsdGeom.Mesh.Define(stage,path+'/'+name)
            mesh.CreateSubdivisionSchemeAttr('none')
            mesh.CreatePointsAttr(Vt.Vec3fArray(points))
            mesh.CreateFaceVertexCountsAttr([len(f) for f in faces])
            mesh.CreateFaceVertexIndicesAttr([i for f in faces for i in f])
            palette = {c:tuple(((c>>i & 255)/255)**2.2 for i in (16,8,0))
                       for c in set(colors)}
            mesh.CreateDisplayColorPrimvar(UsdGeom.Tokens.uniform).Set(
                Vt.Vec3fArray([palette[c] for c in colors]))


def _wheel(stage, w, drive):
    from pxr import UsdGeom, Gf
    path = BASE+"/wheels/"+_name(w.id)
    pivot = UsdGeom.Xform.Define(stage, path)
    pivot.AddTranslateOp().Set(w.xyz_m)
    pivot.AddRotateZOp().Set(degrees(w.yaw_rad))
    _meta(pivot, "id", w.id)
    if w.steer_joint:
        anchor = BASE+"/steer_mounts/"+_name(w.id)
        socket = UsdGeom.Xform.Define(stage, anchor)
        socket.AddTranslateOp().Set(w.xyz_m)
        socket.AddRotateZOp().Set(degrees(w.yaw_rad))
        _parts(stage,anchor,[('fixed','fixed',(0,0,0),mount_scale(w.radius_m,w.width_m))])
        steer = _joint(stage, w.steer_joint, BASE, path, w.xyz_m, "Z",
                       w.steer_sign, w.steer_max_radps)
        steer.CreateLowerLimitAttr(degrees(w.steer_min_rad))
        steer.CreateUpperLimitAttr(degrees(w.steer_max_rad))
        steer.CreateLocalRot0Attr(Gf.Quatf(Gf.Rotation(Gf.Vec3d.ZAxis(),
                                                       degrees(w.yaw_rad)).GetQuat()))
        _meta(steer, "zeroRad", w.steer_zero_rad)
    tire = UsdGeom.Cylinder.Define(stage, path+"/tire")
    tire.CreateAxisAttr("Y")
    tire.CreateRadiusAttr(w.radius_m)
    tire.CreateHeightAttr(w.width_m)
    tire.CreateDisplayColorAttr([(.08, .1, .12)])
    # Keep the nominal cylinder for dimensions without hiding the rollers.
    tire.CreateVisibilityAttr('invisible')
    _parts(stage,path,wheel_layout(drive,w.xyz_m[1]>0,w.handedness,w.radius_m,w.width_m))
    if w.roller_angle_rad is not None:
        _meta(tire, "rollerAngleRad", w.roller_angle_rad)
    if w.handedness is not None:
        _meta(tire, "handedness", w.handedness)
    _joint(stage, w.drive_joint, path, path+"/rotor", (0., 0., 0.), "Y",
           w.drive_sign, w.drive_max_radps)


def _dynamics(stage, base, box, d):
    from pxr import Gf, UsdPhysics, UsdShade
    import numpy as np
    if set(d) != {"mass_kg", "com_m", "inertia_kg_m2", "static_friction",
                  "dynamic_friction", "restitution"}:
        raise ValueError("incomplete or unsupported dynamics")
    mass, mu, sliding, bounce = (d[k] for k in ("mass_kg", "static_friction",
                                               "dynamic_friction", "restitution"))
    com = np.asarray(d["com_m"], dtype=float)
    inertia = np.asarray(d["inertia_kg_m2"], dtype=float)
    if not (all(isfinite(a) for a in (mass, mu, sliding, bounce)) and mass > 0
            and mu >= sliding >= 0 and 0 <= bounce <= 1
            and com.shape == (3,) and np.isfinite(com).all()
            and inertia.shape == (3, 3) and np.isfinite(inertia).all()
            and np.allclose(inertia, inertia.T, atol=1e-12, rtol=0)):
        raise ValueError("invalid dynamics")
    moments, axes = np.linalg.eigh(inertia)
    if moments[0] <= 0 or moments[2] > moments[0]+moments[1]+1e-12:
        raise ValueError("invalid principal inertia")
    if np.linalg.det(axes) < 0:
        axes[:, 0] *= -1
    # Gf uses row vectors. Eigenvectors are columns in numpy.
    quat = Gf.Matrix3d(*axes.T.flatten().tolist()).ExtractRotation().GetQuat()
    api = UsdPhysics.MassAPI.Apply(base.GetPrim())
    api.CreateMassAttr(mass)
    api.CreateCenterOfMassAttr(Gf.Vec3f(*com.tolist()))
    api.CreateDiagonalInertiaAttr(Gf.Vec3f(*moments.tolist()))
    api.CreatePrincipalAxesAttr(Gf.Quatf(quat))
    material = UsdShade.Material.Define(stage, BASE+"/contact")
    contact = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    contact.CreateStaticFrictionAttr(mu)
    contact.CreateDynamicFrictionAttr(sliding)
    contact.CreateRestitutionAttr(bounce)
    UsdShade.MaterialBindingAPI.Apply(box.GetPrim()).Bind(material, materialPurpose="physics")


def build_stage(vehicle: Vehicle, *, mode="kinematic", root=ROOT):
    """Create a new in-memory stage. The caller owns the base pose and timeline."""
    if mode != "kinematic":
        raise ValueError("only kinematic mode is supported")
    size = check_geometry(vehicle)
    dynamics = vehicle.dynamics
    from pxr import Usd, UsdGeom, UsdPhysics
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.)
    base = UsdGeom.Xform.Define(stage, BASE)
    stage.SetDefaultPrim(base.GetPrim())
    UsdPhysics.RigidBodyAPI.Apply(base.GetPrim()).CreateKinematicEnabledAttr(True)
    _meta(base, "drive", vehicle.drive)
    _meta(base, "source", vehicle.source)
    _meta(base, "dynamicsModeled", dynamics is not None)
    center = UsdGeom.Xform.Define(stage, BASE+"/center")
    p = vehicle.base_T_center
    center.AddTranslateOp().Set((p.x_m, p.y_m, vehicle.center_z_m))
    center.AddRotateZOp(UsdGeom.XformOp.PrecisionDouble).Set(degrees(p.yaw_rad))
    box = _box(stage, BASE+"/center/envelope", size, (.2, .55, .7))
    box.CreatePurposeAttr("guide")
    UsdPhysics.CollisionAPI.Apply(box.GetPrim()).CreateCollisionEnabledAttr(True)
    if dynamics is not None:
        _dynamics(stage, base, box, dynamics)
    if vehicle.source == "parametric":
        if vehicle.carter is not None:
            raise ValueError("unexpected Carter options")
        _parts(stage,BASE+"/center/body",body_layout(vehicle.drive,*size,
                                                  vehicle.wheels[0].radius_m,vehicle.caster_xy_m,vehicle.flat_deck),-size[2]/2)
        for wheel in vehicle.wheels:
            _wheel(stage, wheel, vehicle.drive)
    elif vehicle.source == "carter":
        from .carter import reference
        asset = vehicle.carter
        if asset is None:
            raise ValueError("missing Carter asset")
        _meta(base, "assetId", asset.asset_id)
        _meta(base, "assetVersion", asset.version)
        reference(stage, vehicle, Path(root).resolve(), asset.usd, asset.root_prim, asset.joint_map)
    else:
        raise ValueError("unknown vehicle source")
    for group, items in (("sensors", vehicle.sensors), ("payload", vehicle.payload)):
        for a in items:
            path = BASE+"/"+group+"/"+_name(a.id)
            mount = UsdGeom.Xform.Define(stage, path)
            mount.AddTranslateOp().Set(a.xyz_m)
            _meta(mount, "id", a.id)
            _meta(mount, "enabled", a.enabled)
            if a.enabled:
                _box(stage, path+"/bounds", a.size_m, (.95, .56, .18))
    return stage


def export_vehicle(vehicle: Vehicle, output, *, root=ROOT, mode="kinematic"):
    """Write a new portable USDA under root. Never overwrite an existing file."""
    from pxr import Sdf
    root = Path(root).resolve()
    dest = (root/output).resolve()
    if Path(output).is_absolute() or not dest.is_relative_to(root) or dest.suffix != ".usda":
        raise ValueError("expected root-relative .usda")
    stage = build_stage(vehicle, root=root, mode=mode)
    layer = stage.GetRootLayer()
    if vehicle.source == "carter":
        # Rebase on a detached layer so the anonymous stage never resolves the
        # new reference relative to the current process directory.
        copy = Sdf.Layer.CreateAnonymous(".usda")
        copy.TransferContent(layer)
        refs = copy.GetPrimAtPath("/base_link/Carter").referenceList
        ref, = refs.prependedItems
        relative = Path(os.path.relpath(ref.assetPath, dest.parent)).as_posix()
        refs.prependedItems = [Sdf.Reference("./"+relative, ref.primPath)]
        layer = copy
    text = layer.ExportToString()
    dest.parent.mkdir(parents=True, exist_ok=True)
    with dest.open("x", encoding="utf-8") as stream:
        stream.write(text)
    return dest
