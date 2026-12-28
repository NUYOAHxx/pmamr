"""Snapshot visual geometry only. Navigation owns the pose and queries the scene."""
from pathlib import Path
from tempfile import TemporaryDirectory

from vehicle_core.course import require, supplier_file


def insert(stage, target, spec, model):
    from pxr import Usd
    path = supplier_file(spec)
    with TemporaryDirectory() as folder:
        source = path
        if path.suffix.lower() == ".urdf":
            from isaac_runtime.supplier import convert_urdf
            source = convert_urdf(path, Path(folder))
        src = Usd.Stage.Open(str(source))
        require(src and not src.GetCompositionErrors(), "厂商车辆图层或引用不完整")
        return snapshot(src, stage, target, spec, model)


def snapshot(src, stage, target, spec, model):
    from pxr import Usd, UsdGeom as G, Gf
    root = G.Xform.Define(stage, target)
    shift = root.AddTranslateOp(G.XformOp.PrecisionDouble)
    root.AddRotateZOp().Set(spec["rotation"])
    if G.GetStageUpAxis(src) == G.Tokens.y:
        root.AddRotateXOp().Set(90.)
    scale = G.GetStageMetersPerUnit(src)
    root.AddScaleOp(G.XformOp.PrecisionDouble).Set(Gf.Vec3d(scale))
    cache = G.XformCache()
    count = 0
    # Never reference the original articulation, colliders, scripts or graphs in the query scene.
    for prim in Usd.PrimRange.Stage(src, Usd.TraverseInstanceProxies()):
        require(not prim.IsA(G.PointInstancer), "厂商车辆包含点实例，请先展开为独立网格")
        obj = G.Gprim(prim)
        if not obj or obj.ComputeVisibility() == G.Tokens.invisible or obj.ComputePurpose() not in ('default','render'):
            continue
        kind = prim.GetTypeName()
        require(kind in ('Mesh','Cube','Sphere','Cylinder','Capsule','Cone'), f"不支持的厂商几何 · {kind}")
        dst = stage.DefinePrim(f"{target}/Part_{count}", kind)
        G.Xformable(dst).AddTransformOp().Set(cache.GetLocalToWorldTransform(prim))
        for name in ('points','faceVertexCounts','faceVertexIndices','holeIndices','orientation','doubleSided',
                     'subdivisionScheme','normals','size','axis','radius','height','primvars:displayColor',
                     'primvars:displayColor:indices','primvars:displayOpacity','primvars:displayOpacity:indices'):
            attr = prim.GetAttribute(name)
            if not attr or not attr.HasAuthoredValueOpinion():
                continue
            value = attr.Get()
            if value is not None:
                out = dst.CreateAttribute(name, attr.GetTypeName(), custom=False)
                out.Set(value)
                if attr.HasAuthoredMetadata('interpolation'):
                    out.SetMetadata('interpolation', attr.GetMetadata('interpolation'))
        count += 1
    require(count, "厂商模型没有可见几何，请检查模型与网格文件")
    box = G.BBoxCache(Usd.TimeCode.Default(), ['default']).ComputeWorldBound(root.GetPrim()).ComputeAlignedRange()
    dims = list(box.GetSize())
    require(all(0 < a <= b + .0001 for a,b in zip(dims,(model.length, model.width, model.height), strict=True)),
            "厂商模型超出车辆尺寸，请核对方向和长宽高 · 实测 mm " + " × ".join(f"{v*1000:.2f}" for v in dims))
    mid = box.GetMidpoint()
    shift.Set(Gf.Vec3d(model.center_x-mid[0], model.center_y-mid[1], -box.GetMin()[2]))
    return dict(name=Path(spec["path"]).name, sha256=spec["sha256"], rotation=spec["rotation"],
                dimensions_m=dims, parts=count, mode="kinematic")
