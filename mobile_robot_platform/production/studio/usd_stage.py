"""Read-only OpenUSD worker. Stream packed geometry, then a JSON index and its uint32 length.

Runs outside the API and Kit processes. Gf row-major matrix bytes are also the
column-major representation of the transposed transform expected by Three.js.
"""

import json
import struct
import sys
from collections import Counter
from math import isfinite
from pathlib import Path

import mapbox_earcut
import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdShade

TIME = Usd.TimeCode.Default()


def triangles(mesh, points, area=None, matrix=None):
    counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get(TIME), dtype=np.int64)
    ids = np.asarray(mesh.GetFaceVertexIndicesAttr().Get(TIME), dtype=np.int32)
    if (
        counts.ndim != 1
        or not counts.size
        or counts.min() < 3
        or counts.sum() != ids.size
        or ids.min() < 0
        or ids.max() >= len(points)
    ):
        raise ValueError("无效的面或顶点索引")
    holes = mesh.GetHoleIndicesAttr().Get(TIME)
    if area is not None and len(counts) > 4096:
        # Cull faces before building temporary quad coordinates and normals.
        # Prefix offsets keep faces, holes and the original winding together.
        offsets = np.empty(len(counts) + 1, dtype=np.int64)
        offsets[0] = 0
        np.cumsum(counts, out=offsets[1:])
        keep = area.faces(points, ids, offsets, matrix)
        if holes:
            keep[list(holes)] = False
        if not keep.any():
            return np.empty((0, 3), dtype=np.int32)
        if not keep.all():
            ids = ids[np.repeat(keep, counts)]
            counts = counts[keep]
        holes = None
    if np.all(counts == 3) and not holes:
        return ids.reshape(-1, 3)
    ends = counts.cumsum()
    mask = counts == 3
    if holes:
        mask[list(holes)] = False
    parts = [ids[ends[mask, None] + np.arange(-3, 0)]]
    # Vectorize convex quads, project concave or larger faces to the dominant plane.
    quad = counts == 4
    if holes:
        quad[list(holes)] = False
    if quad.any():
        q = ids[ends[quad, None] + np.arange(-4, 0)]
        coords = points[q]
        edges = np.roll(coords, -1, axis=1) - coords
        normals = np.cross(edges, np.roll(edges, -1, axis=1))
        convex = (np.einsum("ijk,ik->ij", normals, normals.sum(axis=1)) > 0).all(axis=1)
        parts.extend([q[convex][:, [0, 1, 2]], q[convex][:, [0, 2, 3]]])
        mask[np.flatnonzero(quad)[convex]] = True
    if holes:
        mask[list(holes)] = True
    for i in np.flatnonzero(~mask):
        face = ids[ends[i] - counts[i] : ends[i]]
        xyz = points[face]
        normal = np.cross(xyz, np.roll(xyz, -1, axis=0)).sum(axis=0)
        xy = np.delete(xyz, np.argmax(abs(normal)), axis=1)
        result = mapbox_earcut.triangulate_float32(xy, np.array([len(face)], dtype=np.uint32))
        parts.append(face[result].reshape(-1, 3))
    return np.concatenate(parts)


def color(prim):
    value = UsdGeom.Gprim(prim).GetDisplayColorAttr().Get(TIME)
    if value:
        return list(value[0])
    material, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
    if material:
        shader = material.ComputeSurfaceSource()[0]
        if shader:
            for name in ("diffuseColor", "diffuse_color_constant", "base_color"):
                field = shader.GetInput(name)
                rgb = field.Get(TIME) if field else None
                if rgb is not None and isinstance(rgb, Gf.Vec3f):
                    return list(rgb)
    return [0.37, 0.49, 0.56]


OVERVIEW_BYTES = 64 * 1024**2
OVERVIEW_LIMIT = 25_000
WALK_LIMIT = 150_000


def overview_prims(stage):
    # The default predicate hides unloaded payload roots, including their extentsHint.
    predicate = Usd.PrimIsActive & Usd.PrimIsDefined & ~Usd.PrimIsAbstract
    return Usd.PrimRange.Stage(stage, Usd.TraverseInstanceProxies(predicate))


def layer_bytes(stage):
    """Sum local layer sizes without decoding any mesh buffers."""
    size = 0
    for layer in stage.GetUsedLayers():
        path = Path(layer.realPath)
        if path.is_file():
            size += path.stat().st_size
    return size


def needs_overview(stage):
    """Check composed layers without loading payloads or fetching mesh buffers."""
    if layer_bytes(stage) >= OVERVIEW_BYTES:
        return True
    for n, prim in enumerate(overview_prims(stage)):
        if n >= 4000 or prim.HasPayload() or prim.IsA(UsdGeom.PointInstancer):
            return True
    return False


def overview(stage, output, file, size=0):
    """Bound the browser work. Never decode a mesh's points or expand point instances."""
    objects = []
    warnings = Counter()
    transforms = UsdGeom.XformCache(TIME)
    count = hidden = 0
    for error in stage.GetCompositionErrors():
        warnings[str(error)[:250]] += 1
    walk = iter(overview_prims(stage))
    for prim in walk:
        if len(objects) >= OVERVIEW_LIMIT or count >= WALK_LIMIT:
            warnings["达到概览预算，仅显示部分区域"] += 1
            break
        count += 1
        image = UsdGeom.Imageable(prim)
        if image and (image.ComputeVisibility(TIME) == UsdGeom.Tokens.invisible or
                      image.ComputePurpose() == UsdGeom.Tokens.guide):
            walk.PruneChildren()
            hidden += 1
            continue
        bound = UsdGeom.Boundable(prim)
        if not bound and not prim.HasPayload() and not prim.HasAttribute("extentsHint"):
            continue
        try:
            extent = prim.GetAttribute("extentsHint")
            limits = extent.Get(TIME) if extent else None
            if limits is None and bound:
                limits = bound.GetExtentAttr().Get(TIME)
                if prim.GetTypeName() in ("Cube", "Sphere", "Cylinder", "Cone", "Capsule", "Plane"):
                    limits = UsdGeom.Boundable.ComputeExtentFromPlugins(bound, TIME)
            if limits is None or len(limits) < 2:
                warnings["缺少预计算边界，已略过几何或载荷"] += 1
                continue
            lo, hi = np.asarray(limits[:2], dtype=float)
            if not np.isfinite([lo,hi]).all() or np.any(hi < lo):
                raise ValueError("无效外廓")
            local = np.eye(4)
            local[:3,:3] = np.diag(np.maximum(hi-lo, 1e-6))
            local[3,:3] = (hi+lo)/2
            matrix = np.asarray(local @ np.asarray(transforms.GetLocalToWorldTransform(prim)), dtype="<f4")
            if not np.isfinite(matrix).all():
                raise ValueError("无效变换")
            offset = output.tell()
            output.write(matrix.tobytes())
            objects.append(dict(path=str(prim.GetPath()), geometry=0, color=[.27,.41,.49],
                                matrices=[offset,16]))
            walk.PruneChildren()
        except (RuntimeError, ValueError, TypeError):
            warnings["无法读取对象边界"] += 1
    if not objects:
        raise ValueError("没有可用的预计算边界。请使用二维地图，或在查看 USD 中选择精细读取。")
    info = dict(file=Path(file).name, overview=True, up=str(UsdGeom.GetStageUpAxis(stage)),
                unit=UsdGeom.GetStageMetersPerUnit(stage), layers=len(stage.GetUsedLayers())-1,
                bytes=size, prims=count, count=len(objects), hidden=hidden, anchors={}, objects=objects,
                geometries=[dict(kind="Cube",size=1)], warnings=dict(warnings.most_common(20)),
                issues=sum(warnings.values()))
    return finish(info,output)


class Region:
    """Square on the viewer's horizontal plane, measured in metres."""
    def __init__(self, region, unit, up):
        x, y, width = region
        if not all(isfinite(v) for v in region) or width not in (5, 10, 20, 40, 80):
            raise ValueError("无效的分区参数")
        self.center = np.array([x, y]) / unit
        self.radius = width / (2 * unit)
        self.axes = [0, 1 if up == "Z" else 2]
        if up == "Y":
            self.center[1] *= -1

    def intersects(self, limits, matrices):
        # Project the oriented box using absolute half-axis contributions.
        lo, hi = limits
        planes = np.asarray(matrices)[:, :, self.axes]
        delta = np.append((hi + lo) / 2, 1) @ planes - self.center
        half = ((hi - lo) / 2) @ np.abs(planes[:, :3])
        return (np.abs(delta) <= self.radius + half + 1e-7).all(axis=1)

    def faces(self, points, ids, offsets, matrix):
        # Keep entire polygons crossing a boundary, never invent cut surfaces.
        planes = matrix[:, self.axes]
        keep = np.empty(len(offsets) - 1, dtype=bool)
        for start in range(0, len(keep), 32768):
            end = min(len(keep), start + 32768)
            indices = ids[offsets[start]:offsets[end]]
            starts = offsets[start:end] - offsets[start]
            xy = points[indices] @ planes[:3] + planes[3] - self.center
            low = np.minimum.reduceat(xy, starts, axis=0)
            high = np.maximum.reduceat(xy, starts, axis=0)
            keep[start:end] = ((low <= self.radius + 1e-7) & (high >= -self.radius - 1e-7)).all(1)
        return keep


def load_region(stage, area):
    # Load one payload level at a time. Unknown bounds must never exclude a cell.
    seen = set()
    while True:
        batch = []
        transforms = UsdGeom.XformCache(TIME)
        for path in stage.FindLoadable():
            if path in seen:
                continue
            seen.add(path)
            prim = stage.GetPrimAtPath(path)
            if not prim or prim.IsLoaded():
                continue
            hint = prim.GetAttribute("extentsHint")
            values = hint.Get(TIME) if hint else None
            if values is not None and len(values) >= 2 and len(values) % 2 == 0:
                boxes = np.asarray(values, dtype=float).reshape(-1, 2, 3)
                valid = boxes[(boxes[:, 0] <= boxes[:, 1]).all(1)]
                if len(valid) and np.isfinite(valid).all():
                    limits = valid[:, 0].min(0), valid[:, 1].max(0)
                    if not area.intersects(limits, [transforms.GetLocalToWorldTransform(prim)])[0]:
                        continue
            batch.append(path)
        if not batch:
            return
        stage.LoadAndUnload(batch, [], Usd.LoadWithoutDescendants)


def local_limits(prim):
    bound = UsdGeom.Boundable(prim)
    if prim.IsA(UsdGeom.Mesh):
        limits = bound.GetExtentAttr().Get(TIME)
        if limits is None or len(limits) != 2 or not np.isfinite(limits).all() or np.any(np.asarray(limits[0]) > np.asarray(limits[1])):
            points = np.asarray(UsdGeom.Mesh(prim).GetPointsAttr().Get(TIME))
            if points.ndim != 2 or not len(points):
                raise ValueError("网格没有默认帧顶点")
            limits = [points.min(0), points.max(0)]
    else:
        limits = UsdGeom.Boundable.ComputeExtentFromPlugins(bound, TIME)
    if limits is None or len(limits) != 2:
        raise ValueError("无法计算分区边界")
    return np.asarray(limits, dtype=float)


def convert(file, output, anchors=(), detail="full", machines=(), region=None):
    if detail not in ("auto","overview","full", "standard", "local") or (detail in ("standard", "local")) != (region is not None):
        raise ValueError("无效的预览方式")
    root = Path(file)
    stage = Usd.Stage.Open(str(file), load=Usd.Stage.LoadAll if detail=="full" else Usd.Stage.LoadNone)
    if not stage:
        raise ValueError("无法打开 USD 根文件")
    if not isfinite(UsdGeom.GetStageMetersPerUnit(stage)) or UsdGeom.GetStageMetersPerUnit(stage) <= 0:
        raise ValueError("无效的场景单位")
    size = layer_bytes(stage)
    if detail=="overview" or (detail=="auto" and (root.stat().st_size >= OVERVIEW_BYTES or needs_overview(stage))):
        return overview(stage,output,file,size)
    unit = UsdGeom.GetStageMetersPerUnit(stage)
    up = str(UsdGeom.GetStageUpAxis(stage))
    if not isfinite(unit) or unit <= 0 or up not in ("Y", "Z"):
        raise ValueError("无效的场景单位或向上轴")
    area = Region(region, unit, up) if region else None
    if area:
        load_region(stage, area)
        size = layer_bytes(stage)
    xforms = UsdGeom.XformCache(TIME)
    geometries = []
    objects = []
    cache = {}
    compact_limits = {}
    machine_roots = set(machines)
    warnings = Counter()
    for error in stage.GetCompositionErrors():
        warnings["图层组合异常：" + str(error)[:350]] += 1
    skipped = 0
    prim_count = 0
    render_count = 0

    def add(array, dtype):
        data = np.ascontiguousarray(array, dtype=dtype)
        if not np.isfinite(data).all():
            raise ValueError("几何数据含无效数值")
        # Each slice must support a direct typed-array view in the browser.
        output.write(bytes(-output.tell() % 4))
        start = output.tell()
        output.write(memoryview(data).cast("B"))
        return [start, data.size]

    def geometry(prim, matrices, exact):
        source = prim.GetPrimInPrototype() if prim.IsInstanceProxy() else prim
        key = source.GetPath()
        kind = prim.GetTypeName()
        if kind == "Mesh":
            # USD uses row vectors. Bound the Euclidean quantization error for
            # every instance, including non-uniform scales and shear.
            linear = np.asarray(matrices)[:, :3, :3]
            stretch = unit * np.linalg.norm(linear, axis=(1, 2)).max()
            # A shared prototype may also appear at a different scale or on an
            # audited machine. Never reuse a compact copy for precision picking.
            exact = exact or stretch > compact_limits.get(key, float("inf"))
            if exact:
                key = (key, "float")
        if key in cache:
            return cache[key]
        shape = {"kind": kind}
        if kind == "Mesh":
            mesh = UsdGeom.Mesh(prim)
            points = np.asarray(mesh.GetPointsAttr().Get(TIME), dtype=np.float32)
            if points.ndim != 2 or points.shape[1] != 3 or not len(points):
                raise ValueError("网格没有默认帧顶点")
            if area and len(matrices) == 1 and not prim.IsInstanceProxy():
                faces = triangles(mesh, points, area, matrices[0])
                if not faces.size:
                    return None
                if len(points) > 4096 or faces.size < len(points):
                    used, ids = np.unique(faces, return_inverse=True)
                    points, faces = points[used], ids.reshape(-1, 3)
            else:
                faces = triangles(mesh, points)
            if not faces.size:
                raise ValueError("网格没有可渲染面")
            if mesh.GetOrientationAttr().Get() == UsdGeom.Tokens.leftHanded:
                faces = faces[:, ::-1]
            lo = points.min(axis=0).astype(np.float64)
            half = (points.max(axis=0) - lo) / 2
            center = lo + half
            # Reserve 0.1 mm for position encoding, independent of scene units.
            error = np.linalg.norm(half) / 65534
            if not exact and error and error * stretch <= 0.0001:
                scale = np.where(half > 0, half, 1.0)
                encoded = np.empty_like(points, dtype="<i2")
                for start in range(0, len(points), 65536):
                    block = slice(start, start + 65536)
                    encoded[block] = np.rint((points[block] - center) * (32767 / scale))
                shape.update(points=add(encoded, "<i2"), bounds=[*center, *scale])
                compact_limits[key] = 0.0001 / error
            else:
                shape["points"] = add(points, "<f4")
            # WebGL2 reserves 0xffff for primitive restart.
            narrow = bool(faces.max() < 65535)
            shape.update(indices=add(faces, "<u2" if narrow else "<u4"), index16=narrow)
        elif kind in ("Cube", "Sphere", "Cylinder", "Cone", "Capsule", "Plane"):
            for name in ("size", "radius", "height", "width", "length", "axis"):
                attr = prim.GetAttribute(name)
                if attr and attr.Get(TIME) is not None:
                    shape[name] = attr.Get(TIME)
        else:
            raise ValueError("不支持的图元：" + str(kind))
        if kind != "Mesh":
            shared = tuple(shape.items())
            if shared in cache:
                cache[key] = cache[shared]
                return cache[key]
            cache[shared] = len(geometries)
        cache[key] = len(geometries)
        geometries.append(shape)
        return cache[key]

    def emit(prim, matrices, name):
        nonlocal render_count
        # Point instance paths start with the outer instancer, like the UI path.
        path = name.split(" → ", 1)[0]
        while machine_roots and path and path not in machine_roots:
            path = path.rpartition("/")[0]
        proxy = False
        if area:
            limits = local_limits(prim)
            matrices = np.asarray(matrices)
            matrices = matrices[area.intersects(limits, matrices)]
            if not len(matrices):
                return
            proxy = detail == "standard" and prim.IsA(UsdGeom.Mesh)
        if proxy:
            lo, hi = limits
            box = np.eye(4)
            box[:3, :3] = np.diag(np.maximum(hi - lo, 1e-6))
            box[3, :3] = (hi + lo) / 2
            matrices = box @ matrices
            if "proxy" not in cache:
                cache["proxy"] = len(geometries)
                geometries.append(dict(kind="Cube", size=1))
            index = cache["proxy"]
        else:
            index = geometry(prim, matrices, path in machine_roots)
            if index is None:
                return
        if render_count + len(matrices) > 2_000_000:
            raise OverflowError("场景实例超过 200 万，请分区加载")
        objects.append(
            {"path": name, "geometry": index, "color": color(prim), "matrices": add(matrices, "<f4")}
        )
        render_count += len(matrices)

    def visible(prim):
        image = UsdGeom.Imageable(prim)
        return (
            image.ComputeVisibility(TIME) != UsdGeom.Tokens.invisible
            and image.ComputePurpose() != UsdGeom.Tokens.guide
        )

    def instances(prim, parents, chain=()):
        if prim.GetPath() in chain or len(chain) >= 16:
            raise ValueError("点实例原型循环或嵌套过深")
        chain = (*chain, prim.GetPath())
        inst = UsdGeom.PointInstancer(prim)
        targets = inst.GetPrototypesRel().GetTargets()
        indices = np.asarray(inst.GetProtoIndicesAttr().Get(TIME))
        transforms = inst.ComputeInstanceTransformsAtTime(
            TIME, TIME, inst.IncludeProtoXform, inst.IgnoreMask
        )
        if len(transforms) != len(indices):
            raise ValueError("实例索引与变换数量不同")
        mask = inst.ComputeMaskAtTime(TIME)
        if not len(indices):
            return
        if indices.min() < 0 or indices.max() >= len(targets):
            raise ValueError("实例索引超出原型列表")
        transforms = np.asarray(transforms)
        for i, target in enumerate(targets):
            chosen = indices == i
            if mask:
                chosen &= np.asarray(mask, dtype=bool)
            if not chosen.any():
                continue
            proto = stage.GetPrimAtPath(target)
            if not proto:
                raise ValueError("点实例原型缺失")
            if chosen.sum() * len(parents) > 2_000_000:
                raise OverflowError("点实例超过 200 万，请分区加载")
            # IncludeProtoXform already includes the prototype root. Compose each
            # descendant relative to it, once for every visible parent instance.
            world = (transforms[chosen, None] @ parents).reshape(-1, 4, 4)
            leaves = iter(Usd.PrimRange(proto, Usd.TraverseInstanceProxies()))
            for leaf in leaves:
                if leaf != proto and leaf.GetPath() in prototypes:
                    leaves.PruneChildren()
                    continue
                nested = leaf.IsA(UsdGeom.PointInstancer)
                if not (nested or leaf.IsA(UsdGeom.Gprim)) or not visible(leaf):
                    continue
                local, _ = xforms.ComputeRelativeTransform(leaf, proto)
                matrices = np.asarray(local) @ world
                if nested:
                    instances(leaf, matrices, chain)
                else:
                    emit(leaf, matrices, " → ".join(map(str, (*chain, leaf.GetPath()))))

    prims = Usd.PrimRange.Stage(stage, Usd.TraverseInstanceProxies())
    prototypes = {
        target
        for p in prims
        if p.IsA(UsdGeom.PointInstancer)
        for target in UsdGeom.PointInstancer(p).GetPrototypesRel().GetTargets()
    }
    traversal = iter(Usd.PrimRange.Stage(stage, Usd.TraverseInstanceProxies()))
    for prim in traversal:
        prim_count += 1
        if prim.GetPath() in prototypes:
            traversal.PruneChildren()
            continue
        if not (prim.IsA(UsdGeom.Gprim) or prim.IsA(UsdGeom.PointInstancer)):
            continue
        try:
            if not visible(prim):
                skipped += 1
            elif prim.IsA(UsdGeom.PointInstancer):
                instances(prim, np.asarray(xforms.GetLocalToWorldTransform(prim))[None])
            else:
                emit(prim, [xforms.GetLocalToWorldTransform(prim)], str(prim.GetPath()))
        except (ValueError, RuntimeError, TypeError, IndexError) as exc:
            warnings[str(exc)[:250]] += 1
    measured = {}
    for name in anchors:
        prim = stage.GetPrimAtPath(name)
        if prim and prim.IsA(UsdGeom.Xformable):
            v = xforms.GetLocalToWorldTransform(prim).ExtractTranslation()
            measured[name] = [unit * v[0], unit * (v[1] if up == "Z" else -v[2])]
        else:
            warnings["无法读取锚点 " + name] += 1
    if not objects:
        if area:
            raise ValueError("该分区没有可显示的几何，请移动中心或扩大范围。" + "；".join(list(warnings)[:3]))
        raise ValueError("根场景中没有可显示的默认帧几何。" + "；".join(list(warnings)[:3]))
    info = {
        "file": Path(file).name,
        "up": up,
        "unit": unit,
        "layers": len(stage.GetUsedLayers(includeClipLayers=False)) - 1,
        "bytes": size,
        "prims": prim_count,
        "count": render_count,
        "hidden": skipped,
        "anchors": measured,
        "geometries": geometries,
        "objects": objects,
        "warnings": dict(warnings.most_common(30)),
        "issues": sum(warnings.values()),
    }
    if area:
        info.update(region=region, overview=detail == "standard")
    return finish(info,output)


def finish(info,output):
    info["format"] = 2
    meta = json.dumps(info, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode()
    output.write(meta)
    output.write(struct.pack("<I", len(meta)))
    return info


if __name__ == "__main__":
    try:
        with Path(sys.argv[2]).open("xb") as stream:
            request = json.load(sys.stdin)
            if isinstance(request, list):
                request = {"anchors": request}
            convert(sys.argv[1], stream, request["anchors"], sys.argv[3] if len(sys.argv) > 3 else "full",
                    request.get("machines", ()), request.get("region"))
    except (ValueError, RuntimeError, TypeError, OSError, OverflowError) as exc:
        print("USD：" + str(exc)[:800], file=sys.stderr)
        sys.exit(1)
