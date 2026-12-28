"""Isolated, read-only OpenUSD height-band projection for single-floor maps."""
import json
import math
from pathlib import Path
import sys

import numpy as np
from PIL import Image
from pxr import Usd, UsdGeom, UsdPhysics
import shapely as geo

if __package__:
    from .usd_stage import TIME, triangles
else:  # launched with -I, never import from the asset's directory
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from usd_stage import TIME, triangles


def clip(poly, height, above):
    result = []
    for a, b in zip(poly[-1:] + poly[:-1], poly, strict=True):
        inside = (b[2] >= height if above else b[2] <= height)
        if inside != (a[2] >= height if above else a[2] <= height):
            result.append(a + (b-a)*((height-a[2])/(b[2]-a[2])))
        if inside:
            result.append(b)
    return result


def band_mesh(vertices, indices, floor, low, high, floors, obstacles):
    """Project clipped faces, plus the interior cut of closed solids spanning the band."""
    contours = []
    middle = (low + high) / 2
    for start in range(0, len(indices), 65536):
        faces = vertices[indices[start:start+65536]]
        heights = faces[:, :, 2]
        base = np.max(np.abs(heights-floor), axis=1) < .002
        for face in faces[base]:
            p = geo.Polygon(face[:, :2])
            if p.area > 0:
                floors.append(p)
        for face in faces[(heights.max(axis=1) >= low) & (heights.min(axis=1) <= high)]:
            poly = clip(clip(list(face), low, True), high, False)
            if poly:
                obstacles.append(geo.MultiPoint(np.asarray(poly)[:, :2]).convex_hull)
            # A vertical wall projects to a line. A sealed cabinet also occupies
            # the region inside its cut, even when both caps lie outside the band.
            if min(face[:, 2]) < middle <= max(face[:, 2]):
                points = [a+(b-a)*((middle-a[2])/(b[2]-a[2])) for a,b in zip(face[[2,0,1]], face, strict=True)
                          if (a[2] >= middle) != (b[2] >= middle)]
                if len(points) == 2:
                    contours.append(np.round(np.asarray(points)[:, :2], 8))
    if contours:
        section = geo.build_area(geo.MultiLineString(contours))
        if not section.is_empty:
            obstacles.append(section)


def project(path, folder, cfg):
    stage = Usd.Stage.Open(str(path), load=Usd.Stage.LoadAll)
    if not stage or stage.GetCompositionErrors():
        raise ValueError('USD 有未解析的引用或组合错误，请核对依赖文件')
    up = str(UsdGeom.GetStageUpAxis(stage))
    unit = UsdGeom.GetStageMetersPerUnit(stage)
    if up not in ('Y', 'Z') or not math.isfinite(unit) or unit <= 0:
        raise ValueError('无效的 USD 长度单位或上轴')
    transform = UsdGeom.XformCache(TIME)
    floor, step = cfg['floor_m'], cfg['grid_mm']/1000
    low, high = floor+cfg['bottom_m'], floor+cfg['top_m']
    floors, obstacles, bounds_used = [], [], set()
    objects = count = 0
    for prim in Usd.PrimRange.Stage(stage, Usd.TraverseInstanceProxies()):
        if prim.IsA(UsdGeom.PointInstancer):
            raise ValueError('包含 PointInstancer，需先展开实例再制图，无法安全忽略')
        if not prim.IsA(UsdGeom.Gprim):
            continue
        image = UsdGeom.Imageable(prim)
        collider = prim.HasAPI(UsdPhysics.CollisionAPI) and UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get(TIME)
        if not collider and (cfg['geometry'] == 'collision' or image.ComputeVisibility(TIME) == 'invisible'
                             or image.ComputePurpose() == 'guide'):
            continue
        kind = prim.GetTypeName()
        if kind == 'Mesh':
            mesh = UsdGeom.Mesh(prim)
            points = np.asarray(mesh.GetPointsAttr().Get(TIME), dtype=np.float32)
            if points.ndim != 2 or points.shape[1] != 3 or not len(points):
                raise ValueError('网格没有默认帧顶点 '+str(prim.GetPath()))
            indices = triangles(mesh, points)
        elif kind in ('Cube', 'Cylinder', 'Cone', 'Sphere', 'Capsule', 'Plane'):
            # Exact for cubes and planes. Curved primitives use their oriented
            # local bound, never the whole asset's world-aligned bounding box.
            limits = UsdGeom.Boundable.ComputeExtentFromPlugins(UsdGeom.Boundable(prim), TIME)
            if limits is None:
                raise ValueError('无法计算图元尺寸 '+str(prim.GetPath()))
            if kind not in ('Cube', 'Plane'):
                bounds_used.add(kind)
            points = np.asarray([[a,b,c] for a in (0,1) for b in (0,1) for c in (0,1)])
            points = np.where(points, np.asarray(limits[1]), np.asarray(limits[0]))
            indices = np.array([[0,1,3],[0,3,2],[4,6,7],[4,7,5],[0,4,5],[0,5,1],
                                [2,3,7],[2,7,6],[0,2,6],[0,6,4],[1,5,7],[1,7,3]])
        else:
            raise ValueError('不支持的几何类型，请先转换为网格 '+str(prim.GetPath()))
        objects += 1
        count += len(indices)
        if count > 3_000_000:
            raise ValueError('超过 300 万三角面，请使用碰撞几何或拆分场景')
        matrix = np.asarray(transform.GetLocalToWorldTransform(prim))
        vertices = (points @ matrix[:3,:3] + matrix[3,:3]) * unit
        if not np.isfinite(vertices).all():
            raise ValueError('USD 包含非有限坐标')
        if up == 'Y':
            vertices = vertices[:, [0,2,1]] * (1,-1,1)
        if vertices[:,2].max() < floor-.002 or vertices[:,2].min() > high:
            continue
        # Do not manufacture floor support from a curved object's bounding box.
        band_mesh(vertices, indices, floor, low, high, floors if kind in ('Cube','Plane','Mesh') else [], obstacles)
    if not floors:
        raise ValueError('未找到地面水平面，请核对楼层高度、单位和几何来源（容差 2 mm）')
    # Intersecting coplanar triangles can produce zero-width holes along a
    # diagonal (GEOS double-precision overlay). Snap only the floor union to
    # nanometres. Never buffer across real voids or simplify obstacle geometry.
    floor_shape = geo.union_all(floors, grid_size=1e-9)
    x0,y0,x1,y1 = cfg.get('bounds') or floor_shape.bounds
    x0, y0 = math.floor(x0/step)*step, math.floor(y0/step)*step
    width, height = math.ceil((x1-x0)/step), math.ceil((y1-y0)/step)
    if min(width,height) < 1 or max(width,height) > 32000 or width*height > 16_000_000:
        raise ValueError('地图超过 1600 万格或单边 32000 格，请裁剪区域或增大栅格')
    occupied = geo.union_all(obstacles)
    geo.prepare(floor_shape)
    geo.prepare(occupied)
    data = np.full((height,width), 127, dtype=np.uint8)
    # Test full cells, including walls thinner than one pixel. Unsupported floor
    # stays unknown. Only crop-aligned cells completely inside the ROI are free.
    xs = x0 + np.arange(width)*step
    chunk = max(1, 65536//width)
    for j in range(0, height, chunk):
        ys = y0 + np.arange(j,min(j+chunk,height))[:,None]*step
        cells = geo.box(xs, ys, xs+step, ys+step)
        block = data[j:j+chunk]
        free = geo.covers(floor_shape, cells)
        if cfg.get('bounds'):
            left, bottom, right, top = cfg['bounds']
            free &= (xs >= left) & (ys >= bottom) & (xs+step <= right) & (ys+step <= top)
        block[free] = 254
        block[geo.intersects(occupied, cells)] = 0
    if not (data == 254).any():
        raise ValueError('所选楼层和高度区间内没有可用地面')
    Image.fromarray(data[::-1]).save(folder/'map.png')
    (folder/'map.yaml').write_text(f'image: map.png\nmode: trinary\nresolution: {step}\norigin: [{x0}, {y0}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    result = dict(config=cfg, projection='height_band_v2', name=path.name, unit=unit, up=up,
                  width=width, height=height, origin=[x0,y0,0],
                  objects=objects, triangles=count, bounds_used=sorted(bounds_used), free=int((data==254).sum()),
                  occupied=int((data==0).sum()), unknown=int((data==127).sum()))
    (folder/'slice.json').write_text(json.dumps(result, ensure_ascii=False, allow_nan=False))
    return result


if __name__ == '__main__':
    try:
        project(Path(sys.argv[1]), Path(sys.argv[2]), json.load(sys.stdin))
    except Exception as exc:
        sys.exit(str(exc))
