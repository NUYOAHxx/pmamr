"""Derive docking stations for a site USD scene from its audited machine geometry.

Reads a production course JSON (vehicle, map, coverage.machine_roots and map_from_world),
takes each machine root's collision geometry from the USD stage in the vehicle's height
band, and proposes the best free docking face per machine. The result is a JSON list of
Studio stops that can be pasted into a project draft:

    [{"id": "Claw0", "machine_root": "/FAB/NXP01/Claw0", "side": "front",
      "gap_mm": 120.0, "station_map": [1.581572, 4.264474, 2.094395102319123]}]

Every candidate is verified with the same planning grid, envelope and docking geometry as
the simulator (`vehicle_core.workbench.target_center` / `Grid.footprint_free`): the dock
pose and a straight approach corridor behind it must be free, and the machine surface
must be where the map says it is. Directions that fail are skipped and reported on stderr.

Run from the project root:  python3 -B tools/stations_from_scene.py configs/fab-site.course.json
"""
from itertools import pairwise
import argparse
import json
import math
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from pxr import Gf, Tf, Usd, UsdGeom, UsdPhysics  # noqa: E402

from vehicle_core.course import load_case, require  # noqa: E402
from vehicle_core.model import Pose, wrap  # noqa: E402
from vehicle_core.workbench import target_center  # noqa: E402

TIME = Usd.TimeCode.Default()
FACE_EPS = 1e-6       # metres: tolerance for coplanar collision faces
LENGTH_EPS = 0.001    # metres: precision of the reported clear corridor length
SURFACE_DEPTH = 0.03  # metres behind the station point that must belong to the machine
SLIDE_STEP = 0.03     # metres: step along a face while searching for a free dock position


def collision_faces(prim):
    """Read local face topology. An extent alone cannot establish a docking surface."""
    if prim.IsA(UsdGeom.Cube):
        size = UsdGeom.Cube(prim).GetSizeAttr().Get(TIME)
        require(size and size > 0, f'{prim.GetPath()} 碰撞体尺寸无效')
        r = size / 2
        for axis in range(3):
            for side in (-r, r):
                face = [(side, x, y) for x, y in ((-r, -r), (r, -r), (r, r), (-r, r))]
                yield [p[axis:] + p[:axis] for p in face]
    elif prim.IsA(UsdGeom.Mesh):
        mesh = UsdGeom.Mesh(prim)
        points = mesh.GetPointsAttr().Get(TIME)
        counts = mesh.GetFaceVertexCountsAttr().Get(TIME)
        indices = mesh.GetFaceVertexIndicesAttr().Get(TIME)
        holes = set(mesh.GetHoleIndicesAttr().Get(TIME) or [])
        require(points and counts and indices and sum(counts) == len(indices)
                and all(n >= 3 for n in counts) and all(0 <= i < len(points) for i in indices),
                f'{prim.GetPath()} 的碰撞网格无效')
        start = 0
        for index, count in enumerate(counts):
            if index not in holes:
                yield [points[i] for i in indices[start:start + count]]
            start += count
    else:
        raise ValueError(f'{prim.GetPath()} 不支持验证 {prim.GetTypeName()} 碰撞面')


def scene_faces(stage, root):
    """World-space polygons of enabled collision prims under one machine."""
    prim = stage.GetPrimAtPath(root)
    require(prim.IsValid() and prim.IsActive(), '场景中找不到机台：' + root)
    transforms = UsdGeom.XformCache(TIME)
    faces = []
    for p in Usd.PrimRange(prim, Usd.TraverseInstanceProxies()):
        if not p.IsA(UsdGeom.Gprim) or not p.HasAPI(UsdPhysics.CollisionAPI):
            continue
        if UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Get(TIME) is False:
            continue
        matrix = transforms.GetLocalToWorldTransform(p)
        for face in collision_faces(p):
            faces.append([matrix.Transform(Gf.Vec3d(*v)) for v in face])
    require(faces, '机台下没有可读的碰撞几何：' + root)
    return faces


def to_map(faces, frame, low, high):
    """Project actual polygon slices in the vehicle height band, retaining gaps."""
    c, s = math.cos(frame.yaw), math.sin(frame.yaw)
    result = []
    for face in faces:
        points = [(c*x - s*y + frame.x, s*x + c*y + frame.y, z) for x, y, z in face]
        require(all(math.isfinite(v) for p in points for v in p), '碰撞面坐标无效')
        levels = sorted({low, high, *(z for _, _, z in points if low < z < high)})
        # Horizontal faces constrain the outline but offer no vertical docking face.
        if all(z == points[0][2] for _, _, z in points):
            if low <= points[0][2] <= high:
                result.extend([[(x, y)] for x, y, _ in points])
            continue
        # Between consecutive vertex heights the same edges intersect each slice.
        # Pair crossings in order so a concave mesh face can yield disjoint spans.
        edges = [(a, b) for a, b in zip(points, points[1:] + points[:1], strict=True) if a[2] != b[2]]
        for z0, z1 in pairwise(levels):
            mid = (z0 + z1) / 2
            spans = []
            for a, b in edges:
                if not min(a[2], b[2]) < mid < max(a[2], b[2]):
                    continue
                dx, dy = (b[0]-a[0]) / (b[2]-a[2]), (b[1]-a[1]) / (b[2]-a[2])
                spans.append([(a[0] + dx*(z-a[2]), a[1] + dy*(z-a[2])) for z in (mid, z0, z1)])
            if not spans:
                continue
            require(len(spans) % 2 == 0, '碰撞面切片无效')
            axis = max((0, 1), key=lambda i: max(p[0][i] for p in spans) - min(p[0][i] for p in spans))
            spans.sort(key=lambda p: p[0][axis])
            for left, right in zip(spans[::2], spans[1::2], strict=True):
                corners = left[1:] + right[1:]
                x, y = left[0]
                dx, dy = right[0][0] - x, right[0][1] - y
                length = math.hypot(dx, dy)
                if length > FACE_EPS and all(abs(dx*(v-y) - dy*(u-x)) <= FACE_EPS * length
                                             for u, v in corners):
                    result.append(corners)
                else:
                    # A sloped panel's silhouette alone is not a docking face.
                    result.extend([p] for p in corners)
    return result


def hull(points):
    """Convex hull of 2D points in counter-clockwise order (monotone chain, no repeats)."""
    pts = sorted(set((round(x, 9), round(y, 9)) for x, y in points))
    if len(pts) < 3:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def directions(shape):
    """Unit approach headings d (vehicle moves along +d into the face) for each hull edge."""
    result = []
    for i, p in enumerate(shape):
        q = shape[(i + 1) % len(shape)]
        dx, dy = q[0] - p[0], q[1] - p[1]
        length = math.hypot(dx, dy)
        if length < 1e-6:
            continue
        # Hull is CCW, so (dy, -dx) points outward; the vehicle drives opposite to it.
        d = (-dy / length, dx / length)
        if not any(abs(d[0] * o[0] + d[1] * o[1] - 1) < 1e-6 and abs(d[0] * o[1] - d[1] * o[0]) < 1e-6
                   for o in result):
            result.append(d)
    return result


def corridor(pose, d, model, grid, clearance, minimum, maximum):
    """Free straight approach length behind the dock pose, capped at maximum."""
    def clear(length):
        # The Minkowski sum of the footprint and the entire straight segment.
        half = length / 2
        center = Pose(pose.x - half * d[0], pose.y - half * d[1], pose.yaw)
        return grid.footprint_free(center, model, clearance, longitudinal=half)

    if clear(maximum):
        return maximum
    if not clear(minimum):
        return None
    while maximum - minimum > LENGTH_EPS:
        mid = (minimum + maximum) / 2
        if clear(mid):
            minimum = mid
        else:
            maximum = mid
    return minimum


def face_blocked(grid, envelope, half, d, gap):
    """True when the map has an occupied cell between the vehicle front and the station point."""
    hx, hy = half
    c, s = math.cos(envelope.yaw), math.sin(envelope.yaw)
    ex, ey = -s, c  # lateral unit vector in map coordinates
    reach = hx + max(gap - 0.025, 0.0)
    lo_x = envelope.x - abs(c) * reach - abs(ex) * hy
    lo_y = envelope.y - abs(s) * reach - abs(ey) * hy
    hi_x = envelope.x + abs(c) * reach + abs(ex) * hy
    hi_y = envelope.y + abs(s) * reach + abs(ey) * hy
    x0, y0 = grid.coordinates(lo_x, lo_y)
    x1, y1 = grid.coordinates(hi_x, hi_y)
    for y in range(y0, y1 + 1):
        for x in range(x0, x1 + 1):
            if grid.at(x, y) == 0:
                continue
            dx = grid.origin[0] + (x + 0.5) * grid.resolution - envelope.x
            dy = grid.origin[1] + (y + 0.5) * grid.resolution - envelope.y
            along = dx * c + dy * s
            across = dx * ex + dy * ey
            if 0 < along < reach and abs(across) <= hy:
                return True
    return False


def surface_present(grid, point, d):
    """True when a map cell just inside the machine at the station point is occupied."""
    x, y = point[0] + d[0] * SURFACE_DEPTH, point[1] + d[1] * SURFACE_DEPTH
    return grid.at(*grid.coordinates(x, y)) > 0


def station_ids(roots):
    ids, taken = [], set()
    for root in roots:
        parts = [part for part in root.split('/') if part]
        candidate = ''
        for k in range(1, len(parts) + 1):
            piece = '-'.join(parts[-k:])
            piece = re.sub(r'[^0-9A-Za-z_\u4e00-\u9fff-]+', '-', piece).strip('-')[:48]
            if piece and re.match(r'[0-9A-Za-z_\u4e00-\u9fff]', piece):
                candidate = piece
                if candidate not in taken:
                    break
        candidate = candidate or 'S'
        n = 2
        base = candidate
        while candidate in taken:
            suffix = '-' + str(n)
            candidate = base[:48 - len(suffix)] + suffix
            n += 1
        taken.add(candidate)
        ids.append(candidate)
    return ids


def dock_pose(ident, root, d, bottom, e, lat, gap, gap_m, hx, model):
    """Return (spec, dock, envelope, point) for one lateral position on a docking face."""
    point = (bottom * d[0] + lat * e[0], bottom * d[1] + lat * e[1])
    yaw = wrap(math.atan2(d[1], d[0]))
    spec = dict(id=ident, machine_root=root, side='front', gap_mm=gap,
                station_map=[round(point[0], 6), round(point[1], 6), yaw])
    dock = Pose(*target_center(model, spec))
    envelope = model.envelope_pose(model.base(dock))[0]
    expected = (point[0] - (hx + gap_m) * d[0], point[1] - (hx + gap_m) * d[1])
    if abs(envelope.x - expected[0]) > 1e-4 or abs(envelope.y - expected[1]) > 1e-4:
        raise ValueError('与包络口径不一致')
    return spec, dock, envelope, point


def supported_faces(shape, hull_points):
    """Use the hull for headings only. Merge touching, collinear real edges."""
    parts = [hull(part) for part in shape]
    for d in directions(hull_points):
        bottom = min(x*d[0] + y*d[1] for x, y in hull_points)
        intervals = []
        for part in parts:
            lateral = [-x*d[1] + y*d[0] for x, y in part
                       if abs(x*d[0] + y*d[1] - bottom) <= FACE_EPS]
            if len(lateral) >= 2 and max(lateral) - min(lateral) > FACE_EPS:
                intervals.append((min(lateral), max(lateral)))
        merged = []
        for lo, hi in sorted(intervals):
            if merged and lo <= merged[-1][1] + FACE_EPS:
                merged[-1] = (merged[-1][0], max(hi, merged[-1][1]))
            else:
                merged.append((lo, hi))
        for lo, hi in merged:
            yield d, bottom, lo, hi


def best_station(ident, root, shape, model, grid, clearance, gap, minimum, maximum, half):
    """Pick the most open verified docking face of one machine, or explain why none works."""
    hx, hy = half
    gap_m = gap / 1000.0
    hull_points = hull([p for rect in shape for p in rect])
    require(len(hull_points) >= 3, f'{root} 的碰撞几何在车辆高度范围内不足以形成停靠面')
    best, notes = None, []
    for d, bottom, lat_min, lat_max in supported_faces(shape, hull_points):
        e = (-d[1], d[0])
        mid = (lat_min + lat_max) / 2
        yaw = wrap(math.atan2(d[1], d[0]))
        label = f'方向 {math.degrees(yaw):.0f}°'
        chosen, reason = None, None
        steps = int((lat_max - lat_min) / (2 * SLIDE_STEP)) + 1
        for k in range(steps):
            for sign in ((0,) if k == 0 else (1, -1)):
                lat = mid + sign * k * SLIDE_STEP
                if not lat_min - 1e-9 <= lat <= lat_max + 1e-9:
                    continue
                try:
                    spec, dock, envelope, point = dock_pose(
                        ident, root, d, bottom, e, lat, gap, gap_m, hx, model)
                except ValueError as exc:
                    reason = f'{label} 被拒绝：{exc}'
                    k = steps
                    break
                if not grid.footprint_free(dock, model, clearance):
                    reason = f'{label} 停靠位被占用或贴边'
                    continue
                if not surface_present(grid, point, d):
                    reason = f'{label} 地图上该机台表面不在工位点'
                    continue
                if face_blocked(grid, envelope, (hx, hy), d, gap_m):
                    reason = f'{label} 前方净距内有其他障碍'
                    continue
                length = corridor(dock, d, model, grid, clearance, minimum, maximum)
                if length is None:
                    reason = f'{label} 后方直线通道不足 {minimum:g} m'
                    continue
                chosen = (spec, lat, length)
                break
            if chosen:
                break
        if chosen is None:
            if reason:
                notes.append(reason)
            continue
        spec, lat, length = chosen
        score = (length, lat_max - lat_min, -round(abs(lat - mid), 6))
        if best is None or score > best[0]:
            best = (score, spec, math.degrees(yaw), length, lat_max - lat_min)
    return best, notes


def stations(course, gap_mm=None, minimum=0.5, maximum=2.0):
    """Return (stops, report) for one production course; raises ValueError on bad input."""
    require(0 <= minimum <= maximum and math.isfinite(maximum), '需要有限的 0 <= minimum <= maximum')
    case = load_case(Path(course))
    settings = case.settings
    model, grid, frame = case.model, case.planning_grid, case.map_from_world
    clearance = float(settings['clearance_m']['static'])
    limit = float(settings.get('measurement_range_m', 3.0))
    if gap_mm is None:
        gap_mm = max(120.0, round(clearance * 1000) + 20.0)
    gap_mm = float(gap_mm)
    require(clearance < gap_mm / 1000 <= limit,
            f'gap_mm 须大于静态安全余量 {clearance * 1000:g} mm 且不超过测量范围 {limit * 1000:g} mm')
    roots = settings['coverage'].get('machine_roots', []) if isinstance(settings.get('coverage'), dict) else []
    require(roots, '场景没有已审核的 coverage.machine_roots')
    usd = case.assets['usd']
    stage = Usd.Stage.Open(str(usd))
    require(stage, '无法打开 USD 根文件：' + str(usd))
    require(UsdGeom.GetStageUpAxis(stage) == 'Z' and abs(UsdGeom.GetStageMetersPerUnit(stage) - 1) < 1e-8,
            '需要 Z-up、1 单位 = 1 米的 USD 场景')
    floor = float(settings.get('floor_z_m', 0.0))
    low = floor + model.bottom_z
    half = ((model.envelope[2] - model.envelope[0]) / 2, (model.envelope[3] - model.envelope[1]) / 2)
    stops, report = [], []
    for ident, root in zip(station_ids(roots), roots, strict=True):
        try:
            faces = scene_faces(stage, root)
            shape = to_map(faces, frame, low, low + model.envelope_height)
            require(shape, f'{root} 在车辆高度带内没有碰撞几何')
            best, notes = best_station(ident, root, shape, model, grid, clearance, gap_mm,
                                       minimum, maximum, half)
        except (ValueError, RuntimeError, Tf.ErrorException) as exc:
            best, notes = None, [str(exc)]
        if best is None:
            report.append(f'{root}: 未生成工位（{"; ".join(notes) or "没有可用方向"}）')
            continue
        _, spec, yaw, corridor_m, face_m = best
        stops.append(spec)
        report.append(f'{root}: {ident} 朝向 {yaw:.1f}° 工位 ({spec["station_map"][0]:.3f}, '
                      f'{spec["station_map"][1]:.3f}) 净距 {gap_mm:g} mm 面宽 {face_m * 1000:.0f} mm '
                      f'通道 {corridor_m:.2f} m')
    return stops, report


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('course', help='production course JSON (with coverage.machine_roots)')
    parser.add_argument('--gap-mm', type=float, help='envelope-to-machine gap in mm (default: static clearance + 20, at least 120)')
    parser.add_argument('--min-approach-m', type=float, default=0.5, help='shortest accepted straight approach behind the dock (default 0.5)')
    parser.add_argument('--max-approach-m', type=float, default=2.0, help='corridor length that counts as fully open (default 2.0)')
    parser.add_argument('--out', help='write the JSON stops to this file instead of stdout')
    args = parser.parse_args()
    if args.min_approach_m < 0 or args.max_approach_m < args.min_approach_m:
        parser.error('需要 0 <= min-approach-m <= max-approach-m')
    try:
        stops, report = stations(args.course, args.gap_mm, args.min_approach_m, args.max_approach_m)
    except (ValueError, OSError) as exc:
        print(f'错误：{exc}', file=sys.stderr)
        return 1
    for line in report:
        print(line, file=sys.stderr)
    if len(stops) > 24:
        print(f'注意：生成 {len(stops)} 个工位，Studio 每个项目最多保存 24 个，请先挑选。', file=sys.stderr)
    text = json.dumps(stops, ensure_ascii=False, indent=2) + '\n'
    if args.out:
        Path(args.out).write_text(text, encoding='utf-8')
    else:
        sys.stdout.write(text)
    return 0


if __name__ == '__main__':
    sys.exit(main())
