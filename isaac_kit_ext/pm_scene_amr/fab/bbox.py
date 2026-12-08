# -*- coding: utf-8 -*-
"""车体包络盒几何实测：遍历 Carter 全部网格逐点算 chassis_link 帧联合包围盒，
落盘 AMR_BBOX_JSON（publish_swept_area.py 读）。
"""

import json
from pathlib import Path
import numpy as np
from pxr import Gf, Usd, UsdGeom

from .config import AMR_BBOX_JSON, CARTER_PRIM, CARTER_USD, _log

# 合理性口径（单位 m，换车时一处看全）
SANE_RADIUS_M = 0.75      # 车体任意部分离 chassis 原点参考上限（超限告警）
GPRIM_SPAN_M = 2.5        # 非 Mesh gprim 角点盒单轴跨度上限（超出丢弃）
GPRIM_ABS_M = 3.0         # 非 Mesh gprim 角点盒绝对坐标上限
SIZE_MIN_M, SIZE_MAX_M = 0.01, 5.0  # 最终联合包围盒尺寸门


def _transform_points(matrix, points):
    """(N, 3) 点云经 4x4 矩阵批变换（行向量约定 p * M，逐标量抽取规避 Gf 数组转换段错误）。"""
    n_pts = len(points)
    if n_pts == 0:
        return np.empty((0, 3), dtype=np.float64)

    mat = np.array(
        [[matrix.GetRow(i)[j] for j in range(4)] for i in range(4)],
        dtype=np.float64,
    )
    pts_homo = np.empty((n_pts, 4), dtype=np.float64)
    pts_homo[:, 3] = 1.0

    for k in range(n_pts):
        pt = points[k]
        pts_homo[k, 0] = pt[0]
        pts_homo[k, 1] = pt[1]
        pts_homo[k, 2] = pt[2]

    return (pts_homo @ mat)[:, :3]


def _is_invisible(prim, time_code):
    try:
        return UsdGeom.Imageable(prim).ComputeVisibility(time_code) == UsdGeom.Tokens.invisible
    except Exception:
        return False


def _iter_body_points(stage, root_path, body_path):
    """遍历 root 子树，yield (来源标签, chassis 帧点云 (N, 3))。"""
    time_code = Usd.TimeCode.EarliestTime()
    xf = UsdGeom.XformCache(time_code)

    root = stage.GetPrimAtPath(root_path)
    body = stage.GetPrimAtPath(body_path)
    if not (root and root.IsDefined() and body and body.IsDefined()):
        return

    w2b = xf.GetLocalToWorldTransform(body).GetInverse()

    def m2b(prim):
        return xf.GetLocalToWorldTransform(prim) * w2b

    bbox_cache = UsdGeom.BBoxCache(
        time_code,
        includedPurposes=[UsdGeom.Tokens.default_],
    )

    root_path_obj = root.GetPath()
    for p in stage.Traverse():
        if not p.GetPath().HasPrefix(root_path_obj):
            continue
        if not (p.IsInstance() or p.IsA(UsdGeom.Gprim)):
            continue
        if _is_invisible(p, time_code):
            continue

        if p.IsA(UsdGeom.Mesh):
            pts = p.GetAttribute("points").Get()
            if not pts:
                continue
            if len(pts) > 100000:
                _log(f"[bbox] 处理大网格 {p.GetPath()} ({len(pts)} 点)...")
            yield str(p.GetPath()), _transform_points(m2b(p), pts)

        elif p.IsInstance():
            proto = p.GetPrototype()
            if proto is None:
                continue
            inst_m = xf.GetLocalToWorldTransform(p)
            for mp in Usd.PrimRange(proto, Usd.PrimIsDefined):
                if not mp.IsA(UsdGeom.Mesh):
                    continue
                if _is_invisible(mp, time_code):
                    continue
                mpts = mp.GetAttribute("points").Get()
                if not mpts:
                    continue
                if len(mpts) > 100000:
                    _log(f"[bbox] 处理大原型网格 {p.GetPath()}[{mp.GetPath()}] ({len(mpts)} 点)...")
                mat = xf.GetLocalToWorldTransform(mp) * inst_m * w2b
                yield f"{p.GetPath()}[{mp.GetPath()}]", _transform_points(mat, mpts)

        else:
            try:
                bound = bbox_cache.ComputeLocalBound(p)
            except Exception:
                continue
            box = bound.GetBox()
            if box.IsEmpty():
                continue

            mat = m2b(p)
            p_min, p_max = box.GetMin(), box.GetMax()
            corners = []
            for x in (p_min[0], p_max[0]):
                for y in (p_min[1], p_max[1]):
                    for z in (p_min[2], p_max[2]):
                        w = mat.Transform(Gf.Vec3d(x, y, z))
                        corners.append((w[0], w[1], w[2]))

            corners_arr = np.asarray(corners, dtype=np.float64)
            if (
                (corners_arr.max(axis=0) - corners_arr.min(axis=0)).max() > GPRIM_SPAN_M
                or np.abs(corners_arr).max() > GPRIM_ABS_M
            ):
                _log(f"[bbox] 跳过坏值 prim {p.GetPath()}")
                continue
            yield str(p.GetPath()), corners_arr


def measure_robot_bbox(stage):
    """在 chassis_link 帧下实测联合包围盒，返回 (size[3], center[3])，失败返回 (None, None)。"""
    try:
        _log("[bbox] 开始几何实测（逐点精确）...")
        lo = np.full(3, np.inf, dtype=np.float64)
        hi = np.full(3, -np.inf, dtype=np.float64)
        src_lo = [None] * 3
        src_hi = [None] * 3
        n = 0

        for src, pts in _iter_body_points(stage, CARTER_PRIM, f"{CARTER_PRIM}/chassis_link"):
            if pts is None or len(pts) == 0:
                continue
            pmin = pts.min(axis=0)
            pmax = pts.max(axis=0)

            if max(np.abs(pmin).max(), np.abs(pmax).max()) > SANE_RADIUS_M:
                _log(
                    f"[bbox] ⚠️ 超范围来源 {src}: "
                    f"min={np.round(pmin, 3).tolist()} max={np.round(pmax, 3).tolist()}"
                )

            for k in range(3):
                if pmin[k] < lo[k]:
                    lo[k], src_lo[k] = float(pmin[k]), src
                if pmax[k] > hi[k]:
                    hi[k], src_hi[k] = float(pmax[k]), src
            n += 1

        if n == 0:
            return None, None

        for k in range(3):
            _log(f"[bbox] 轴{k}: lo={lo[k]:+.4f} ({src_lo[k]}) hi={hi[k]:+.4f} ({src_hi[k]})")

        size = [float(hi[k] - lo[k]) for k in range(3)]
        center = [float((lo[k] + hi[k]) / 2.0) for k in range(3)]

        if min(size) <= SIZE_MIN_M or max(size) > SIZE_MAX_M:
            _log(f"包络盒实测异常 size={size}，放弃")
            return None, None

        _log(f"[bbox] 实测 {n} 个几何 prim 完成")
        return size, center
    except Exception as e:
        _log(f"包络盒实测异常: {e}")
        return None, None


def write_amr_bbox_json(amr_bbox):
    """实测结果落盘 AMR_BBOX_JSON，供压测/分析脚本读取。"""
    try:
        out_path = Path(AMR_BBOX_JSON)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        payload = {"robot_usd": CARTER_USD, **(amr_bbox or {})}
        with open(out_path, "w", encoding="utf-8") as f:
            json.dump(payload, f, indent=2, ensure_ascii=False)
        _log(f"AMR 包围盒已写入 {out_path}")
    except Exception as e:
        _log(f"bbox json 写入失败: {e}")
