"""Adapt the four validated stage 2 fixtures to the studio's SI schema."""
from dataclasses import replace
from functools import lru_cache
from math import atan, cos, sin, isfinite
from .layout import resolve, supports, check_layout

from core.config import load_manifest
from core.kinematics import Kinematics
from core.models import Envelope
from sim import check_geometry

DRIVES = ("diff", "mecanum", "omni4", "dual_steer")


@lru_cache(maxsize=4)
def _fixture(drive):
    if drive not in DRIVES:
        raise ValueError("未知底盘类型")
    suffix = "" if drive == "diff" else "_" + drive
    return load_manifest(f"config/fixture{suffix}.json")


def presets():
    data = {}
    for drive in DRIVES:
        cfg = _fixture(drive)
        v, lim = cfg.vehicle, cfg.limits
        e, w = v.envelope, v.wheels[0]
        data[drive] = dict(
            drive=drive, length=e.length_m, width=e.width_m, height=e.height_m,
            wheel_radius=w.radius_m, wheel_width=w.width_m,
            track=v.track_m, wheelbase=v.wheelbase_m,
            wheels=[dict(x=i.xyz_m[0], y=i.xyz_m[1], angle=i.yaw_rad) for i in v.wheels],
            max_vx=lim.forward_mps, max_vy=0 if drive == "diff" else lim.lateral_mps,
            max_wz=lim.yaw_radps, max_wheel_speed=w.drive_max_radps)
    return data


def number(value, key, low=-10000, high=10000):
    if type(value) not in (int, float) or not low <= value <= high or not isfinite(value):
        raise ValueError(f"{key} 应在 {low} 至 {high} 之间（SI）")
    return value


def effective(params):
    p = params
    if not isinstance(p, dict) or p.get("drive") not in DRIVES:
        raise ValueError("请选择有效底盘")
    if 'manualBackup' in p:
        p = dict(p)
        backup = p.pop('manualBackup')
        if (not isinstance(backup,dict) or 'manualBackup' in backup or
                backup.get('drive')!=p['drive'] or backup.get('mode')!='custom'):
            raise ValueError('人工备份与车型不匹配')
        effective(backup)
    drive = p["drive"]
    default = presets()[drive]
    if set(p) - {"max_wheel_speed","mode","casters","flatDeck"} != set(default) - {"max_wheel_speed"}:
        raise ValueError("车辆配置字段缺失或未知")
    cfg = _fixture(drive)
    v, limits = cfg.vehicle, cfg.limits
    for key in ("length", "width", "height", "wheel_radius", "wheel_width", "track", "wheelbase"):
        if default[key] is None:
            if p[key] is not None:
                raise ValueError(f"{key} 不适用于该底盘")
        else:
            number(p[key], key, .0001, 100)
    p = resolve(p, default)
    number(p["max_vx"], "纵向限速", .001, 100)
    number(p["max_vy"], "横向限速", 0 if drive == "diff" else .001, 0 if drive == "diff" else 100)
    number(p["max_wz"], "偏航限速", .001, 100)
    cap = number(p.get("max_wheel_speed", default["max_wheel_speed"]), "轮速", .001, 10000)
    if not isinstance(p["wheels"], list) or len(p["wheels"]) != len(v.wheels):
        raise ValueError("轮数与底盘不符")
    wheels = []
    r, b = p["wheel_radius"], p["wheel_width"] / 2
    for w, pos in zip(v.wheels, p["wheels"]):
        if not isinstance(pos, dict) or set(pos) != {"x", "y", "angle"}:
            raise ValueError("轮位字段错误")
        x, y, angle = (number(pos[k], k) for k in ("x", "y", "angle"))
        if (drive == "diff" or "mode" not in p) and abs(angle - w.yaw_rad) > 1e-9:
            raise ValueError("滚动方向与底盘不符，旧布局可能不兼容")
        if drive != "dual_steer":
            for a, orig, spacing in zip((x, y), w.xyz_m, ("wheelbase", "track")):
                expected = orig * p[spacing] / default[spacing] if orig else 0
                if abs(a - expected) > 1e-9:
                    raise ValueError("轮位与轮距或轴距不一致")
        roller = atan((r/.08)/(b/.025)) if drive=="mecanum" else None
        wheels.append(replace(w, yaw_rad=angle, axis=(-sin(angle),cos(angle),0),
                              roller_angle_rad=roller, xyz_m=(x, y, r - p["height"]/2),
                              diameter_m=2*r, width_m=2*b, drive_max_radps=cap))
    casters = p.get('casters', supports(drive,p['length'],p['width'],True))
    check_layout(p,default,casters)
    flat = (any(p[k]!=default[k] for k in ('length','width','wheel_radius','wheel_width','wheels'))
            or casters!=supports(drive,.81,.51))
    if "mode" in p:
        p = dict(p,flatDeck=flat)
    vehicle = replace(v, caster_xy_m=tuple((c['x'],c['y']) for c in casters), flat_deck=flat,
                      envelope=Envelope(p["length"], p["width"], p["height"]),
                      wheels=tuple(wheels), track_m=p["track"], wheelbase_m=p["wheelbase"])
    limits = replace(limits, forward_mps=p["max_vx"], reverse_mps=min(limits.reverse_mps, p["max_vx"]),
                     lateral_mps=p["max_vy"] or limits.lateral_mps, yaw_radps=p["max_wz"])
    try:
        check_geometry(vehicle)
        Kinematics(vehicle, limits)
    except ValueError as exc:
        raise ValueError(f"请检查包络和运动学，正交轮须为两组垂直方向且解算满秩（{exc}）") from exc
    return {**default,**p}, vehicle, limits


def models(params):
    return effective(params)[1:]


def new_presets():
    return {key: effective(dict(p, mode='auto'))[0] for key,p in presets().items()}


def migrate(data):
    """Old workbench files kept drive locations and scaled swivel centres."""
    checked, _, _ = effective(data)
    if 'mode' not in checked:
        checked = effective(dict(checked,mode='fixed',casters=supports(
            checked['drive'],checked['length'],checked['width'],True)))[0]
    return checked
