"""Chassis parameter catalogue and linked geometry. No web runtime required."""
from math import copysign, degrees, radians
from vehicle_core import design
from vehicle_core.course import require
from vehicle_core.model import MODELS, load_model
from vehicle_core.workbench import sized_vehicle


def controls(name):
    """One source for UI defaults, units, supported fields and validation."""
    v = MODELS[name]
    wheel = v.wheels[0]
    specs = {}

    def add(key, group, label, value, low=0, high=1, step=1, linked=None):
        specs[key] = {
            "group": group,
            "label": label,
            "value": value,
            "low": low,
            "high": high,
            "step": step,
            "linked": linked,
        }

    add("track", "drive", "驱动轮距 mm", v.track * 1000, 10, 5000, 5, 1)
    if name == "differential":
        add("axle", "drive", "驱动轴前移 mm", -v.center_x * 1000, -2500, 2500, 5, 0)
    else:
        add("wheelbase", "drive", "驱动轴距 mm", 2000 * wheel.x, 10, 5000, 5, 0)
    add("diameter", "drive", "驱动轮径 mm", 2000 * wheel.radius, 50, 600, 5)
    add("width", "drive", "轮宽 mm", 1000 * wheel.width, 15, 250)
    add("hub_bolts", "drive", "轮毂螺栓数", v.design.hub_bolts, 3, 10)
    add("max_rad_s", "drive", "轮速上限 rad/s", wheel.max_rad_s, 1, 100, 0.5)
    if name in ("mecanum", "orthogonal_omni"):
        add("roller_count", "drive", "每排滚子数", v.design.roller_count, 8, 14)
        if name == "mecanum":
            add("roller_angle", "drive", "滚子角 °", degrees(wheel.roller_angle), 15, 75)
        else:
            add("yaw_offset", "drive", "轮轴整体偏转 °", 0.0, -30, 30)
    if name == "dual_steer":
        add("steer_limit", "drive", "舵角范围 ±°", degrees(wheel.steer_max), 1, 180)
        add("steer_rate", "drive", "舵速 °/s", degrees(wheel.steer_rate), 1, 720)
        add("joint_radius", "drive", "舵座半径 mm", wheel.joint_radius * 1000, 5, 250)
    if name in ("differential", "dual_steer"):
        add("caster_diameter_mm", "caster", "脚轮直径 mm", v.design.caster_diameter_mm, 80, 180)
        add("caster_width_mm", "caster", "脚轮宽度 mm", v.design.caster_width_mm, 24, 50)
        add("caster_trail_mm", "caster", "拖距 mm", v.design.caster_trail_mm, 18, 50)
        if name == "differential":
            add("caster_wheelbase_mm", "caster", "脚轮轴距 mm", v.design.caster_wheelbase_mm, 0, 5000)
            add("caster_track_mm", "caster", "脚轮轮距 mm", v.design.caster_track_mm, 0, 5000)
    d = v.design
    add("corner_mm", "body", "外壳圆角 R mm", d.corner_mm, 5, 100)
    add("wall_mm", "body", "壳壁厚 mm", d.wall_mm, 0.8, 4, 0.1)
    add("vent_count", "body", "单侧通风槽数", d.vent_count, 1, 12)
    add("battery_percent", "body", "电池舱占车长 %", 100 * d.battery_fraction, 20, 40, 1)
    add("emergency_mm", "body", "急停钮直径 mm", d.emergency_mm, 15, 70)
    add("light_segments", "body", "灯带段数", d.light_segments, 1, 12)
    add("scan_height", "body", "扫描平面高 mm", v.scan_height * 1000, 1, 4999, 1, 2)
    add("optical_windows", "body", "前脸装饰光学窗（不采集）", d.optical_windows)
    add('integrated_sensors','sensors','内嵌传感器 · 顶板下光学层',False)
    add('mounted_navigation','sensors','使用实装扫描器导航 · 需前后低位双雷达',False)
    add('low_front','sensors','前左低位扫描器 · 270°',False)
    add('low_rear','sensors','后右低位扫描器 · 270°',False)
    add('front_lift_mm','sensors','前左扫描器垫高 mm',0,0,100,1)
    add('rear_lift_mm','sensors','后右扫描器垫高 mm',0,0,100,1)
    add('rear_camera','sensors','后视相机',False)
    add('side_cameras','sensors','左右侧视相机',False)
    add('roof_lidar','sensors','安装顶部 360° 激光雷达',False)
    add('front_camera','sensors','安装前视 RGB 相机',False)
    add('mast_x_mm','sensors','底座前向偏移 mm',d.mast_x_mm,-2500,2500,5,0)
    add('mast_y_mm','sensors','底座左向偏移 mm',d.mast_y_mm,-2500,2500,5)
    add('mast_height_mm','sensors','支架基准高度 mm',d.mast_height_mm,130,1000,5)
    add('camera_fov_deg','sensors','相机水平视场 °',d.camera_fov_deg,30,120,1)
    add('camera_pitch_deg','sensors','镜头向下俯角 °',d.camera_pitch_deg,0,35,1)
    add('record_rgb','sensors','Kit 试验记录原生 RGB',False)
    add('record_depth','sensors','同步记录前视深度 · RGB-D',False)
    add('scan_record','sensors','记录安装点测距 · 独立试验通道',False)
    add('scan_bias_mm','sensors','测距偏差 mm',0,-500,500,1)
    add('scan_noise_mm','sensors','测距噪声标准差 mm',0,0,500,1)
    add('scan_delay_ms','sensors','模拟到达延迟 ms',0,0,2000,10)
    add('scan_loss_pct','sensors','整帧丢失率 %',0,0,100,1)
    add("hole_mm", "deck", "安装孔径 mm", d.hole_mm, 3, 20, 0.5)
    add("grip_count", "deck", "防滑条数", d.grip_count, 3, 9)
    add("loaded", "load", "安装载荷", False)
    add("load_speed_pct", "load", "带载速度上限（空载的 %）", 100, 1, 100, 1)
    add("load_accel_pct", "load", "带载加速度上限（空载的 %）", 100, 1, 100, 1)
    for key, label, value in [("length", "货长", 500), ("width", "货宽", 350), ("height", "货高", 240)]:
        add("load_" + key, "load", label + " mm", value, 1, 5000, 10)
    add("load_x", "load", "前向偏移 mm", 0, -2500, 2500, 5)
    add("load_y", "load", "左向偏移 mm", 0, -2500, 2500, 5)
    return {"size": [1000 * x for x in (v.length, v.width, v.height)], "controls": specs}


def selection(name, size, speed, overrides=None, *, motion=None):
    """Only edited fields override the core's linked geometry. Never accept raw overrides."""
    motion = motion or {}
    require(motion.keys() <= {'reverse', 'lateral', 'yaw_rate', 'linear_accel', 'angular_accel', 'fine_speed'},
            '存在不支持的运动约束')
    if overrides is None:
        return sized_vehicle({"model": name, "overrides": {"forward": speed, **motion}}, list(size))
    catalog = controls(name)
    specs = catalog["controls"]
    values = dict(overrides)
    require(values.keys() <= specs.keys(), "存在不属于该底盘的结构参数，请恢复默认结构")
    # Resolve auto positions before validating. An undersized chassis can fit smaller
    # custom casters even when the original full-size hardware would not fit it.
    for key, spec in specs.items():
        axis = spec["linked"]
        if axis is not None:
            values.setdefault(key, spec["value"] * size[axis] / catalog["size"][axis])
    body = {
        "length": size[0] / 1000,
        "width": size[1] / 1000,
        "height": size[2] / 1000,
        "forward": speed,
        **motion,
        "wheels": {},
    }
    result = {"model": name, "overrides": body}
    hardware = {}
    for key, value in values.items():
        option = specs[key]
        label = option["label"]
        if isinstance(option["value"], bool):
            require(type(value) is bool, label + " 必须为开关")
        else:
            low, high = option["low"], option["high"]
            require(type(value) is not bool and low <= value <= high, f"{label}：请输入 {low}–{high}")
            if key.endswith("_count") or key in ("hub_bolts", "light_segments"):
                require(value == int(value), label + " 必须为整数")
                value = int(value)
        if hasattr(MODELS[name].design, key):
            hardware[key] = value
    if "battery_percent" in values:
        hardware["battery_fraction"] = values["battery_percent"] / 100
    if not (hardware.get('front_camera') or hardware.get('roof_lidar') or hardware.get('record_rgb')):
        from vehicle_core.sensor_mount import MOUNT_KEYS
        for key in MOUNT_KEYS:
            hardware.pop(key,None)
    if hardware:
        result["design"] = hardware
    if "axle" in values:
        body["center_x"] = -values["axle"] / 1000
    if "scan_height" in values:
        body["scan_height"] = values["scan_height"] / 1000
    for wheel in MODELS[name].wheels:
        row = body["wheels"][wheel.name] = {}
        if "wheelbase" in values:
            row["x"] = copysign(values["wheelbase"] / 2000, wheel.x)
        if "track" in values:
            row["y"] = copysign(values["track"] / 2000, wheel.y)
        for field, key, divisor in [
            ("radius", "diameter", 2000),
            ("width", "width", 1000),
            ("joint_radius", "joint_radius", 1000),
            ("max_rad_s", "max_rad_s", 1),
        ]:
            if key in values:
                row[field] = values[key] / divisor
        if "yaw_offset" in values:
            row["yaw"] = wheel.yaw + radians(values["yaw_offset"])
        for field in ("roller_angle", "steer_rate"):
            if field in values:
                row[field] = radians(values[field])
        if "steer_limit" in values:
            angle = radians(values["steer_limit"])
            row.update(steer_min=-angle, steer_max=angle)
    if values.get("loaded"):

        def load(key):
            return values.get("load_" + key, specs["load_" + key]["value"])

        result["load"] = {
            "size_mm": [load(k) for k in ("length", "width", "height")],
            "offset_mm": [load("x"), load("y")],
        }
        # Explicit operational derating only. Mass and inertia are not inferred
        # from the load's dimensions in the planar kinematic simulator.
        limits = {}
        base = MODELS[name]
        for percent, fields in ((load("speed_pct"), ("forward", "reverse", "lateral", "yaw_rate", "fine_speed")),
                                (load("accel_pct"), ("linear_accel", "angular_accel"))):
            if percent < 100:
                for key in fields:
                    value = body.get(key, getattr(base, key))
                    if value > 0:
                        limits[key] = value * (percent / 100)
        if limits:
            result["load"]["limits"] = limits
    result = sized_vehicle(result, list(size), linked=False)
    # Reject edits that would otherwise pass navigation checks but fail mechanical export.
    design.parts_for(load_model(result))
    return result
