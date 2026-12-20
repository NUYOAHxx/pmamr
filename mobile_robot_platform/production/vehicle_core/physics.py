"""Physical parameters shared by navigation and the replay bench."""
from math import isfinite
from vehicle_core.course import require

DEFAULTS = dict(body_kg=80., wheel_kg=2., cargo_kg=0., static_mu=.8, dynamic_mu=.65,
                torque_nm=12., drive_damping=20.)


def physical(spec):
    return "physics" in spec or "joints" in spec.get("supplier_asset",{})


def bindings(model):
    mapping = {}
    for wheel in model.wheels:
        mapping[wheel.name] = dict(name="J_"+wheel.name,sign=wheel.motor_sign)
        if wheel.steer_rate:
            mapping[wheel.name+"_steer"] = dict(name="J_"+wheel.name+"Steer",sign=1)
    return mapping


COM = {"com_x_mm","com_y_mm","com_z_mm"}
INERTIA = {"ixx","iyy","izz","ixy","ixz","iyz"}


def principal(p):
    import numpy as np
    tensor = np.array([[p["ixx"],p["ixy"],p["ixz"]],
                       [p["ixy"],p["iyy"],p["iyz"]],
                       [p["ixz"],p["iyz"],p["izz"]]], dtype=float)
    values, axes = np.linalg.eigh(tensor)
    require(values[0] > 0 and values[2] <= values[0]+values[1]+1e-8,
            "惯量矩阵必须正定，且最大主惯量不得超过另两个主惯量之和")
    if np.linalg.det(axes)<0:
        axes[:,2] *= -1
    return values, axes


def parameters(model,settings):
    require(model.name!='carter','Carter needs a separate native asset calibration')
    required={'body_kg','wheel_kg','cargo_kg','static_mu','dynamic_mu','torque_nm','drive_damping'}
    require(isinstance(settings,dict),"物理参数需要键值配置")
    keys = set(settings)
    require(keys in (required,required|COM,required|COM|INERTIA)
            and all(type(v) in (int,float) and isfinite(v) for v in settings.values()),
            '请完整填写物理参数，惯量需同时提供质心及六个张量分量')
    require(all(settings[k]>0 for k in required-{'cargo_kg'}) and settings['cargo_kg']>=0,
            '车体质量、轮重、摩擦、扭矩和阻尼须为正数，载荷质量不能为负')
    require(settings['static_mu']>=settings['dynamic_mu'], '静摩擦系数不能小于动摩擦系数')
    require(bool(model.payload)==bool(settings['cargo_kg']), '载荷几何与载荷质量不匹配，请核对车辆结构')
    if COM <= keys:
        require(abs(settings['com_x_mm'])<=500*model.length and abs(settings['com_y_mm'])<=500*model.width
                and 0<=settings['com_z_mm']<=1000*model.height, '车体质心超出车身范围')
    if INERTIA <= keys:
        principal(settings)
    return settings
