"""Contract shared by Studio, Kit, ROS and independent replay."""
from math import isfinite


def validate_mapping(mapping, model):
    expected = {w.name for w in model.wheels}
    expected.update(w.name + "_steer" for w in model.wheels if w.steer_rate)
    if not isinstance(mapping, dict) or set(mapping) != expected:
        raise ValueError("请按当前底盘填写关节映射 · " + "、".join(sorted(expected)))
    names = set()
    for key, row in mapping.items():
        if not isinstance(row, dict) or set(row) != {"name", "sign"}:
            raise ValueError("关节映射格式错误 · " + key)
        name = row["name"]
        if not isinstance(name, str) or not name.isidentifier() or len(name)>128 or name in names:
            raise ValueError("关节名称为空、重复或无效 · " + key)
        if type(row["sign"]) is not int or row["sign"] not in (-1,1):
            raise ValueError("关节方向必须为 +1 或 -1")
        names.add(name)
    if model.payload:
        raise ValueError("原车关节模式请在厂商模型中装载货物，并关闭参数化载荷")


def stationary(sample):
    if 'physical' not in sample:
        return all(abs(v)<=1e-7 for k in ('measured_vxyw','steer_rad_s','wheel_rad_s') for v in sample[k])
    return (max(map(abs,sample['measured_vxyw'])) <= .001 and
            max(map(abs,sample['wheel_rad_s'])) <= .02 and max(map(abs,sample['steer_rad_s'])) <= .005)


def validate_feedback(sample, model):
    data = sample['physical']
    if not isinstance(data,dict):
        raise ValueError("缺少原车反馈")
    for key,n in [('body_xyz',3),('body_xyzw',4),('target_rates',len(model.wheels)),
                  ('target_angles',len(model.wheels)),('target_steer_rates',len(model.wheels))]:
        v = data.get(key)
        if not isinstance(v,list) or len(v)!=n or not all(type(x) in (int,float) and isfinite(x) for x in v):
            raise ValueError("原车反馈无效 · "+key)
    if abs(sum(x*x for x in data['body_xyzw'])-1) > 1e-5:
        raise ValueError("原车姿态无效")
    for i,w in enumerate(model.wheels):
        if (abs(sample['wheel_rad_s'][i])>w.max_rad_s+.02 or
                not w.steer_min-.005<=sample['steer_rad'][i]<=w.steer_max+.005 or
                abs(sample['steer_rad_s'][i])>w.steer_rate+.005):
            raise ValueError("物理关节实测值超限 · "+w.name)


def multiply(a,b):
    x,y,z,w = a
    i,j,k,r = b
    return (w*i+x*r+y*k-z*j, w*j+y*r+z*i-x*k, w*k+z*r+x*j-y*i, w*r-x*i-y*j-z*k)


def inverse(q):
    x,y,z,w = q
    return (-x,-y,-z,w)


def project(data, reference):
    """Rigid link to calibrated drive base. Preserve actual suspension/tilt in raw feedback."""
    from math import atan2, sin, cos
    from vehicle_core.model import wrap
    if not all(isfinite(v) for row in (reference['body_xyz'],reference['body_xyzw'],reference['base'],
                                       data['body_xyz'],data['body_xyzw']) for v in row):
        raise ValueError("物理反馈包含非有限数值")
    delta = multiply(data["body_xyzw"],inverse(reference["body_xyzw"]))
    if max(abs(x) for x in delta[:2]) > .025:
        raise ValueError("车体倾斜超出平面导航范围")
    origin = reference["body_xyz"]
    x,y,yaw = reference["base"]
    xyz = data["body_xyz"]
    if abs(xyz[2]-origin[2]) > .03:
        raise ValueError("车辆底盘高度异常")
    offset = multiply(multiply(delta,(x-origin[0],y-origin[1],0.,0.)),inverse(delta))
    heading = wrap(yaw+2*atan2(delta[2],delta[3]))
    return dict(xyz=[xyz[0]+offset[0],xyz[1]+offset[1],reference['floor']],
                xyzw=[0.,0.,sin(heading/2),cos(heading/2)])
