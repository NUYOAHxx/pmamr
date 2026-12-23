"""Vehicle sizing and docking geometry shared by the Kit preview and comparison runs."""
from copy import deepcopy
from math import cos, degrees, hypot, pi, radians, sin, tan

from vehicle_core.course import finite, require, vector
from vehicle_core.model import Pose, load_model, wrap

SIDES = {'front': (1, 0), 'rear': (-1, 0), 'left': (0, 1), 'right': (0, -1)}


def sized_vehicle(selection, dimensions_mm, linked=True):
    """Scale axle locations, not tire diameters, limits or physical joint dimensions."""
    original = load_model({k:v for k,v in selection.items() if k != 'load'})
    require(original.name != 'carter', 'Carter uses fixed official dimensions')
    length, width, height = [v / 1000 for v in vector(dimensions_mm, 3, 'dimensions_mm')]
    require(min(length, width, height) > 0 and type(linked) is bool, 'invalid vehicle size or linkage')
    result = deepcopy(selection)
    overrides = result.setdefault('overrides', {})
    overrides.update(length=length, width=width, height=height)
    if linked:
        sx, sy = length/original.length, width/original.width
        overrides.update(center_x=original.center_x*sx, center_y=original.center_y*sy,
                         scan_height=original.scan_height*height/original.height)
        wheel_settings = overrides.setdefault('wheels', {})
        for wheel in original.wheels:
            wheel_settings.setdefault(wheel.name, {}).update(x=wheel.x*sx, y=wheel.y*sy)
    model = load_model(result)
    for wheel in model.wheels:
        require(abs(wheel.x-model.center_x) <= length/2 and abs(wheel.y-model.center_y) <= width/2,
                'wheel mounting point outside body')
    return result


def dimensions(model):
    a,b,c,d = model.envelope
    return dict(body_length_mm=model.length*1000, body_width_mm=model.width*1000,
                height_mm=model.height*1000, envelope_height_mm=model.envelope_height*1000,
                envelope_length_mm=(c-a)*1000,
                envelope_width_mm=(d-b)*1000, spin_diameter_mm=2000*max(hypot(*p) for p in model.footprint))


def resolve_station(model, target):
    """Convert a V opening into the first contact of a forward envelope sweep."""
    if 'apex_map' not in target:
        return target
    require(set(target)=={'id','machine_root','apex_map','opening_deg','front_to_apex_mm'},
            'invalid wedge station')
    apex = Pose(*vector(target['apex_map'],3,'apex_map'))
    angle = finite(target['opening_deg'],'opening_deg')
    depth = finite(target['front_to_apex_mm'],'front_to_apex_mm')
    require(0 < angle < 180 and depth > 0 and abs(apex.yaw)<=pi,'invalid wedge dimensions')
    _,_,half_width = model.envelope_pose(Pose(0,0,0))
    reach = half_width/tan(radians(angle/2))
    contact = apex.compose(Pose(-reach,0,0))
    return dict(id=target['id'],machine_root=target['machine_root'],side='front',
                station_map=[contact.x,contact.y,apex.yaw],gap_mm=depth-1000*reach)


def validate_interface(rule):
    keys = {'offset_x_mm', 'offset_y_mm', 'normal_mm', 'tangent_mm', 'yaw_deg', 'gap_error_mm', 'source'}
    require(isinstance(rule, dict) and set(rule) == keys, '工位接口验收字段不完整')
    require(isinstance(rule['source'], str) and 0 < len(rule['source'].strip()) <= 160, '请填写工艺要求出处和版本')
    for key in keys - {'source'}:
        value = finite(rule[key], key)
        if key.startswith('offset_'):
            require(abs(value) <= 100000, '接口偏移超出范围')
        else:
            require(0 < value <= (180 if key == 'yaw_deg' else 100000), '工位公差必须为正且不超出范围')


def interface_check(target, goal, centers):
    """Worst planar interface errors over the same frozen stationary window as the baseline."""
    rule = target.get('interface')
    if rule is None:
        return {'status': 'unconfigured'}
    validate_interface(rule)
    nx, ny = SIDES[target['side']]
    x, y = rule['offset_x_mm'], rule['offset_y_mm']
    gx, gy, yaw = goal
    c, s = cos(yaw), sin(yaw)
    worst = dict(normal_mm=0., tangent_mm=0., yaw_deg=0.)
    require(bool(centers), 'missing interface pose evidence')
    for px, py, heading in centers:
        angle = wrap(heading - yaw)
        dx = 1000 * (c*(px-gx) + s*(py-gy)) + (cos(angle)-1)*x - sin(angle)*y
        dy = 1000 * (-s*(px-gx) + c*(py-gy)) + sin(angle)*x + (cos(angle)-1)*y
        for key, value in [('normal_mm', nx*dx + ny*dy), ('tangent_mm', nx*dy - ny*dx),
                           ('yaw_deg', degrees(angle))]:
            worst[key] = max(worst[key], abs(value))
    failed = [key for key, value in worst.items() if value > rule[key] + 1e-9]
    return dict(status='failed' if failed else 'passed', limits=rule, worst=worst, exceeded=failed)


def target_center(model, target):
    target = resolve_station(model,target)
    if 'goal_center_map' in target:
        require(set(target) == {'id', 'goal_center_map'}, 'use either a station or a center goal')
        return vector(target['goal_center_map'], 3, 'goal_center_map')
    require(target.get('turn_direction','auto') in ('auto','left','right'),'expected auto/left/right turn_direction')
    if 'interface' in target:
        validate_interface(target['interface'])
    require(set(target)-{'turn_direction','interface'} == {'id', 'station_map', 'side', 'gap_mm', 'machine_root'},
            'station requires id, station_map, side, gap_mm, machine_root')
    x,y,yaw = vector(target['station_map'], 3, 'station_map')
    side = target['side']
    gap = finite(target['gap_mm'], 'gap_mm')/1000.
    require(gap >= 0 and side in SIDES and abs(yaw) <= pi, 'invalid station side, gap or yaw')
    nx, ny = SIDES[side]
    # Anchor the midpoint of the entire chosen envelope face, including off-centre wheels.
    offset, hx, hy = model.envelope_pose(Pose(0., 0., 0.))
    base = Pose(x, y, yaw).compose(Pose(-offset.x-nx*(hx+gap), -offset.y-ny*(hy+gap), 0.))
    center = model.center(base)
    return [center.x, center.y, wrap(center.yaw)]


def docking_check(target, arrival):
    face = arrival['faces'][target['side']]
    matched = face['machines'] == [target['machine_root']] and face['machine_gap_mm'] is not None
    error = face['machine_gap_mm'] - target['gap_mm'] if matched else None
    limit = min(3., target.get('interface', {}).get('gap_error_mm', 3.))
    return dict(gap_limit_mm=limit, machine=target['machine_root'], requested_gap_mm=target['gap_mm'],
                gap_error_mm=error, matched=matched, within_tolerance=matched and abs(error) <= limit)


def camera_views(model):
    """Eye, aim and up in vehicle coordinates. No edits to the source camera."""
    x0,y0,x1,y1 = model.envelope
    span = max(x1-x0,y1-y0,model.envelope_height,.3)
    x,y = (x0+x1)/2,(y0+y1)/2
    z = model.bottom_z+model.envelope_height
    return [('Follow',(x-2.4*span,y,z+1.3*span),(x+.5*span,y,z*.45),(0.,0.,1.)),
            ('Top',(x,y,z+3*span),(x,y,0.),(1.,0.,0.))]
