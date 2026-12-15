"""Vehicle sizing and docking geometry shared by the Kit preview and comparison runs."""
from copy import deepcopy
from math import hypot, pi, radians, tan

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


def target_center(model, target):
    target = resolve_station(model,target)
    if 'goal_center_map' in target:
        require(set(target) == {'id', 'goal_center_map'}, 'use either a station or a center goal')
        return vector(target['goal_center_map'], 3, 'goal_center_map')
    require(target.get('turn_direction','auto') in ('auto','left','right'),'expected auto/left/right turn_direction')
    require(set(target)-{'turn_direction'} == {'id', 'station_map', 'side', 'gap_mm', 'machine_root'},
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
    return dict(machine=target['machine_root'], requested_gap_mm=target['gap_mm'],
                gap_error_mm=error, matched=matched, within_tolerance=matched and abs(error) <= 3.)


def camera_views(model):
    """Eye, aim and up in vehicle coordinates. No edits to the source camera."""
    x0,y0,x1,y1 = model.envelope
    span = max(x1-x0,y1-y0,model.envelope_height,.3)
    x,y = (x0+x1)/2,(y0+y1)/2
    z = model.bottom_z+model.envelope_height
    return [('Follow',(x-2.4*span,y,z+1.3*span),(x+.5*span,y,z*.45),(0.,0.,1.)),
            ('Top',(x,y,z+3*span),(x,y,0.),(1.,0.,0.))]
