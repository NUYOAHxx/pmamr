"""Vehicle sizing and docking geometry shared by the Kit preview and comparison runs."""
from copy import deepcopy
from math import hypot, pi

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
    for index, wheel in enumerate(model.wheels):
        require(abs(wheel.x-model.center_x) <= length/2 and abs(wheel.y-model.center_y) <= width/2,
                'wheel mounting point outside body')
        for other in model.wheels[:index]:
            a,b,c,d = wheel.bounds()
            e,f,g,h = other.bounds()
            require(c <= e or g <= a or d <= f or h <= b, 'wheel travel envelopes overlap')
    return result


def dimensions(model):
    a,b,c,d = model.envelope
    return dict(body_length_mm=model.length*1000, body_width_mm=model.width*1000,
                height_mm=model.height*1000, envelope_height_mm=model.envelope_height*1000,
                envelope_length_mm=(c-a)*1000,
                envelope_width_mm=(d-b)*1000, spin_diameter_mm=2000*max(hypot(*p) for p in model.footprint))


def target_center(model, target):
    if 'goal_center_map' in target:
        require(set(target) == {'id', 'goal_center_map'}, 'use either a station or a center goal')
        return vector(target['goal_center_map'], 3, 'goal_center_map')
    require(set(target) == {'id', 'station_map', 'side', 'gap_mm', 'machine_root'},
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
