"""Local visual primitives in metres, with XYZW quaternions and Z-axis cylinders."""
from dataclasses import dataclass, replace
from math import cos, degrees, hypot, pi, sin, sqrt
from vehicle_core.model import Pose, wrap

PALETTE = ((38, 170, 255), (50, 218, 150), (186, 131, 255), (255, 145, 42), (245, 95, 137),
           (240, 210, 50), (36, 215, 223), (181, 205, 81), (227, 120, 75))


def vehicle_color(settings):
    roster = settings.get('fleet', {}).get('roster')
    return PALETTE[roster.index(settings['robot'])] if roster else None


def goal_errors(model, base, target):
    point = model.center(base)
    return hypot(point.x-target.x, point.y-target.y)*1000, abs(degrees(wrap(point.yaw-target.yaw)))


def map_parts(model, positions, steers, pose, color=None):
    orientation = rotation(2, pose.yaw)
    for part in base_parts(model, positions, steers):
        x, y, z = part.position
        center = pose.compose(Pose(x, y, 0.))
        tint = part.color
        if color and part.name in ('Front', 'Chassis'):
            tint = tuple(value/255 for value in color)
        yield replace(part, position=(center.x, center.y, z), rotation=multiply(orientation, part.rotation),
                      color=tint)


def observer_profile(template, case):
    text = template.replace('__VEHICLE_BASE__', case.frame('base_link'))
    roster = case.settings.get('fleet', {}).get('roster')
    if not roster:
        return text
    start = '    - Class: rviz_default_plugins/'
    displays, footer = text.split('  Global Options:', 1)
    head, *blocks = displays.split(start)
    # Fleet displays all use map coordinates. Keep sensor/TF overlays scoped to the observer.
    body = [head] + [start + block for block in blocks if not any(
        f'Value: {topic}\n' in block for topic in ('vehicle_model', 'plan', 'gt_path'))]
    for name, rgb in zip(roster, PALETTE):
        for kind, label, topic in [('MarkerArray', 'Model and error', 'vehicle_model'),
                                   ('Path', 'Plan', 'plan'), ('Path', 'Travelled', 'gt_path'),
                                   ('MarkerArray', 'Prediction', 'prediction')]:
            style = ''
            if kind == 'Path':
                color = '; '.join(str(channel) for channel in rgb)
                style = f'      Color: {color}\n      Alpha: {1.0 if topic == "plan" else 0.5}\n'
            body.append(f'{start}{kind}\n      Name: {name} {label}\n      Enabled: true\n      Value: true\n'
                        f'{style}      Topic:\n        Value: /{name}/{topic}\n'
                        '        Reliability Policy: Reliable\n        Durability Policy: Volatile\n')
    return ''.join(body) + '  Global Options:' + footer


@dataclass(frozen=True)
class Part:
    name: str
    size: tuple
    color: tuple
    position: tuple = (0., 0., 0.)
    rotation: tuple = (0., 0., 0., 1.)
    cylinder: bool = False


def multiply(left, right):
    lx, ly, lz, lw = left
    rx, ry, rz, rw = right
    return (lw*rx + lx*rw + ly*rz - lz*ry, lw*ry - lx*rz + ly*rw + lz*rx,
            lw*rz + lx*ry - ly*rx + lz*rw, lw*rw - lx*rx - ly*ry - lz*rz)


def rotation(axis, angle):
    values = [0., 0., 0., cos(angle / 2)]
    values[axis] = sin(angle / 2)
    return tuple(values)


def body_parts(model):
    colors = {'differential': (0.06, 0.38, 0.58), 'mecanum': (0.05, 0.57, 0.45),
              'orthogonal_omni': (0.46, 0.30, 0.75), 'dual_steer': (0.91, 0.38, 0.07),
              'carter': (0.56, 0.64, 0.69)}
    bottom = min(max(2 * wheel.radius for wheel in model.wheels), model.height * 0.4)
    top = model.height + model.bottom_z
    if model.payload:
        length, width, height, dx, dy = model.payload
        yield Part('Payload', (length,width,height), (.74,.47,.22),
                   (model.center_x+dx, model.center_y+dy, top+height/2))
    thickness = (top - bottom) * 0.08
    yield Part('Chassis', (model.length, model.width, top - bottom - thickness), colors[model.name],
               (model.center_x, model.center_y, (top + bottom - thickness) / 2))
    yield Part('Deck', (model.length * 0.9, model.width, thickness), (0.15, 0.19, 0.23),
               (model.center_x - model.length * 0.05, model.center_y, top - thickness / 2))
    yield Part('Front', (model.length * 0.1, model.width, thickness), colors[model.name],
               (model.center_x + model.length * 0.45, model.center_y, top - thickness / 2))


def wheel_parts(model, wheel):
    rollers = wheel.roller_hand or model.name == 'orthogonal_omni'
    diameter = (1.48 if rollers else 2.) * wheel.radius
    yield Part('Tire', (diameter, diameter, wheel.width), (0.08, 0.08, 0.08),
               rotation=rotation(0, -pi / 2), cylinder=True)
    if not rollers:
        # A plain cylinder looks stationary. Put a radial indicator on each side.
        if model.name != 'carter':
            for side in (-1, 1):
                yield Part('IndexLeft' if side > 0 else 'IndexRight',
                           (wheel.radius*.65, .001, wheel.radius*.12), (.96, .85, .29),
                           (wheel.radius*.5, side*wheel.width/2, 0.))
        return
    radius = min(wheel.width, wheel.radius) / 8
    length = min(wheel.width / 2, wheel.radius / 4)
    angle = wheel.roller_angle * wheel.roller_hand if wheel.roller_hand else pi / 2
    run = sqrt((wheel.radius - radius)**2 - (length * sin(angle) / 2)**2)
    for index in range(8):
        theta = pi * index / 4
        yield Part(f'Roller{index}', (2 * radius, 2 * radius, length), (0.52, 0.55, 0.58),
                   (run * cos(theta), 0., run * sin(theta)),
                   multiply(rotation(1, -theta), rotation(0, angle - pi / 2)), True)


def housing(wheel):
    return Part('Housing', (2 * wheel.joint_radius, 2 * wheel.joint_radius, wheel.radius / 2),
                (0.36, 0.38, 0.42), cylinder=True)


def base_parts(model, positions, steers):
    yield from body_parts(model)
    for index, wheel in enumerate(model.wheels):
        origin = (wheel.x, wheel.y, wheel.radius)
        if wheel.steer_rate:
            yield replace(housing(wheel), name=wheel.name + '/Housing', position=origin)
        orientation = multiply(rotation(2, wheel.yaw + steers[index]),
                               rotation(1, wheel.motor_sign * positions[index]))
        inverse = tuple(-value for value in orientation[:3]) + (orientation[3],)
        for part in wheel_parts(model, wheel):
            offset = multiply(multiply(orientation, (*part.position, 0.)), inverse)
            yield replace(part, name=wheel.name + '/' + part.name,
                          position=tuple(base + delta for base, delta in zip(origin, offset)),
                          rotation=multiply(orientation, part.rotation))
