"""Vehicle geometry, wheel conventions, and body/motor velocity maps (SI, X forward/Y left)."""
from dataclasses import asdict, dataclass, fields, replace
from math import atan2, cos, hypot, isfinite, pi, radians, sin, tan


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float

    def compose(self, child):
        c, s = cos(self.yaw), sin(self.yaw)
        return Pose(self.x + c * child.x - s * child.y,
                    self.y + s * child.x + c * child.y, wrap(self.yaw + child.yaw))

    def inverse(self):
        c, s = cos(self.yaw), sin(self.yaw)
        return Pose(-c * self.x - s * self.y, s * self.x - c * self.y, -self.yaw)


@dataclass(frozen=True)
class Twist:
    # Keep the differential (forward, yaw) constructor; on the wire use (x, y, yaw).
    v: float = 0.0
    w: float = 0.0
    vy: float = 0.0

    @classmethod
    def from_vector(cls, vector):
        x, y, yaw = vector
        return cls(x, yaw, y)

    @property
    def vector(self):
        return (self.v, self.vy, self.w)

    @property
    def speed(self):
        return hypot(self.v, self.vy)

    def scale(self, factor):
        return Twist(self.v * factor, self.w * factor, self.vy * factor)

    def components(self):
        return [self.v, self.vy, 0.0, 0.0, 0.0, self.w]


STOP = Twist()


def wrap(angle):
    return atan2(sin(angle), cos(angle))


def clamp(value, lo, hi):
    return min(hi, max(lo, value))


def solve(rows, values):
    """Least-squares body twist from the rolling constraints; fail on deficient rank."""
    matrix = [[sum(row[i] * row[j] for row in rows) for j in range(3)] +
              [sum(row[i] * value for row, value in zip(rows, values, strict=True))] for i in range(3)]
    for i in range(3):
        pivot = max(range(i, 3), key=lambda j: abs(matrix[j][i]))
        matrix[i], matrix[pivot] = matrix[pivot], matrix[i]
        scale = matrix[i][i]
        if abs(scale) < 1e-9:
            raise ValueError('wheel geometry cannot resolve all body axes')
        matrix[i] = [entry / scale for entry in matrix[i]]
        for j in range(3):
            if j != i:
                scale = matrix[j][i]
                matrix[j] = [entry - scale * ref for entry, ref in zip(matrix[j], matrix[i], strict=True)]
    return tuple(row[3] for row in matrix)


@dataclass(frozen=True)
class Wheel:
    name: str
    x: float                         # Kingpin/wheel centre on the body, zero scrub radius.
    y: float
    yaw: float = 0.0                  # Forward rolling axis at zero steer, radians.
    radius: float = 0.075
    width: float = 0.040
    motor_sign: int = 1                # Motor-positive rotation maps to rolling +axis if +1.
    max_rad_s: float = 18.0
    roller_hand: int = 0               # Signed lateral term in the Mecanum rolling row.
    roller_angle: float = 0.0
    steer_min: float = 0.0             # Limits relative to the zero rolling axis.
    steer_max: float = 0.0
    steer_rate: float = 0.0
    joint_radius: float = 0.0          # Steering housing radius in the horizontal plane.

    @property
    def roller_inclination(self):
        # At the ground, the projected shaft must be parallel to (1, hand*tan(angle)).
        return self.roller_hand*(pi/2-self.roller_angle) if self.roller_hand else pi/2

    def bounds(self):
        if self.steer_rate:
            x = y = max(hypot(self.radius, self.width / 2), self.joint_radius)
        else:
            x = abs(cos(self.yaw)) * self.radius + abs(sin(self.yaw)) * self.width / 2
            y = abs(sin(self.yaw)) * self.radius + abs(cos(self.yaw)) * self.width / 2
        return self.x - x, self.y - y, self.x + x, self.y + y


@dataclass(frozen=True)
class Design:
    corner_mm: float = 45.
    emergency_mm: float = 40.
    vent_count: int = 6
    light_segments: int = 5
    hub_bolts: int = 6
    grip_count: int = 5
    roller_count: int = 12
    hole_mm: float = 9.
    optical_windows: bool = True
    roof_lidar: bool = False
    front_camera: bool = False
    mast_x_mm: float = 300.
    mast_y_mm: float = 0.
    mast_height_mm: float = 160.
    camera_fov_deg: float = 90.
    camera_pitch_deg: float = 0.
    record_rgb: bool = False
    record_depth: bool = False
    low_front: bool = False
    low_rear: bool = False
    side_cameras: bool = False
    rear_camera: bool = False
    front_lift_mm: float = 0.
    rear_lift_mm: float = 0.
    scan_record: bool = False
    scan_bias_mm: float = 0.
    scan_noise_mm: float = 0.
    scan_delay_ms: float = 0.
    scan_loss_pct: float = 0.
    battery_fraction: float = .38
    wall_mm: float = 2.
    caster_diameter_mm: float = 125.
    caster_width_mm: float = 36.
    caster_trail_mm: float = 30.
    caster_wheelbase_mm: float = 0.  # Differential pivot spacings. Zero selects automatic placement.
    caster_track_mm: float = 0.
    caster_rear_only: bool = False  # 前置驱动轴布局（如 Nova Carter）只有两只后置脚轮
    integrated_sensors: bool = False
    mounted_navigation: bool = False


def design_options(raw):
    if not isinstance(raw,dict) or set(raw)-{f.name for f in fields(Design)}:
        raise ValueError('unknown vehicle design option')
    d = Design(**raw)
    for n,lo,hi in ((d.vent_count,1,12),(d.light_segments,1,12),(d.hub_bolts,3,10),(d.grip_count,3,9),(d.roller_count,8,14)):
        if type(n) is not int or not lo <= n <= hi:
            raise ValueError('invalid hardware count')
    for v,lo,hi in ((d.corner_mm,5,100),(d.emergency_mm,15,70),(d.hole_mm,3,20),(d.battery_fraction,.20,.40),(d.wall_mm,.8,4.),
                    (d.caster_diameter_mm,80,180),(d.caster_width_mm,24,50),(d.caster_trail_mm,18,50),
                    (d.caster_wheelbase_mm,0,10000),(d.caster_track_mm,0,10000)):
        if type(v) not in (int,float) or not lo <= v <= hi:
            raise ValueError('invalid design dimension in mm')
    for key,lo,hi in [('mast_x_mm',-2500,2500),('mast_y_mm',-2500,2500),('mast_height_mm',130,1000),('camera_fov_deg',30,120),('camera_pitch_deg',0,35),('front_lift_mm',0,100),('rear_lift_mm',0,100),('scan_bias_mm',-500,500),('scan_noise_mm',0,500),('scan_delay_ms',0,2000),('scan_loss_pct',0,100)]:
        v = getattr(d,key)
        if type(v) not in (int,float) or not lo <= v <= hi:
            raise ValueError('invalid sensor mount: '+key)
    sensor_switches = (d.integrated_sensors,d.mounted_navigation,d.front_camera,d.roof_lidar,
                       d.record_rgb,d.record_depth,d.low_front,d.low_rear,d.rear_camera,
                       d.side_cameras,d.scan_record)
    if any(type(v) is not bool for v in sensor_switches):
        raise ValueError('invalid sensor switch')
    if type(d.optical_windows) is not bool or type(d.caster_rear_only) is not bool:
        raise ValueError('optical_windows/caster_rear_only require a boolean')
    return d


@dataclass(frozen=True)
class Vehicle:
    name: str
    wheels: tuple
    length: float = 0.840
    width: float = 0.510
    height: float = 0.612
    bottom_z: float = 0.0
    center_x: float = -0.120  # Centre behind the front drive axle (+X forward).
    center_y: float = 0.0
    scan_height: float = 0.350
    forward: float = 1.200
    reverse: float = 0.500
    lateral: float = 0.500
    yaw_rate: float = pi / 3
    linear_accel: float = 0.500
    angular_accel: float = 2.0
    fine_speed: float = 0.050
    design: Design = Design()
    payload: tuple = ()  # length, width, height, x, y (relative to deck centre), metres

    @property
    def envelope_height(self):
        top = self.height + (self.payload[2] if self.payload else 0.)
        if self.design.roof_lidar or self.design.front_camera:
            from vehicle_core.sensor_mount import layout
            top = max(top,layout(self)['height_m'])
        return top

    @property
    def holonomic(self):
        return self.name not in ('differential', 'carter')

    @property
    def steering(self):
        return self.name == 'dual_steer'

    @property
    def envelope(self):
        # Chassis rectangle union the wheel/kingpin travel, including all steering angles.
        boxes = [(self.center_x - self.length / 2, self.center_y - self.width / 2,
                  self.center_x + self.length / 2, self.center_y + self.width / 2)]
        boxes.extend(wheel.bounds() for wheel in self.wheels)
        if self.design.low_front or self.design.low_rear or self.design.rear_camera or self.design.side_cameras:
            from vehicle_core.sensor_mount import exterior_boxes
            boxes.extend(exterior_boxes(self))
        if self.payload:
            length, width, _, dx, dy = self.payload
            x, y = self.center_x+dx, self.center_y+dy
            boxes.append((x-length/2, y-width/2, x+length/2, y+width/2))
        return (min(box[0] for box in boxes), min(box[1] for box in boxes),
                max(box[2] for box in boxes), max(box[3] for box in boxes))

    @property
    def footprint(self):
        x0, y0, x1, y1 = self.envelope
        return [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]

    @property
    def track(self):
        return max(wheel.y for wheel in self.wheels) - min(wheel.y for wheel in self.wheels)

    def envelope_pose(self, base):
        x0, y0, x1, y1 = self.envelope
        return base.compose(Pose((x0 + x1) / 2, (y0 + y1) / 2, 0)), (x1 - x0) / 2, (y1 - y0) / 2

    def center(self, base):
        return base.compose(Pose(self.center_x, self.center_y, 0))

    def base(self, center):
        return center.compose(Pose(-self.center_x, -self.center_y, 0))

    def snapshot(self):
        result = asdict(self)
        result['wheels'] = [asdict(wheel) for wheel in self.wheels]
        if self.design == Design():
            result.pop('design')
        else:
            from vehicle_core.sensor_mount import MOUNT_KEYS, EXTRA_KEYS
            # Preserve pre-integration frozen snapshots even when EXTRA_KEYS were active.
            for key in ('integrated_sensors','mounted_navigation','front_lift_mm','rear_lift_mm'):
                if not getattr(self.design,key):
                    result['design'].pop(key)
            if not (self.design.roof_lidar or self.design.front_camera):
                for key in MOUNT_KEYS:
                    result['design'].pop(key)
            if all(getattr(self.design,k)==getattr(Design(),k) for k in EXTRA_KEYS):
                for key in EXTRA_KEYS:
                    result['design'].pop(key)
        if self.payload:
            result['payload'] = list(self.payload)
        else:
            result.pop('payload')
        return result

    def twist(self, values, fine=False):
        if len(values) != 6 or not all(type(v) in (int, float) and isfinite(v) for v in values):
            raise ValueError('expected six finite Twist components')
        vx, vy, vz, wx, wy, wz = values
        if any((vz, wx, wy)) or (not self.holonomic and vy):
            raise ValueError('vehicle rejects unsupported lateral or out-of-plane commands')
        forward = self.fine_speed if fine else self.forward
        reverse = self.fine_speed if fine else self.reverse
        lateral = min(self.fine_speed, self.lateral) if fine else self.lateral
        limit = self.fine_speed if fine else max(self.forward, self.reverse, self.lateral)
        if self.holonomic and not self.steering:
            # Fixed wheel rows are linear in (vx, vy, wz). Keep direction and
            # curvature when a load or an axis limit reduces one component.
            scale = 1.
            for magnitude, cap in ((abs(vx), forward if vx >= 0 else reverse), (abs(vy), lateral),
                                   (abs(wz), self.yaw_rate), (hypot(vx, vy), limit)):
                if magnitude > cap:
                    scale = min(scale, cap / magnitude)
            return Twist(vx * scale, wz * scale, vy * scale)
        x, y = clamp(vx, -reverse, forward), clamp(vy, -lateral, lateral)
        length = hypot(x, y)
        factor = min(1.0, limit / length) if length else 1.0
        return Twist(x * factor, clamp(wz, -self.yaw_rate, self.yaw_rate), y * factor)

    def fixed_rows(self):
        for wheel in self.wheels:
            if self.name == 'mecanum':
                x, y = 1.0, wheel.roller_hand * tan(wheel.roller_angle)
            else:
                x, y = cos(wheel.yaw), sin(wheel.yaw)
            yield x, y, -x * wheel.y + y * wheel.x

    def wheel_rates(self, twist):
        """Fixed-wheel inverse: row⋅body twist / R, with signed motor polarity."""
        if self.steering:
            raise ValueError('steering inverse requires a wheel angle state')
        return tuple(sum(v * gain for v, gain in zip(twist.vector, row, strict=True)) * wheel.motor_sign / wheel.radius
                     for wheel, row in zip(self.wheels, self.fixed_rows(), strict=True))

    def forward_map(self, rates, angles):
        if len(rates) != len(self.wheels) or len(angles) != len(self.wheels):
            raise ValueError('wheel feedback count does not match the vehicle')
        speeds = [rate * wheel.radius * wheel.motor_sign for rate, wheel in zip(rates, self.wheels, strict=True)]
        if not self.holonomic:
            a, b = self.wheels
            turn = (speeds[1] - speeds[0]) / (a.y - b.y)
            return Twist(speeds[0] + turn * a.y, turn)
        if not self.steering:
            return Twist.from_vector(solve(list(self.fixed_rows()), speeds))
        rows, observations = [], []
        for wheel, speed, steering in zip(self.wheels, speeds, angles, strict=True):
            yaw = wheel.yaw + steering
            rows.extend(((1, 0, -wheel.y), (0, 1, wheel.x)))
            observations.extend((cos(yaw) * speed, sin(yaw) * speed))
        return Twist.from_vector(solve(rows, observations))


def _corners(name):
    for label, sx, sy in (('FrontLeft', 1, 1), ('FrontRight', 1, -1),
                          ('RearLeft', -1, 1), ('RearRight', -1, -1)):
        hand = -sx * sy
        if name == 'mecanum':
            yield Wheel(label, sx * 0.270, sy * 0.205, width=0.050, roller_hand=hand, roller_angle=pi / 4)
        else:
            yield Wheel(label, sx * 0.250, sy * 0.185, yaw=hand * pi / 4)


MODELS = {
    'differential': Vehicle('differential', (Wheel('Left', 0, 0.210), Wheel('Right', 0, -0.210)), lateral=0),
    'mecanum': Vehicle('mecanum', tuple(_corners('mecanum')), center_x=0.0),
    'orthogonal_omni': Vehicle('orthogonal_omni', tuple(_corners('omni')), center_x=0.0),
    'dual_steer': Vehicle('dual_steer', tuple(
        Wheel(label, sign * 0.245, sign * 0.200, width=0.048,
              steer_min=radians(-105), steer_max=radians(105), steer_rate=pi / 2, joint_radius=0.038)
        for label, sign in (('FrontLeft', 1), ('RearRight', -1))), center_x=0.0),
}
MODEL = MODELS['differential']


def _overrides(value, obj, exclusions):
    allowed = {field.name for field in fields(obj)} - exclusions
    if not isinstance(value, dict) or value.keys() - allowed:
        raise ValueError(f'invalid parameter override for {obj.name}')
    for key, item in value.items():
        if type(item) not in (int, float) or not isfinite(item):
            raise ValueError(f'{obj.name}.{key} must be a finite number')
    return value


def load_model(selection):
    if isinstance(selection, dict) and selection.get('model') == 'carter':
        from vehicle_core.carter import calibrated_model
        return calibrated_model(selection)
    if (not isinstance(selection, dict) or selection.keys() - {'model', 'overrides', 'load', 'design', 'supplier_asset', 'physics'}
            or not isinstance(selection.get('model'), str) or selection['model'] not in MODELS):
        raise ValueError(f'choose a vehicle.model from {", ".join(MODELS)}')
    base = MODELS[selection['model']]
    overrides = selection.get('overrides', {})
    if not isinstance(overrides, dict):
        raise ValueError('vehicle.overrides must be an object')
    wheel_overrides = overrides.get('wheels', {})
    if not isinstance(wheel_overrides, dict) or wheel_overrides.keys() - {wheel.name for wheel in base.wheels}:
        raise ValueError('wheel overrides must name a wheel of the chosen vehicle')
    wheels = tuple(replace(wheel, **_overrides(wheel_overrides.get(wheel.name, {}), wheel, {'name'}))
                   for wheel in base.wheels)
    body = _overrides({key: value for key, value in overrides.items() if key != 'wheels'}, base,
                      {'name', 'wheels', 'bottom_z', 'payload', 'design'})
    model = replace(base, wheels=wheels, design=design_options(selection.get('design',{})), **body)
    if 'load' in selection:
        load = selection['load']
        if not isinstance(load, dict) or set(load) - {'size_mm', 'offset_mm', 'limits'}:
            raise ValueError('invalid load fields')
        size, offset = load.get('size_mm'), load.get('offset_mm', [0, 0])
        if not (isinstance(size, list) and len(size) == 3 and isinstance(offset, list) and len(offset) == 2
                and all(type(v) in (int, float) and isfinite(v) for v in size+offset) and min(size) > 0
                and abs(offset[0]) < model.length*500 and abs(offset[1]) < model.width*500):
            raise ValueError('expected positive load dimensions and cargo centre above deck')
        limits = load.get('limits', {})
        if (not isinstance(limits, dict) or limits.keys() - {'forward','reverse','lateral','yaw_rate',
                                                            'linear_accel','angular_accel','fine_speed'}
                or any(type(v) not in (int,float) or not 0 < v <= getattr(model,k) for k,v in limits.items())):
            raise ValueError('loaded limits must be positive and cannot exceed unloaded limits')
        model = replace(model, payload=tuple(v/1000 for v in size+offset), **limits)
    if (min(model.length, model.width, model.height, model.forward, model.reverse,
            model.yaw_rate, model.linear_accel, model.angular_accel, model.fine_speed) <= 0
            or not 0 < model.scan_height < model.height or not 0 <= model.lateral <= 0.5
            or model.holonomic != (model.lateral > 0) or model.fine_speed > min(model.forward, model.reverse, 0.05)):
        raise ValueError('vehicle dimensions, scan mount or speed limits are invalid')
    for wheel in wheels:
        if (min(wheel.radius, wheel.width, wheel.max_rad_s) <= 0 or wheel.radius * 2 > model.height
                or wheel.motor_sign not in (-1, 1) or abs(wheel.yaw) > pi or wheel.joint_radius < 0):
            raise ValueError(f'invalid motor or joint geometry: {wheel.name}')
        if model.steering:
            if not -pi <= wheel.steer_min < 0 < wheel.steer_max <= pi or wheel.steer_rate <= 0 or wheel.joint_radius <= 0:
                raise ValueError(f'invalid steering travel, rate or housing: {wheel.name}')
        elif any((wheel.steer_min, wheel.steer_max, wheel.steer_rate, wheel.joint_radius)):
            raise ValueError(f'fixed-wheel vehicle cannot have a steer joint: {wheel.name}')
        if model.name == 'mecanum':
            if wheel.roller_hand not in (-1, 1) or not 0 < wheel.roller_angle < pi / 2 or wheel.yaw != 0:
                raise ValueError(f'Mecanum wheel needs aligned axle and valid signed rollers: {wheel.name}')
        elif wheel.roller_hand or wheel.roller_angle:
            raise ValueError(f'Mecanum roller parameters are not used by {model.name}')
    if not model.holonomic:
        left, right = wheels
        if not left.y > 0 > right.y or any(wheel.x or wheel.yaw for wheel in wheels):
            raise ValueError('differential wheels must straddle the base on its fixed y axle')
    else:
        for wheel in wheels:
            if not ((wheel.x > 0 if wheel.name.startswith('Front') else wheel.x < 0) and
                    (wheel.y > 0 if wheel.name.endswith('Left') else wheel.y < 0)):
                raise ValueError(f'wheel left the configured corner: {wheel.name}')
        if model.name == 'orthogonal_omni':
            fl, fr, rl, rr = (wheel.yaw for wheel in wheels)
            if max(abs(sin(fl - rr)), abs(sin(fr - rl)), abs(cos(fl - fr))) > 1e-6:
                raise ValueError('orthogonal-omni drive axes must be parallel across opposite corners and mutually orthogonal')
        model.forward_map([0.] * len(wheels), [0.] * len(wheels))
    from vehicle_core.casters import layout
    layout(model)  # Reject an unbuildable caster sweep before preparing a run.
    for index, wheel in enumerate(model.wheels):
        # Outboard modules are allowed if their travel envelope reaches the body.
        a,b,c,d = wheel.bounds()
        if (c < model.center_x-model.length/2 or a > model.center_x+model.length/2 or
                d < model.center_y-model.width/2 or b > model.center_y+model.width/2):
            raise ValueError(f'wheel mounting point outside body: {wheel.name}')
        for other in model.wheels[:index]:
            e,f,g,h = other.bounds()
            if not (c <= e or g <= a or d <= f or h <= b):
                raise ValueError(f'wheel travel envelopes overlap: {wheel.name}, {other.name}')
    from vehicle_core.sensor_mount import layout as sensor_layout
    if sensor_layout(model) and 'supplier_asset' in selection:
        raise ValueError('厂商模型需独立安装面标定，不可直接套用参数化支架')
    return model


def recorded_model(case):
    # Replay only. The previous default had the axle 120 mm behind the centre.
    spec = case['vehicle']
    overrides = spec.get('overrides',{})
    if (spec['model']=='differential' and 'center_x' not in overrides and
            case['vehicle_model']['center_x']==.120):
        spec = dict(spec,overrides=dict(overrides,center_x=.120))
    # An older RUN may have inherited the previous 0.8 m/s default. Replay only.
    if (spec['model'] in MODELS and 'forward' not in overrides and
            case['vehicle_model']['forward']==.8):
        spec = dict(spec,overrides=dict(spec.get('overrides',{}),forward=.8))
    model = load_model(spec)
    if model.snapshot()!=case['vehicle_model']:
        raise ValueError('evidence vehicle model differs from the frozen snapshot')
    return model


def raw_pose(sample):
    """Read the captured USD world translation and XYZW orientation."""
    x, y, _ = sample['xyz']
    qx, qy, qz, qw = sample['xyzw']
    return Pose(x, y, atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))
