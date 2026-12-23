"""Single-vehicle simulator contract for paired, synchronous installed lasers."""
from math import inf, isfinite, isnan, nan

from vehicle_core.model import Pose
from vehicle_core.perception import SCAN_COUNT, SCAN_RANGE_MAX, SCAN_RANGE_MIN
from vehicle_core.sensor_coverage import coverage, layout, scanners


TOPICS = {'FrontLeft': 'scan_low_front', 'RearRight': 'scan_low_rear'}


def sources(model, settings):
    d = model.design
    if not getattr(d, 'mounted_navigation', False):
        return {}
    if any(k in settings.get('vehicle', {}) for k in ('physics','supplier_asset')):
        raise ValueError('双扫描器闭环仅支持自研运动学仿真车辆')
    if not (d.low_front and d.low_rear) or d.scan_delay_ms or d.scan_loss_pct:
        raise ValueError('双扫描器闭环需要前左、后右同步扫描，延迟与丢失率必须为零')
    comparison = settings.get('comparison', {})
    if ('fleet' in settings or settings.get('parked') or 'entry_options' in comparison
            or comparison.get('adaptive_entry')):
        raise ValueError('双扫描器闭环不支持车队、停放车辆或自动切入工位')
    geometry = {s['name']: s for s in scanners(layout(model))}
    if not TOPICS.keys() <= geometry.keys():
        raise ValueError('missing installed laser geometry')
    return {topic: geometry[name] for name, topic in TOPICS.items()}


def evidence():
    return dict(names=list(TOPICS), topics=list(TOPICS.values()), frames=0,
                first_stamp_ns=None, last_stamp_ns=None, subscribers_matched=False)


def close(value, expected):
    return type(value) in (int, float) and isfinite(value) and abs(value-expected) < 1e-7


def decode(model, geometry, frame, pose, stamp):
    """Validate both sensors before publishing either; rotate base-indexed rays into each TF."""
    if (type(frame.get('stamp_ns')) is not int or frame['stamp_ns'] != stamp
            or type(frame.get('available_ns')) is not int or frame['available_ns'] != stamp):
        raise ValueError('stale or delayed installed scan')
    masks = coverage(model)['masks']
    result = {}
    for topic, sensor in geometry.items():
        name = sensor['name']
        matches = [row for row in frame['scanners'] if row['name'] == name]
        if len(matches) != 1 or matches[0].get('dropped') is not False:
            raise ValueError(f'missing or duplicate installed scan: {name}')
        row = matches[0]
        x, y, z = sensor['origin']
        origin = pose.compose(Pose(x, y, 0))
        xy = row['origin_world_xy']
        if not (len(xy) == 2 and close(xy[0], origin.x) and close(xy[1], origin.y)
                and close(row['height_above_floor_m'], z) and close(row['yaw'], origin.yaw)):
            raise ValueError(f'incorrect installed scan pose: {name}')
        raw = row['ranges_m']
        if not isinstance(raw, list) or len(raw) != SCAN_COUNT:
            raise ValueError(f'incomplete installed scan: {name}')
        ranges = []
        for angle in range(-180, 180):
            base_angle = angle + sensor['yaw_deg']
            value = raw[(base_angle + 180) % SCAN_COUNT]
            if abs(angle) > sensor['fov_deg']/2 or masks[name][base_angle % SCAN_COUNT]:
                if value != -1:
                    raise ValueError(f'unmasked blind ray: {name}')
                ranges.append(nan)  # Nav2 inf_is_valid must never clear these rays.
            elif value is None:
                ranges.append(inf)
            elif type(value) in (float, int) and isfinite(value) and SCAN_RANGE_MIN <= value <= SCAN_RANGE_MAX:
                ranges.append(float(value))
            else:
                raise ValueError(f'invalid installed scan range: {name}')
        if all(map(isnan, ranges)):
            raise ValueError(f'fully occluded installed scanner: {name}')
        result[topic] = ranges
    return result


def optical_frame(model):
    """ROS optical (+Z forward, +Y down), at the same lens and pitch as USD."""
    from vehicle_core.visual import rotation, multiply
    from math import radians
    kit = layout(model)
    if kit and kit['camera']:
        eye, pitch = kit['camera'], kit['pitch_deg']
    else:
        eye, pitch = (model.center_x, model.center_y, model.bottom_z+model.envelope_height+.04), 0.
    return eye, multiply(rotation(1,radians(pitch)),(-.5,.5,-.5,.5))
