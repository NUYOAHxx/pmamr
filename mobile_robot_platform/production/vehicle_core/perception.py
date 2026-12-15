"""Virtual ray rings in the laser frame and conservative planar projection."""
from math import cos, inf, isfinite, pi, sin
from struct import pack


SCAN_COUNT = 360
SCAN_RANGE_MIN = 0.03
SCAN_RANGE_MAX = 12.0
SCAN_PERIOD_STEPS = 6
ANGLES = tuple(-pi + index * (2 * pi / SCAN_COUNT) for index in range(SCAN_COUNT))


def scan_heights(model):
    return (min(0.06, model.scan_height / 2), model.scan_height,
            model.envelope_height - min(0.05, (model.envelope_height - model.scan_height) / 2))


def sample_rings(model, base, ray):
    origin = model.center(base)
    return [[ray(origin.x, origin.y, origin.yaw + angle, height)[0] for angle in ANGLES]
            for height in scan_heights(model)]


def project_rings(rings, model, cloud=True):
    heights = scan_heights(model)
    if not isinstance(rings, list) or len(rings) != len(heights):
        raise ValueError('incomplete virtual laser rings')
    ranges = [inf] * SCAN_COUNT
    points = bytearray()
    for ring, height in zip(rings, heights):
        if not isinstance(ring, list) or len(ring) != SCAN_COUNT:
            raise ValueError('incomplete virtual laser ring')
        for index, distance in enumerate(ring):
            if distance is None:
                continue
            if (type(distance) not in (float, int) or not isfinite(distance)
                    or not SCAN_RANGE_MIN <= distance <= SCAN_RANGE_MAX):
                raise ValueError('invalid PhysX scan feedback')
            ranges[index] = min(ranges[index], distance)
            if cloud:
                angle = ANGLES[index]
                points.extend(pack('<fff', distance * cos(angle), distance * sin(angle), height - model.scan_height))
    return ranges, bytes(points)


def face_ranges(model,ranges):
    """Projected laser hits in each face strip. Not a swept-volume guarantee."""
    x0,y0,x1,y1 = model.envelope
    result = dict.fromkeys(('front','rear','left','right'))
    def include(name,value):
        if result[name] is None or value<result[name]:
            result[name] = value
    for r,a in zip(ranges,ANGLES):
        if r is None or not isfinite(r):
            continue
        x,y = model.center_x+r*cos(a),model.center_y+r*sin(a)
        if y0<=y<=y1:
            include('front' if x>=model.center_x else 'rear',x-x1 if x>=model.center_x else x0-x)
        if x0<=x<=x1:
            include('left' if y>=model.center_y else 'right',y-y1 if y>=model.center_y else y0-y)
    return result
