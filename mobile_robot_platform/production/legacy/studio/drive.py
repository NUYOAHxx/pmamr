"""Stateless studio adapter. All distances are metres, angles radians."""
from math import cos, hypot, isfinite, sin

if "." in __package__:
    from ..core.kinematics import Kinematics, Step
    from ..core.models import Pose2D
    from ..preview.geometry import swept_segment, transform
else:
    from core.kinematics import Kinematics, Step
    from core.models import Pose2D
    from preview.geometry import swept_segment, transform


def _number(value, positive=False):
    if (type(value) not in (int, float) or not isfinite(value)
            or abs(value) > 1e9 or (positive and value <= 0)):
        raise ValueError("需要有效的有限数值" + ("且大于零" if positive else ""))
    return float(value)


def _pose(obj):
    return Pose2D(_number(obj["x"]), _number(obj["y"]), _number(obj.get("yaw", 0)))


def _place(pose, points):
    return transform((pose.x_m, pose.y_m, pose.yaw_rad), points)


def _obstacle(obj):
    a, b = (_number(obj[k], True)/2 for k in ("length", "width"))
    return _place(_pose(obj), [(a, b), (-a, b), (-a, -b), (a, -b)])


def _edges(poly):
    for i, (x, y) in enumerate(poly):
        u, v = poly[i-1]
        size = hypot(u-x, v-y)
        if size:
            yield x, y, (u-x)/size, (v-y)/size, size


def _separation(a, b):
    """Largest separating-axis gap, or negative minimum penetration."""
    best = float("-inf")
    for poly in (a, b):
        for _, _, dx, dy, _ in _edges(poly):
            p = [dx*y - dy*x for x, y in a]
            q = [dx*y - dy*x for x, y in b]
            best = max(best, min(p)-max(q), min(q)-max(p))
    return best


def _distance(a, b):
    gap = _separation(a, b)
    if gap <= 1e-10:
        return min(0., gap)
    # A shortest segment between disjoint polygons has a vertex endpoint.
    result = float("inf")
    for poly, vertices in ((a, b), (b, a)):
        for x, y, dx, dy, size in _edges(poly):
            for u, v in vertices:
                s = max(0., min(size, dx*(u-x)+dy*(v-y)))
                result = min(result, hypot(u-x-s*dx, v-y-s*dy))
    return result


def _advance(base, twist, dt, box, obstacles):
    """Integrate constant twist. Subdivide potential swept hits to 1 µm."""
    vx, vy, wz = twist
    speed = hypot(vx, vy)
    radius = max(hypot(*p) for p in box)

    def at(t):
        half = wz*t/2
        scale = t*sin(half)/half if half else t
        c, s = scale*cos(half), scale*sin(half)
        return base.compose(Pose2D(c*vx-s*vy, s*vx+c*vy, 2*half))

    def nearest(poly):
        return min(((_distance(poly, ob), i) for i, ob in enumerate(obstacles)),
                   default=(None, None))

    start = _place(base, box)
    gap, index = nearest(start)
    if gap is None or not dt or gap <= 0 or not any(twist):
        return (at(dt) if gap is None else base), gap, index

    def contact(lo, hi, first, last, candidates):
        span = hi-lo
        travel, turn = speed*span, abs(wz)*span
        cover = swept_segment(first, last, travel, turn, radius)
        hits = [i for i in candidates if _separation(cover, obstacles[i]) <= 1e-10]
        if not hits:
            return None
        if travel + turn*radius <= 1e-6 or hi == lo or span < 1e-12:
            return at(lo), 0., hits[0]
        mid = (lo+hi)/2
        center = _place(at(mid), box)
        return (contact(lo, mid, first, center, hits)
                or contact(mid, hi, center, last, hits))

    end = at(dt)
    last = _place(end, box)
    if gap <= (speed + abs(wz)*radius)*dt + 1e-10:
        hit = contact(0., dt, start, last, range(len(obstacles)))
        if hit:
            return hit
    return end, *nearest(last)


def step(payload):
    """Return one JSON frame. dt=0 samples a stationary pose for the editor."""
    from .config import models
    params, scene = payload["params"], payload["scene"]
    vehicle, limits = models(params)
    solver = Kinematics(vehicle, limits)
    state = payload.get("state")
    base = _pose(state or scene["start"])
    t = _number(state["t"]) if state else 0.
    dt = _number(payload["dt"])
    if dt < 0:
        raise ValueError("时间步长不能为负")
    cmd = payload["cmd"]
    vx, vy, wz = (_number(cmd[k]) for k in ("vx", "vy", "wz"))
    blocked = vehicle.drive == "diff" and vy != 0
    steer = solver.initial
    actual = (0., 0., 0.)
    if state:
        if steer:
            steer = tuple(_number(w["steer"]) for w in state["wheels"])
        actual = tuple(_number(state.get(k, 0)) for k in ("vx", "vy", "wz"))
    stopped = cmd.get("stop") is True or not dt
    if stopped:
        actual = vx, vy, wz = (0., 0., 0.)
    prev = Step(actual, (), steer, "ok")
    result = solver.step((vx, 0. if blocked else vy, wz), dt or .01, prev)
    obstacles = [_obstacle(obj) for obj in scene["obstacles"]]
    pose, clearance, nearest = _advance(base, result.actual, dt, vehicle.footprint(), obstacles)
    collision = clearance is not None and clearance <= 0
    status = "lateral_blocked" if blocked else result.status
    angles = result.steer_rad or (0.,)*len(vehicle.wheels)
    wheels = [dict(speed=0. if collision else speed, steer=angle)
              for speed, angle in zip(result.wheel_radps, angles)]
    vx, vy, wz = (0., 0., 0.) if collision else result.actual
    return dict(x=pose.x_m, y=pose.y_m, yaw=pose.yaw_rad, t=t+dt,
                vx=vx, vy=vy, wz=wz, wheels=wheels, clearance=clearance,
                collision=collision, nearest=nearest,
                status="collision" if collision else status)
