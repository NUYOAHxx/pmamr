"""One-way checks for single-vehicle GT trials. Coordinates are map metres."""
from math import atan2, dist, hypot, isfinite

from .model import Pose


def _clip(a, b, bounds):
    """Entry and exit along a segment. A corner touch has no travelled length."""
    start, end = 0., 1.
    for axis in (0, 1):
        delta = b[axis] - a[axis]
        lo, hi = bounds[axis], bounds[axis+2]
        if not delta:
            if not lo <= a[axis] <= hi:
                return None
            continue
        p, q = (lo-a[axis])/delta, (hi-a[axis])/delta
        start, end = max(start, min(p, q)), min(end, max(p, q))
        if end <= start:
            return None
    return start, end


def clipped_fraction(a, b, bounds):
    interval = _clip(a, b, bounds)
    return interval[1] - interval[0] if interval else 0.


def first_conflict(rules, points):
    """Inspect a candidate without mutating the live motion or selected-path audit."""
    check = DirectionCheck(rules)
    for point in points:
        if check.visit('plan', *point):
            return check.violation
    if check.count['plan'] < 2:
        raise ValueError('单向区检查需要至少两个路径点')
    return None


def bypasses(rule, start, end, model, margin, resolution, pose_free):
    """Try both sides of a directed rectangle, shortest waypoint chain first.

    These are navigation hints, not an authorization to follow the chords.
    The configured global planner must return a fresh legal path to the same goal.
    """
    axis = ('x', 'y').index(rule['axis'])
    cross = 1 - axis
    bounds = rule['bounds']
    heading = atan2(-rule['sign'] if axis else 0., 0. if axis else -rule['sign'])
    radius = max(hypot(x, y) for x, y in model.footprint) + margin
    choices = []
    for spacing in (radius, max(3 * resolution, radius / 2)):
        for side in (-1, 1):
            lateral = bounds[cross + (2 if side > 0 else 0)] + side * spacing
            chain = []
            for sign in (rule['sign'], -rule['sign']):
                axial = bounds[axis + (2 if sign > 0 else 0)] + sign * spacing
                x, y = (lateral, axial) if axis else (axial, lateral)
                chain.append(Pose(x, y, heading))
            if all(pose_free(p) for p in chain):
                points = [start, *[(p.x, p.y) for p in chain], end]
                choices.append((sum(map(dist, points, points[1:])), chain))
        if choices:
            break
    return [chain for _, chain in sorted(choices, key=lambda item: item[0])]


class DirectionCheck:
    """Check ordered planner points and actual vehicle centres on separate tracks."""
    def __init__(self, rules):
        self.rules = rules
        self.previous = {}
        self.distance = {stage: [0.] * len(rules) for stage in ('plan', 'motion')}
        self.count = {'plan': 0, 'motion': 0}
        self.failure = None
        self.violation = None

    def visit(self, stage, x, y):
        if not (isfinite(x) and isfinite(y)):
            raise ValueError('通行方向检查缺少有效坐标')
        if self.failure:
            return self.failure
        point = (x, y)
        last = self.previous.get(stage)
        self.previous[stage] = point
        self.count[stage] += 1
        if last is None or last == point:
            return None
        for i, rule in enumerate(self.rules):
            axis = ('x', 'y').index(rule['axis'])
            signed = (point[axis] - last[axis]) * rule['sign']
            if signed >= 0:
                continue
            interval = _clip(last, point, rule['bounds'])
            if interval is None:
                continue
            entry, exit = interval
            self.distance[stage][i] -= signed * (exit - entry)
            # Only absorb floating point roundoff, never reset at a sample boundary.
            if self.distance[stage][i] > 1e-8:
                xy = [a + (b - a) * entry for a, b in zip(last, point, strict=True)]
                self.violation = dict(stage=stage, zone=i + 1, xy=xy, sample=self.count[stage],
                                      against_m=self.distance[stage][i])
                label = '规划路径' if stage == 'plan' else '车身中心轨迹'
                self.failure = f'单向区 {i+1} · {label}逆向，已中止预演'
                return self.failure
        return None

    def evidence(self):
        return dict(rules=self.rules, samples=self.count, against_m=self.distance, failure=self.failure,
                    violation=self.violation)
