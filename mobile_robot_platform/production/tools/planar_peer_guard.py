"""Pairwise stopping sweeps starting at the proposed end of a fleet tick.

Each drive may hold its *current* body twist for 0..REACTION_S and then
request STOP. A change of command needs a new proposal and a new check.
The sweep up to the proposal itself belongs to world_step.
"""
from itertools import combinations
from math import cos, hypot, isfinite, sin

from tools.planar_field import HEARTBEAT_S
from tools.planar_guard import REACTION_S, braking_arc
from vehicle_core.drive import increment
from vehicle_core.model import Pose
from vehicle_core.traffic import overlap


class _Stop:
    def __init__(self, name, model, base, twist):
        self.base, self.twist = base, twist
        self.offset, self.hx, self.hy = model.envelope_pose(Pose(0., 0., 0.))
        self.radius = hypot(abs(self.offset.x) + self.hx, abs(self.offset.y) + self.hy)
        if (not all(map(isfinite, (base.x, base.y, base.yaw, *twist.vector, self.radius,
                                   model.linear_accel, model.angular_accel)))
                or min(model.linear_accel, model.angular_accel, self.hx, self.hy) <= 0):
            raise ValueError(f'{name}: invalid peer braking state')
        self.steering = model.steering
        self.duration = max(twist.speed / model.linear_accel, abs(twist.w) / model.angular_accel)
        self.travel = REACTION_S + braking_arc(model, twist) if self.duration else 0.
        self.corner_speed = twist.speed + self.radius * abs(twist.w)
        if not isfinite(self.travel * (1. + self.corner_speed)):
            raise ValueError(f'{name}: invalid peer braking horizon')
        tick = min(self.duration, HEARTBEAT_S)
        self.lag = tick / 2 if self.steering or not tick else tick**2 / (8*self.duration)
        self.whole = self.box(0., self.travel)

    def box(self, lo, hi):
        """Enclose an arc in equivalent seconds at the initial body twist."""
        half = (hi - lo) / 2
        mid = increment(self.base, self.twist, lo + half)
        # In the midpoint frame, bound the tangent segment on each axis.
        # Integrating the heading error costs at most v*|w|*half²/2.
        # The corner radius is about base_link, including any offset load.
        extra = (self.radius + self.twist.speed * half / 2) * abs(self.twist.w) * half
        return (mid.compose(self.offset), self.hx + abs(self.twist.v) * half + extra,
                self.hy + abs(self.twist.vy) * half + extra)

    def span(self, start, end):
        """Bounds on arc progress at ANY time in a common wall-time interval."""
        T = self.duration
        if not T:
            return 0., 0.
        # limited_twist(..., STOP) scales all axes together. Its continuous
        # integral up to u <= T is u - u²/(2T). Progress is nondecreasing.
        u = min(start, T)
        lo = u * (1. - .5 * u / T)
        if self.steering:
            # Right endpoint integration loses at most half a tick times
            # the fractional speed drop. Sum the drops, including a partial
            # tick whose endpoint can be up to one heartbeat beyond start.
            lo -= self.lag * min(1., (start + HEARTBEAT_S) / T)
        elif start < T:
            # Fixed-wheel trapezoids are exact at full tick boundaries.
            # Inside a tick h the deficit is u*(h-u)/(2T) at local time u.
            lo -= self.lag
        # Latest brake onset plus the worst final trapezoid overrun from
        # braking_arc. At most one equivalent second per elapsed second.
        u = min(T, max(0., end - REACTION_S))
        hi = min(end, (self.travel - T/2) + u * (1. - .5 * u / T))
        return max(0., lo), hi

    def residual(self, common):
        v, vy, yaw = self.twist.v, self.twist.vy, self.base.yaw
        return (v*cos(yaw) - vy*sin(yaw), v*sin(yaw) + vy*cos(yaw),
                self.box(-self.lag, self.travel - common))


def _separate(a, b, margin):
    if not overlap(a.whole, b.whole, margin):
        return True
    if not a.duration:
        a, b = b, a
    parked = not b.duration
    if parked and not a.twist.w and not (a.twist.v and a.twist.vy):
        # A translation along one box axis sweeps this exact rectangle.
        return False
    if not parked and not a.twist.w and not b.twist.w:
        # Remove common straight-line motion before subdividing a convoy.
        # The difference of the two continuous progress curves increases
        # from zero to (T_long-T_short)/2. Relative to the shorter curve
        # each residual therefore lies in [-lag, travel - common].
        common = min(a.duration, b.duration) / 2
        ax, ay, first = a.residual(common)
        bx, by, second = b.residual(common)
        if not overlap(first, second, margin + common*hypot(ax-bx, ay-by)):
            return True

    # A finer clock cannot resolve uncertainty about brake onset and tick
    # length. For short intervals refine the swept geometry instead, covering
    # the Cartesian product of both possible arc ranges. Never zip their
    # halves together: the cars need not progress at the same rate.
    horizon = max(a.duration, b.duration) + REACTION_S + HEARTBEAT_S
    pending = [(0., horizon, 0, None)]
    # Bound work per pair independently of stopping time. Neither exhausting
    # the budget nor reaching the depth limit certifies an unresolved sweep.
    for _ in range(256):
        start, end, depth, arcs = pending.pop()
        (u, v), (x, y) = arcs or (a.span(start, end), b.span(start, end))
        if not overlap(a.box(u, v), b.box(x, y), margin):
            if not pending:
                return True
            continue
        if depth == 18:
            return False
        if arcs is None and not parked and end - start > REACTION_S / 4:
            mid = (start + end) / 2
            pending.extend(((mid, end, depth+1, None), (start, mid, depth+1, None)))
            continue
        if (v-u) * a.corner_speed >= (y-x) * b.corner_speed:
            mid = (u+v) / 2
            left, right = ((u, mid), (x, y)), ((mid, v), (x, y))
        else:
            mid = (x+y) / 2
            left, right = ((u, v), (x, mid)), ((u, v), (mid, y))
        pending.extend(((start, end, depth+1, right), (start, end, depth+1, left)))
    return False


def check_peer_braking(states, margin):
    """Raise ValueError unless every pair can stop clear of the closed margin.

    states maps vehicle names to (model, drive-base Pose, actual Twist) after
    the proposed tick. Stopped vehicles remain obstacles for the entire stop.
    """
    if not isfinite(margin) or margin < 0:
        raise ValueError('invalid peer braking margin')
    stops = {name: _Stop(name, *state) for name, state in states.items()}
    for left, right in combinations(stops, 2):
        if not _separate(stops[left], stops[right], margin + 1e-9):
            raise ValueError(f'blocked peer braking sweep: {left} / {right}')
