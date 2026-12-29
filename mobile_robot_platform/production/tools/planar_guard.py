"""Continuous static-footprint checks for map-backed GT navigation."""
from math import atan2, ceil, dist, hypot, pi

from tools.planar_field import HEARTBEAT_S
from vehicle_core.drive import increment, motion_step
from vehicle_core.model import Pose, STOP, Twist, wrap


REACTION_S = .05


def corner_radius(field):
    return max(hypot(abs(x) + field.margin, abs(y) + field.margin)
               for x, y in field.model.footprint)


def swept_free(field, start, velocity, seconds, radius, depth=0):
    """Enclose the entire constant-twist arc, including both end poses.

    In the midpoint frame sweep the padded box along its tangent segment.
    For either half-arc the corner rotation is bounded by r*angle, and
    integrating the velocity deviation adds at most speed*time*angle/2.
    Refine uncertain intervals only. Never accept unresolved contact.
    """
    half = seconds / 2
    middle = increment(start, velocity, half)
    angle = abs(velocity.w) * half
    extra = (radius + velocity.speed * half / 2) * angle
    model = field.model
    if field.map.footprint_free(model.center(middle), model, field.margin + extra,
                                longitudinal=velocity.v * half, lateral=velocity.vy * half):
        return True
    if extra < 1e-6 or depth >= 12 or not field.pose_free(middle):
        return False
    return (swept_free(field, start, velocity, half, radius, depth+1)
            and swept_free(field, middle, velocity, half, radius, depth+1))


def lateral_approach_free(field, start, goal):
    """Check the translation at the current yaw and the subsequent pivot."""
    radius = corner_radius(field)
    delta = start.inverse().compose(goal)
    return (swept_free(field, start, Twist(delta.x, vy=delta.y), 1., radius)
            and swept_free(field, Pose(goal.x, goal.y, start.yaw),
                           Twist(w=wrap(goal.yaw-start.yaw)), 1., radius))


def braking_arc(model, twist):
    """Equivalent constant-twist time enclosing the acceleration-limited stop.

    limited_twist scales every component together under STOP. The integral
    is half the time to zero. Steering uses right-end velocities (shorter).
    Midpoint integration may overrun on the last partial tick by at most
    half a tick, including when that tick starts at a tiny speed.
    """
    duration = max(twist.speed / model.linear_accel, abs(twist.w) / model.angular_accel)
    if model.steering or not duration:
        return duration / 2
    # If r seconds remain at the beginning of the last tick h, the
    # trapezoid's excess area is r*(h-r)/(2*duration), with h <= heartbeat.
    r = min(duration, HEARTBEAT_S / 2)
    return duration / 2 + r*(HEARTBEAT_S-r)/(2*duration)


class NavigationGuard:
    def __init__(self, field):
        self.field = field
        self.radius = corner_radius(field)
        self.stats = dict(version=2, checks=0, limited=0, brakes=0, held=0, first=None,
                          reaction_s=REACTION_S)

    def safe(self, before, current, dt, step):
        after, new, _ = step
        model = self.field.model
        motion = new.twist if model.steering else Twist.from_vector(
            tuple((a+b)/2 for a, b in zip(current.twist.vector, new.twist.vector, strict=True)))
        if motion != STOP and not swept_free(self.field, before, motion, dt, self.radius):
            return False
        if new.twist == STOP:
            return True
        duration = braking_arc(model, new.twist)
        return swept_free(self.field, after, new.twist, duration, self.radius)

    def step(self, before, current, demand, dt):
        model = self.field.model
        self.stats['checks'] += 1
        direct = motion_step(model, before, current, demand, dt)
        if current.twist == demand == STOP:
            return direct
        # Check both braking immediately after this tick and holding the
        # request for another control period, including ongoing acceleration.
        rejected = None
        # A coupled speed scale can suppress the requested turn forever at a
        # bend. Once translation has stopped, try just the controller's yaw
        # command before holding still. Never invent a turn or change its sign.
        # Fixed-axis omni wheels can pivot too, even when the rejected
        # translation was purely lateral. Do not switch steering targets.
        pivot = (not model.steering and not current.twist.speed and demand.speed and demand.w)
        scales = (1., .5, .25, .125) if demand != STOP else ()
        # At an inside corner uniform scaling can pin an omni chassis even
        # though one requested component still moves along the free edge.
        # Only drop components. Never reverse or introduce a steering target.
        axes = ()
        if model.holonomic and not model.steering and demand.v and demand.vy:
            # Once moving along the free axis we may keep it, but must
            # brake before switching axes. Never override a requested stop.
            if current.twist.speed == 0.:
                axes = tuple(sorted((Twist(demand.v), Twist(vy=demand.vy)),
                                    key=lambda value: -value.speed))
            elif not current.twist.vy and current.twist.v*demand.v > 0.:
                axes = (Twist(demand.v),)
            elif not current.twist.v and current.twist.vy*demand.vy > 0.:
                axes = (Twist(vy=demand.vy),)
        for scale in scales + ((None,) if pivot else ()) + axes + (0.,):
            slide = isinstance(scale, Twist)
            cmd = scale if slide else Twist(w=demand.w) if scale is None else demand.scale(scale)
            trial = direct if cmd == demand else motion_step(model, before, current, cmd, dt)
            if trial == rejected:
                continue
            if not self.safe(before, current, dt, trial):
                rejected = trial
                continue
            after, new, _ = trial
            if scale != 0.:
                held = motion_step(model, after, new, cmd, REACTION_S)
                if not self.safe(after, new, REACTION_S, held):
                    continue
            if scale != 1. and demand != STOP:
                self.stats['limited'] += 1
                if scale is None:
                    self.stats['pivot_steps'] = self.stats.get('pivot_steps', 0) + 1
                if slide:
                    self.stats['axis_steps'] = self.stats.get('axis_steps', 0) + 1
                if scale == 0.:
                    self.stats['held' if current.twist == STOP else 'brakes'] += 1
                if not self.stats['first']:
                    self.stats['first'] = dict(base=[before.x, before.y, before.yaw],
                                               twist=current.twist.vector, request=demand.vector,
                                               dt=dt, scale=0. if slide else scale or 0., pivot=scale is None,
                                               axis=cmd.vector if slide else None)
            return trial
        self.stats['blocked'] = [before.x, before.y, before.yaw]
        raise RuntimeError('预测制动扫掠无法保证静态净距，已中止本步')


def _heading(a, b):
    return atan2(b[1]-a[1], b[0]-a[0])


def _line(a, b, spacing):
    n = ceil(dist(a, b)/spacing)
    return [[a[0]+(b[0]-a[0])*i/n, a[1]+(b[1]-a[1])*i/n] for i in range(1, n)] + [list(b)]


def approach_path(field, points, lookahead):
    """Reconnect an unsafe 2-D final turn to the unchanged axle goal.

    Only for forward point tracking. Check both turns and both straights
    before sending the changed path. Live tracking still needs its own guard.
    """
    goal = Pose(*field.goal)
    end = points[-1]
    cell = field.map.resolution
    if dist(end, field.goal[:2]) > 1e-8 or field.entry or field.station or field.direction:
        return
    radius = corner_radius(field)

    def turn(xy, a, b):
        return swept_free(field, Pose(*xy, a), Twist(w=wrap(b-a)), 1., radius)

    def straight(a, b, heading):
        return swept_free(field, Pose(*a, heading), Twist(v=1.), dist(a, b), radius)

    # Check both the incoming chord and each actual turn in the final cell.
    # A short NavFn hook can put the last sample behind the vehicle even
    # when the averaged heading has room to turn.
    prior = next((i for i in range(len(points)-2, -1, -1) if dist(points[i], end) >= cell), None)
    if prior is None:
        return
    safe = turn(end, _heading(points[prior], end), goal.yaw)
    outgoing = goal.yaw
    for i in range(len(points)-2, prior-1, -1):
        a, b = points[i], points[i+1]
        if not safe:
            break
        if dist(a, b) < 1e-9:
            continue
        incoming = _heading(a, b)
        safe = straight(a, b, incoming) and turn(b, incoming, outgoing)
        outgoing = incoming
    if safe:
        return
    # Search a local, vehicle-sized suffix. Prefer small steering changes
    # and retain as much of the original route as possible.
    length = field.model.envelope[2] - field.model.envelope[0]
    anchors = []
    arc = last = 0.
    for i in range(len(points)-2, 0, -1):
        arc += dist(points[i], points[i+1])
        if arc > 2*length:
            break
        if arc - last >= cell and dist(points[i-1], points[i]) > 1e-8:
            anchors.append((i, arc, _heading(points[i-1], points[i])))
            last = arc
    desired = min(length, max(cell, lookahead))
    for fraction in (1., .5, .25, .125):
        run = desired*fraction
        gate = goal.compose(Pose(-run, 0., 0.))
        join = [gate.x, gate.y]
        if not straight(join, end, goal.yaw):
            continue
        choices = []
        for i, arc, incoming in anchors:
            anchor = points[i]
            angle = _heading(anchor, join)
            a, b = abs(wrap(incoming-angle)), abs(wrap(angle-goal.yaw))
            if max(a,b) >= pi/2 or dist(anchor, join) < cell or dist(anchor, join)+run > arc+cell:
                continue
            choices.append((max(a,b), arc, i, incoming, angle))
        for _, _, i, incoming, angle in sorted(choices)[:12]:
            anchor = points[i]
            if (turn(anchor, incoming, angle) and straight(anchor, join, angle)
                    and turn(join, angle, goal.yaw)):
                tail = _line(anchor, join, cell/2) + _line(join, end, cell/2)
                evidence = dict(index=i, original_tail=points[i:], run_in_m=run,
                                join=join, incoming_rad=incoming, approach_rad=angle)
                return tail, evidence
