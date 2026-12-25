"""Select Nav2 constraints from a short section of the path and live scan."""
from math import atan2, cos, hypot, isfinite, radians, sin

from vehicle_core.model import wrap
from vehicle_core.perception import ANGLES


def path_preview(points, pose, horizon):
    """Compare two path chords in metres, independent of initial body yaw."""
    if len(points) < 2:
        return None, 0.
    # Project onto a segment, including when the planner returns sparse points.
    best = float('inf')
    for i, ((x, y), (u, v)) in enumerate(zip(points, points[1:])):
        dx, dy = u-x, v-y
        length2 = dx*dx + dy*dy
        if length2 < 1e-12:
            continue
        t = min(1., max(0., ((pose.x-x)*dx + (pose.y-y)*dy)/length2))
        a, b = x+t*dx, y+t*dy
        distance = (pose.x-a)**2 + (pose.y-b)**2
        if distance < best:
            best, start, index = distance, (a, b), i+1
    if best > .75**2:
        return None, 0.
    # Smooth individual grid steps. Compare tangents over ~35 cm, including
    # bends which straighten out again before the end of the preview.
    x, y = start
    anchor = start
    headings = []
    remaining = horizon
    for u, v in points[index:]:
        length = hypot(u-x, v-y)
        if length < 1e-6:
            continue
        while length > 1e-6 and remaining > 1e-6:
            step = min(.1, remaining, length)
            x, y = x + (u-x)*step/length, y + (v-y)*step/length
            length -= step
            remaining -= step
            dx, dy = x-anchor[0], y-anchor[1]
            if hypot(dx, dy) >= .34:
                headings.append(atan2(dy, dx))
                anchor = x, y
        if remaining <= 1e-6:
            break
    if hypot(x-anchor[0], y-anchor[1]) >= .20:
        headings.append(atan2(y-anchor[1], x-anchor[0]))
    if not headings:
        return None, 0.
    return headings[0], max(abs(wrap(h-headings[0])) for h in headings)


def corridor_gap(model, ranges, angle):
    """Laser clearance in the direction of the route, not the side wall facing the nose."""
    c, s = cos(angle), sin(angle)
    corners = [(x-model.center_x,y-model.center_y) for x,y in model.footprint]
    front = max(c*x+s*y for x,y in corners)
    across = [c*y-s*x for x,y in corners]
    lo, hi = min(across), max(across)
    gap = float('inf')
    for r, bearing in zip(ranges, ANGLES):
        if not isfinite(r):
            continue
        along = r*cos(bearing-angle)
        if along > 0 and lo <= r*sin(bearing-angle) <= hi:
            gap = min(gap, along-front)
    return gap


class TravelSelector:
    """A selection is a request to Nav2, never a direct velocity override."""
    def __init__(self):
        self.path = ()
        self.plan_stamp = -1
        self.last_trigger = -1
        self.controller = 'FollowPath'
        self.reason = 'start'
        self.limit = float('inf')
        self.updated = -1
        self.turn_horizon = 0.

    def bound(self, command):
        # Keep the controller's curvature, including lateral and reversing manoeuvres.
        if command.speed > self.limit:
            return command.scale(self.limit/command.speed)
        return command

    def plan(self, stamp, points):
        if stamp >= self.plan_stamp:
            self.plan_stamp = stamp
            self.path = tuple(points) if all(isfinite(x) and isfinite(y) for x,y in points) else ()

    def update(self, stamp, pose, speed, model, ranges):
        if stamp < self.updated:
            return self.controller
        dt = min(.25,(stamp-self.updated)/1e9) if self.updated>=0 else 0.
        self.updated = stamp
        speed = max(0., speed)
        # Preview increases with stopping distance. The collision monitor and
        # physical sweep checks remain independent of this preference.
        braking = speed**2 / (2*model.linear_accel)
        horizon = min(2.5, 1.0 + braking)
        # Slowing into a bend must not make the same bend disappear from view.
        horizon = max(horizon, self.turn_horizon)
        heading, bend = (path_preview(self.path, pose, horizon)
                         if 0 <= stamp-self.plan_stamp <= 2_000_000_000 else (None, 0.))
        gap = corridor_gap(model, ranges, heading-pose.yaw if heading is not None else 0.)
        obstructed = gap <= .45 + .25*speed + braking
        # Slow before the turn. Never suppress yaw-only corrections or force a
        # forward command when the planner needs to back away from an obstacle.
        from math import sqrt
        target = max(model.forward,model.reverse,model.lateral)
        if bend >= radians(12):
            target = min(target,sqrt(model.linear_accel*.35/max(bend,.01)))
        if obstructed:
            target = min(target,max(.12,sqrt(2*model.linear_accel*max(0.,gap-.12))))
        self.limit = min(target,self.limit+dt*model.linear_accel)
        # Enter at the turn threshold, leave only below the slowdown threshold.
        turning = bend >= radians(12 if self.controller == 'Maneuver' else 25)
        if turning:
            self.turn_horizon = horizon
        if obstructed or turning:
            if self.controller != 'Maneuver':
                self.reason = 'obstacle' if obstructed else 'bend'
            self.last_trigger = stamp
            self.controller = 'Maneuver'
        elif self.controller == 'Maneuver' and stamp-self.last_trigger >= 600_000_000:
            self.controller = 'FollowPath'
            self.turn_horizon = 0.
            self.reason = 'clear'
        return self.controller
