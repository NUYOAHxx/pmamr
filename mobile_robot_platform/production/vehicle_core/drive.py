"""Acceleration-limited, collision-checked kinematic actuation for all vehicle models."""
from dataclasses import dataclass, replace
from math import atan2, ceil, cos, hypot, pi, sin, sqrt

from vehicle_core.model import Pose, STOP, Twist, clamp, wrap

# Numerical stop bands about zero error at the control origin. Acceptance
# is independently recomputed at the geometric centre in evaluation/verify.py.
FINE_XY_M = 1e-5
FINE_YAW_RAD = pi / 18000


@dataclass(frozen=True)
class Actuation:
    twist: Twist
    rates: tuple
    steers: tuple
    mode: str
    # Only a steering reference while stationary, never a queued drive command.
    aim: Twist = STOP

    @classmethod
    def stopped(cls, model):
        zeros = (0.0,) * len(model.wheels)
        return cls(STOP, zeros, zeros, 'stopped')

    def lock(self):
        return replace(self, twist=STOP, rates=(0.0,) * len(self.rates), mode='locked', aim=STOP)


def limited_twist(old, demanded, model, dt):
    dv = Twist.from_vector(tuple(want - have for want, have in zip(demanded.vector, old.vector, strict=True)))
    factor = min(1.0, model.linear_accel * dt / dv.speed if dv.speed else 1.0,
                 model.angular_accel * dt / abs(dv.w) if dv.w else 1.0)
    if factor == 1.0:
        return demanded
    return Twist.from_vector(tuple(value + factor * change for value, change in zip(old.vector, dv.vector, strict=True)))


def contacts(model, twist):
    return [(twist.v - wheel.y * twist.w, twist.vy + wheel.x * twist.w) for wheel in model.wheels]


def saturated(model, twist):
    if model.steering:
        rates = [hypot(vx, vy) / wheel.radius for wheel, (vx, vy) in zip(model.wheels, contacts(model, twist), strict=True)]
    else:
        rates = model.wheel_rates(twist)
    factor = min([1.0] + [wheel.max_rad_s / abs(rate) for wheel, rate in zip(model.wheels, rates, strict=True) if rate])
    return twist.scale(factor)


def target_heading(wheel, old, vx, vy):
    speed = hypot(vx, vy)
    if speed < 1e-12:
        return (old, 0.0)
    axis = atan2(vy, vx) - wheel.yaw
    solutions = [(clamp(axis + turn * pi, wheel.steer_min, wheel.steer_max),
                  speed * (1 if turn % 2 == 0 else -1)) for turn in range(-3, 4)
                 if wheel.steer_min - 1e-12 <= axis + turn * pi <= wheel.steer_max + 1e-12]
    return min(solutions, key=lambda option: (abs(option[0] - old), option[1] < 0)) if solutions else None


def steer_targets(model, twist, steers):
    return [target_heading(wheel, old, vx, vy)
            for wheel, old, (vx, vy) in zip(model.wheels, steers, contacts(model, twist), strict=True)]


def aligned(model, twist, options, mode):
    return Actuation(twist, tuple(speed * wheel.motor_sign / wheel.radius
                                  for wheel, (_, speed) in zip(model.wheels, options, strict=True)),
                     tuple(angle for angle, _ in options), mode)


def nearby_motion(model, old, new, angle):
    # Compare directed contact velocities, not just body heading: yaw can
    # reverse one wheel even when the translational demand barely changes.
    for (x, y), (u, v) in zip(contacts(model, old), contacts(model, new), strict=True):
        if x*u + y*v <= cos(angle) * hypot(x, y) * hypot(u, v):
            return False
    return True


def rolling_step(model, actual, step, dt):
    # Both wheels must describe ONE rigid-body twist. Interpolate in body
    # velocity space, not joint space. The segment preserves acceleration,
    # wheel speed and body speed bounds because both endpoints satisfy them.
    options = steer_targets(model, step, actual.steers)
    if all(target and abs(target[0]-angle) <= wheel.steer_rate*dt + 1e-12
           for wheel, angle, target in zip(model.wheels, actual.steers, options, strict=True)):
        return aligned(model, step, options, 'stopped' if step == STOP else 'tracking')
    return None


def steering_fraction(model, actual, desired, step, dt):
    # Restrict rolling corrections to nearby directions on the same steering
    # branch. Intersect each contact velocity segment with its reachable cone.
    if not nearby_motion(model, actual.twist, desired, pi/12):
        return 0.
    targets = steer_targets(model, desired, actual.steers)
    fraction = 1.
    for wheel, old, angle, target, new in zip(model.wheels, contacts(model, actual.twist),
                                              actual.steers, targets, contacts(model, step), strict=True):
        if not target or abs(target[0]-angle) > pi/12:
            return 0.
        delta = abs(atan2(old[0]*new[1] - old[1]*new[0], old[0]*new[0] + old[1]*new[1]))
        limit = wheel.steer_rate * dt
        if delta > limit:
            # Signed distances of the endpoints to the limiting ray.
            inside = hypot(*old) * sin(limit)
            outside = hypot(*new) * sin(delta-limit)
            fraction = min(fraction, inside / (inside + outside))
    return fraction


def steer_actuate(model, actual, desired, dt):
    if desired == STOP or actual.twist != STOP:
        step = limited_twist(actual.twist, desired, model, dt)
        result = rolling_step(model, actual, step, dt)
        if result:
            return result
        fraction = steering_fraction(model, actual, desired, step, dt)
        if 0 < fraction < 1:
            candidate = Twist.from_vector(tuple(a + fraction*(b-a) for a,b in zip(actual.twist.vector, step.vector, strict=True)))
            result = rolling_step(model, actual, candidate, dt)
            if result:
                return result
        # The new twist cannot be executed from these joint angles this tick.
        # Retain the previous feasible directions while decelerating to rest.
        brake = limited_twist(actual.twist, STOP, model, dt)
        factor = (brake.speed / actual.twist.speed if actual.twist.speed else brake.w / actual.twist.w)
        return Actuation(brake, tuple(rate * factor for rate in actual.rates), actual.steers, 'braking_for_steer')

    options = steer_targets(model, desired, actual.steers)
    if any(target is None for target in options):
        return replace(actual, mode='unreachable', aim=STOP)
    # Finish a nearly identical alignment instead of chasing every new sample.
    # Scale the launch against the LIVE command; never resurrect a stopped or
    # reversed axis. STOP above discards the reference even while aligning.
    if actual.aim != STOP and nearby_motion(model, actual.aim, desired, pi/30):
        ratios = [b/a for a,b in zip(actual.aim.vector, desired.vector, strict=True) if a]
        if min(ratios) > 0:
            desired = actual.aim.scale(min(1., min(ratios)))
            options = steer_targets(model, desired, actual.steers)
    if any(abs(target[0] - angle) > wheel.steer_rate * dt + 1e-12
           for wheel, angle, target in zip(model.wheels, actual.steers, options, strict=True)):
        angles = tuple(angle + clamp(target[0] - angle, -wheel.steer_rate * dt, wheel.steer_rate * dt)
                       for wheel, angle, target in zip(model.wheels, actual.steers, options, strict=True))
        return replace(actual, steers=angles, mode='aligning', aim=desired)
    # Complete the steer step with zero drive; move only on the next, aligned tick.
    if any(abs(option[0] - angle) > 1e-12 for option, angle in zip(options, actual.steers, strict=True)):
        return replace(actual, steers=tuple(option[0] for option in options), mode='aligning', aim=desired)
    step = limited_twist(STOP, desired, model, dt)
    return aligned(model, step, steer_targets(model, step, actual.steers), 'tracking')


def actuate(model, actual, demand, dt):
    if not 0 < dt < float('inf'):
        raise ValueError('actuation requires positive elapsed simulation time')
    if len(actual.rates) != len(model.wheels) or len(actual.steers) != len(model.wheels):
        raise ValueError('wheel state count does not match the vehicle')
    desired = saturated(model, model.twist(demand.components()))
    if model.steering:
        return steer_actuate(model, actual, desired, dt)
    step = limited_twist(actual.twist, desired, model, dt)
    return Actuation(step, model.wheel_rates(step), actual.steers, 'stopped' if step == STOP else 'tracking')


def increment(pose, velocity, dt):
    half = velocity.w * dt / 2
    scale = dt * (sin(half) / half if half else 1.0)
    dx = (velocity.v * cos(half) - velocity.vy * sin(half)) * scale
    dy = (velocity.v * sin(half) + velocity.vy * cos(half)) * scale
    return pose.compose(Pose(dx, dy, velocity.w * dt))


def measured_drive(model, rates, steers):
    """Common feedback contract, including fixed-wheel and steerable inverse odometry."""
    from math import isfinite
    if not all(isfinite(x) for x in (*rates,*steers)):
        raise ValueError("invalid measured wheel state")
    return model.forward_map(rates,steers)


def motion_step(model, pose, current, demand, dt):
    next_state = actuate(model, current, demand, dt)
    if model.steering:
        # Use the feasible wheel/joint twist for this discrete tick: a midpoint
        # of two different steer configurations can be infeasible for both.
        motion = next_state.twist
    else:
        motion = Twist.from_vector(tuple((a + b) / 2 for a, b in zip(current.twist.vector, next_state.twist.vector, strict=True)))
    pose_after = increment(pose, motion, dt) if motion != STOP else pose
    radius = max(hypot(x, y) for x, y in model.footprint)
    envelope = dt * (max(current.twist.speed, next_state.twist.speed)
                     + radius * max(abs(current.twist.w), abs(next_state.twist.w)))
    return pose_after, next_state, envelope


def checked_step(model, pose, current, demand, dt, sweep_hits):
    candidate, next_state, envelope = motion_step(model, pose, current, demand, dt)
    hits = sweep_hits(pose, envelope) if envelope else []
    return (pose, current.lock(), hits) if hits else (candidate, next_state, hits)


def measured_twist(before, after, dt):
    if not dt:
        return STOP
    angle = wrap(after.yaw - before.yaw)
    half = angle / 2
    middle = before.yaw + half
    dx, dy = after.x - before.x, after.y - before.y
    scale = (sin(half) / half if half else 1.) * dt
    return Twist((cos(middle) * dx + sin(middle) * dy) / scale, angle / dt,
                 (-sin(middle) * dx + cos(middle) * dy) / scale)


class PrecisionApproach:
    """One instance per fine phase. All poses are drive-base poses, not centres."""
    def __init__(self, model, goal, *, gate, station=False, allow_side=True, pose_free=None, free_pivot=False):
        # A point-axis pivot is selected in open space. It still needs the
        # tighter gate tolerance, but an equipment dock's fixed backoff could
        # drive past a reverse insertion target and into the wall behind it.
        if free_pivot and (station or not gate or pose_free is None):
            raise ValueError('a free pivot requires a mapped non-station gate')
        self.free_pivot = free_pivot
        self.pose_free = pose_free
        self.allow_side = allow_side
        self.model, self.goal, self.gate = model, goal, gate
        self.station = station
        self.leg = 'start'
        self.heading = 0.
        self.back = 0.
        self.run_in = .04

    def command(self, pose, actual, *, finishing=False):
        if self.model.holonomic and self.allow_side:
            return fine_command(self.model, pose, self.goal, actual, finishing=finishing and not self.gate,
                                gate=self.gate)
        # In goal coordinates +X is the docking direction. Don't pivot towards
        # a tiny lateral residual at the machine face. Leave room for a short
        # diagonal leg, then finish parallel to X. The normal sweeps and stop
        # prediction still apply to every leg, including reverse motion.
        rel = self.goal.inverse().compose(pose)
        if self.leg == 'start':
            # If navigation itself converged, hold without initiating a new leg.
            # Require both reference points inside the existing numerical band.
            if (actual == STOP and hypot(rel.x,rel.y) <= FINE_XY_M and
                    abs(rel.yaw) <= (GATE_YAW_RAD if self.gate else FINE_YAW_RAD)):
                current, target = self.model.center(pose), self.model.center(self.goal)
                if hypot(current.x-target.x,current.y-target.y) <= FINE_XY_M:
                    return STOP, True
            if actual != STOP:
                return STOP, False
            if abs(rel.y) <= FINE_XY_M / 2:
                self.leg = 'straight'
            elif self._point_goal():
                self._point_approach(rel)
            else:
                # Reserve room to straighten the front corner before the last
                # leg. Use the actual axle-relative envelope, including cargo.
                span = clamp(14 * abs(rel.y), .03, .13)
                front = max(x for x, _ in self.model.footprint)
                width = max(abs(y) for _, y in self.model.footprint)
                angle = min(atan2(abs(rel.y), span), atan2(width, front))
                swing = width*sin(angle) + front*(cos(angle)-1)
                self.run_in = clamp(swing + .005, .04, .12)
                self.back = self.run_in + span
                # Shorten the diagonal only if its actual corner sweep still
                # fits behind the reserved straight-in distance. Do not pivot
                # at the target to compensate for an oblique approach.
                available = -rel.x - self.run_in
                turn = atan2(abs(rel.y), available)
                fits = (turn <= atan2(width, front) and
                        width*sin(turn) + front*(cos(turn)-1) + .005 <= self.run_in)
                self.leg = 'diagonal' if -rel.x >= self.back or fits else 'back'
                if self.station and self.model.name == 'differential' and self.pose_free is not None:
                    self._check_station_approach(rel, span)
        if self.leg == 'blocked':
            return STOP, False
        if self.leg == 'offset':
            # Move along the measured arrival heading before attempting a turn.
            dx, dy = self.setup.x-rel.x, self.setup.y-rel.y
            remaining = dx*cos(self.setup.yaw) + dy*sin(self.setup.yaw)
            cmd = self._line(rel, actual, self.setup.yaw, remaining)
            if cmd != STOP or actual != STOP:
                return cmd, False
            self.leg = 'diagonal'
        if self.leg == 'back':
            if (abs(rel.x + self.back) if self._point_goal() else rel.x + self.back) > .00001:
                return self._line(rel, actual, 0., -self.back-rel.x), False
            if actual != STOP:
                return STOP, False
            self.leg = 'diagonal'
        if self.leg in ('diagonal', 'reverse_diagonal'):
            self.heading = atan2(-rel.y, -self.run_in-rel.x)
            reverse = self.leg == 'reverse_diagonal' or (self._point_goal() and rel.x > -self.run_in)
            self.direction = -1 if reverse else 1
            if self.direction < 0:
                self.heading = wrap(self.heading + pi)
            self.leg = 'cross'
        if self.leg == 'cross':
            along = (-self.run_in-rel.x)*cos(self.heading) - rel.y*sin(self.heading)
            if self.direction * along > (FINE_XY_M / 2 if self._point_goal() else .00001):
                return self._line(rel, actual, self.heading, along), False
            if actual != STOP:
                return STOP, False
            self.leg = 'straight'
        command = self._line(rel, actual, 0., -rel.x)
        if command == STOP and actual == STOP:
            current, target = self.model.center(pose), self.model.center(self.goal)
            if (hypot(rel.x, rel.y) <= FINE_XY_M and
                    hypot(current.x-target.x, current.y-target.y) <= FINE_XY_M):
                return STOP, True
            # A delayed sample may have left cross-track error. Recompute
            # from GT at rest, never try to turn sideways at the goal.
            self.leg = 'start'
        return command, False

    def _check_station_approach(self, rel, span):
        setup = Pose(-self.back, rel.y, 0.) if self.leg == 'back' else rel
        if self._point_clear(rel, setup, -self.run_in):
            return
        run_in = max(self.run_in, span - rel.x)
        if self.model.reverse > 0 and self._point_clear(rel, rel, -run_in):
            self.run_in = run_in
            self.leg = 'reverse_diagonal'
        else:
            self.leg = 'blocked'

    def _point_approach(self, rel):
        # A free point has no insertion axis. Compare a direct approach with
        # short axial setups in either direction, including both turns.
        speed = self.model.fine_speed
        turn = min(.35, self.model.yaw_rate)
        span = sqrt(abs(rel.y) * speed / turn)
        def duration(x):
            angle = atan2(-rel.y, -x)
            if x > 0:
                angle = wrap(angle + pi)
            setup = abs(x - rel.x) / speed
            rotation = (abs(wrap(angle-rel.yaw)) if x == rel.x else abs(rel.yaw)+abs(angle))
            return setup + hypot(x, rel.y) / speed + (rotation + abs(angle)) / turn
        candidates = [rel.x, -span, span]
        if self.pose_free:
            # Longer setups reduce corner sweep. Test both directions before moving.
            candidates.extend(sign * factor * span for factor in (1.5, 2., 3.) for sign in (-1, 1))
        for x in sorted(candidates, key=duration):
            setup = rel if x == rel.x else Pose(x, rel.y, 0.)
            if self.pose_free is None or self._point_clear(rel, setup):
                if (self.pose_free and not self.gate and self.model.reverse > 0
                        and self._closer_diagonal(rel, setup)):
                    return
                self.run_in = 0.
                self.back = -x
                self.leg = 'back' if x != rel.x else 'diagonal'
                return
        # Close to a wall the first or last pivot can be blocked. Try changing
        # just one end of the diagonal, retaining the measured arrival heading
        # for the first leg or the requested heading for the last leg. Only the
        # map-backed point rehearsal can certify a sweep. Never guess at a gate.
        if self.pose_free and self.model.reverse > 0:
            for step in range(1, 13):
                for distance in (-.025*step, .025*step):
                    for first in (True, False):
                        setup = rel.compose(Pose(distance, 0., 0.)) if first else rel
                        end_x = 0. if first else distance
                        if not self._point_clear(rel, setup, end_x):
                            continue
                        self.setup = setup
                        self.run_in = -end_x
                        self.leg = 'offset' if first else 'diagonal'
                        return
        self.leg = 'blocked'

    def _closer_diagonal(self, rel, setup):
        """Limit the swing of an offset body centre during a point correction.

        A direct move to the axle goal can swing the centre farther away
        than its original error. Compare short final straight segments within
        that error budget. Keep the direct manoeuvre if it already fits.
        """
        target = self.model.center(Pose(0., 0., 0.))
        def distance(p):
            center = self.model.center(p)
            return hypot(center.x-target.x, center.y-target.y)
        budget = distance(rel)
        if budget < FINE_XY_M:
            return False
        def peak(start, end_x):
            yaw = atan2(-start.y, end_x-start.x)
            if start.x > end_x:
                yaw = wrap(yaw+pi)
            return max(distance(start), distance(Pose(start.x, start.y, yaw)),
                       distance(Pose(end_x, 0., yaw)), abs(end_x))
        if peak(setup, 0.) <= budget + FINE_XY_M:
            return False
        options = [sign*budget*i/16 for sign in (-1, 1) for i in range(1, 17)]
        for end in sorted(options, key=lambda e: peak(rel, e)):
            if peak(rel, end) > budget + FINE_XY_M:
                break
            if self._point_clear(rel, rel, end):
                self.run_in = -end
                self.leg = 'diagonal'
                return True
        return False

    def _point_clear(self, rel, setup, end_x=0.):
        yaw = atan2(-setup.y, end_x-setup.x)
        if setup.x > end_x:
            yaw = wrap(yaw + pi)
        legs = []
        if setup != rel:
            if setup.yaw != rel.yaw:
                legs.append(Pose(rel.x, rel.y, setup.yaw))
            legs.append(setup)
        legs.extend((Pose(setup.x, setup.y, yaw), Pose(end_x, 0., yaw), Pose(end_x, 0., 0.)))
        if end_x:
            legs.append(Pose(0., 0., 0.))
        radius = max(hypot(px, py) for px, py in self.model.footprint)
        # Limit the distance travelled by any corner between samples to 2 mm.
        # Execution still checks the actual footprint after every actuator step.
        for end in legs:
            dx, dy, angle = end.x-rel.x, end.y-rel.y, wrap(end.yaw-rel.yaw)
            count = max(1, ceil((hypot(dx, dy) + radius*abs(angle)) / .002))
            for i in range(1, count+1):
                t = i/count
                base = self.goal.compose(Pose(rel.x+t*dx, rel.y+t*dy, rel.yaw+t*angle))
                if not self.pose_free(base):
                    return False
            rel = end
        return True

    def _point_goal(self):
        return self.model.name == 'differential' and not self.station and (not self.gate or self.free_pivot)

    def _approach_rate(self, error, acceleration, limit):
        # Free differential point goals can brake along each leg. Keep the
        # conservative station/gate profile and the same actuator speed caps.
        if self._point_goal():
            return min(limit, 14 * abs(error), sqrt(1.5 * acceleration * abs(error)))
        return min(limit, 3 * abs(error))

    def _line(self, rel, actual, heading, remaining):
        angle = wrap(heading-rel.yaw)
        # Yaw error moves the centre by at most offset * abs(angle).
        offset = hypot(self.model.center_x, self.model.center_y)
        angular_band = min(.00004, FINE_XY_M / (4*offset)) if offset else .00004
        if self.gate:
            angular_band = min(angular_band, GATE_YAW_RAD)
        if abs(angle) > angular_band:
            if actual.speed:
                return STOP
            limit = min(.35, self.model.yaw_rate)
            rate = self._approach_rate(angle, self.model.angular_accel, limit)
            return Twist(w=rate if angle > 0 else -rate)
        if actual.w or abs(remaining) <= FINE_XY_M / 2:
            return STOP
        speed = min(self.model.fine_speed, sqrt(2*self.model.linear_accel*abs(remaining)))
        rate = self._approach_rate(remaining, self.model.linear_accel, speed)
        return Twist(v=min(rate, self.model.forward) if remaining > 0 else -min(rate, self.model.reverse))


# A 600 mm insertion at slope 2 can magnify a 0.01 degree residual to 234 µm.
# Reserve a quarter of the final XY budget for yaw over the longest stroke.
GATE_YAW_RAD = FINE_XY_M / (4 * hypot(.6, 1.2))


def fine_command(model, pose, goal, actual, *, finishing=False, gate=False):
    """Convert fresh raw-GT error to executable commands, without teleporting the body."""
    dx, dy = goal.x - pose.x, goal.y - pose.y
    distance = hypot(dx, dy)
    # Reserve part of the centre error for pivoting about an offset axle.
    offset = hypot(model.center_x, model.center_y)
    xy_band = FINE_XY_M / 2 if offset else FINE_XY_M
    yaw_band = min(FINE_YAW_RAD, xy_band/offset) if offset else FINE_YAW_RAD
    if gate:
        xy_band = min(xy_band, FINE_XY_M / 4)
        yaw_band = min(yaw_band, GATE_YAW_RAD)
    if distance <= xy_band:
        if actual.speed > 0.0:
            return STOP, False
        heading = wrap(goal.yaw - pose.yaw)
        if abs(heading) <= yaw_band:
            return STOP, actual == STOP
        turn = min(.35, model.yaw_rate)
        command = Twist(w=clamp(2.0 * heading, -turn, turn))
        if model.holonomic and not model.steering:
            command = saturated(model, command)
        return command, False
    speed = min(model.fine_speed, 2 * distance, sqrt(2 * model.linear_accel * distance))
    if model.holonomic:
        # First translate without changing the body yaw, then rotate in place.
        # Two independently steerable wheels get stable targets in each phase.
        if abs(actual.w) > 1e-6:
            return STOP, False
        c, s = cos(pose.yaw), sin(pose.yaw)
        lateral = (-s * dx + c * dy) * speed / distance
        command = Twist((c * dx + s * dy) * speed / distance, 0.0, lateral)
        if not model.steering:
            command = saturated(model, model.twist(command.components(), fine=True))
        return command, False
    bearing = wrap(atan2(dy, dx) - pose.yaw)
    # 选"初始对准 + 终端回正"总旋转量最小的一侧。贴机台时的大幅原地摆动既费时，
    # 又直接撑大刹停扫掠预测的包络（2026-12-16 goal3/6/9 fine_braking_static 判阻诱因）。
    yaw_error = wrap(goal.yaw - pose.yaw)
    heading, direction = min(((bearing, 1), (wrap(bearing + pi), -1)),
                             key=lambda side: abs(side[0]) + abs(wrap(yaw_error - side[0])))
    if abs(heading) > 0.06:
        return Twist(0, clamp(2.0 * heading, -0.35, 0.35)), False
    return Twist(direction * speed, 2.0 * heading), False
