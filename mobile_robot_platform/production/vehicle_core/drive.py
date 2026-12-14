"""Acceleration-limited, collision-checked kinematic actuation for all vehicle models."""
from dataclasses import dataclass, replace
from math import atan2, cos, hypot, pi, sin, sqrt

from vehicle_core.model import Pose, STOP, Twist, clamp, wrap

# Numerical stop bands about zero error at the control origin. Acceptance
# is independently recomputed at the geometric centre in evaluation/verify.py.
FINE_XY_M = 0.00005
FINE_YAW_RAD = pi / 18000


@dataclass(frozen=True)
class Actuation:
    twist: Twist
    rates: tuple
    steers: tuple
    mode: str

    @classmethod
    def stopped(cls, model):
        zeros = (0.0,) * len(model.wheels)
        return cls(STOP, zeros, zeros, 'stopped')

    def lock(self):
        return replace(self, twist=STOP, rates=(0.0,) * len(self.rates), mode='locked')


def limited_twist(old, demanded, model, dt):
    dv = Twist.from_vector(tuple(want - have for want, have in zip(demanded.vector, old.vector)))
    factor = min(1.0, model.linear_accel * dt / dv.speed if dv.speed else 1.0,
                 model.angular_accel * dt / abs(dv.w) if dv.w else 1.0)
    if factor == 1.0:
        return demanded
    return Twist.from_vector(tuple(value + factor * change for value, change in zip(old.vector, dv.vector)))


def contacts(model, twist):
    return [(twist.v - wheel.y * twist.w, twist.vy + wheel.x * twist.w) for wheel in model.wheels]


def saturated(model, twist):
    if model.steering:
        rates = [hypot(vx, vy) / wheel.radius for wheel, (vx, vy) in zip(model.wheels, contacts(model, twist))]
    else:
        rates = model.wheel_rates(twist)
    factor = min([1.0] + [wheel.max_rad_s / abs(rate) for wheel, rate in zip(model.wheels, rates) if rate])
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
            for wheel, old, (vx, vy) in zip(model.wheels, steers, contacts(model, twist))]


def aligned(model, twist, options, mode):
    return Actuation(twist, tuple(speed * wheel.motor_sign / wheel.radius
                                  for wheel, (_, speed) in zip(model.wheels, options)),
                     tuple(angle for angle, _ in options), mode)


def steer_actuate(model, actual, desired, dt):
    if desired == STOP or actual.twist != STOP:
        step = limited_twist(actual.twist, desired, model, dt)
        options = steer_targets(model, step, actual.steers)
        if all(target and abs(target[0] - angle) <= wheel.steer_rate * dt + 1e-12
               for wheel, angle, target in zip(model.wheels, actual.steers, options)):
            return aligned(model, step, options, 'stopped' if step == STOP else 'tracking')
        # The new twist cannot be executed from these joint angles this tick.
        # Retain the previous feasible directions while decelerating to rest.
        brake = limited_twist(actual.twist, STOP, model, dt)
        factor = (brake.speed / actual.twist.speed if actual.twist.speed else brake.w / actual.twist.w)
        return Actuation(brake, tuple(rate * factor for rate in actual.rates), actual.steers, 'braking_for_steer')

    options = steer_targets(model, desired, actual.steers)
    if any(target is None for target in options):
        return replace(actual, mode='unreachable')
    if any(abs(target[0] - angle) > wheel.steer_rate * dt + 1e-12
           for wheel, angle, target in zip(model.wheels, actual.steers, options)):
        angles = tuple(angle + clamp(target[0] - angle, -wheel.steer_rate * dt, wheel.steer_rate * dt)
                       for wheel, angle, target in zip(model.wheels, actual.steers, options))
        return replace(actual, steers=angles, mode='aligning')
    # Complete the steer step with zero drive; move only on the next, aligned tick.
    if any(abs(option[0] - angle) > 1e-12 for option, angle in zip(options, actual.steers)):
        return replace(actual, steers=tuple(option[0] for option in options), mode='aligning')
    step = limited_twist(STOP, desired, model, dt)
    return aligned(model, step, steer_targets(model, step, actual.steers), 'tracking')


def actuate(model, actual, demand, dt):
    if dt <= 0:
        raise ValueError('actuation requires positive elapsed simulation time')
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


def motion_step(model, pose, current, demand, dt):
    next_state = actuate(model, current, demand, dt)
    if model.steering:
        # Use the feasible wheel/joint twist for this discrete tick: a midpoint
        # of two different steer configurations can be infeasible for both.
        motion = next_state.twist
    else:
        motion = Twist.from_vector(tuple((a + b) / 2 for a, b in zip(current.twist.vector, next_state.twist.vector)))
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


def fine_command(model, pose, goal, actual, *, finishing=False):
    """Convert fresh raw-GT error to executable commands, without teleporting the body."""
    if finishing:
        # Reserve the end of the existing timeout for braking. Recheck the
        # measured centre after braking, since it may move during rotation.
        center, target = model.center(pose), model.center(goal)
        inside = (hypot(center.x-target.x, center.y-target.y) <= .003
                  and abs(wrap(center.yaw-target.yaw)) <= pi/60)
        if inside:
            return STOP, actual == STOP
    dx, dy = goal.x - pose.x, goal.y - pose.y
    distance = hypot(dx, dy)
    if distance <= FINE_XY_M:
        if actual.speed > 0.0:
            return STOP, False
        heading = wrap(goal.yaw - pose.yaw)
        if abs(heading) <= FINE_YAW_RAD:
            return STOP, actual == STOP
        return Twist(0.0, clamp(2.0 * heading, -0.35, 0.35)), False
    speed = min(model.fine_speed, 2 * distance, sqrt(2 * model.linear_accel * distance))
    if model.holonomic:
        # First translate without changing the body yaw, then rotate in place.
        # Two independently steerable wheels get stable targets in each phase.
        if abs(actual.w) > 1e-6:
            return STOP, False
        c, s = cos(pose.yaw), sin(pose.yaw)
        lateral = (-s * dx + c * dy) * speed / distance
        return Twist((c * dx + s * dy) * speed / distance, 0.0, lateral), False
    heading = wrap(atan2(dy, dx) - pose.yaw)
    direction = 1
    if abs(heading) > pi / 2:
        heading = wrap(heading + pi)
        direction = -1
    if abs(heading) > 0.06:
        return Twist(0, clamp(2.0 * heading, -0.35, 0.35)), False
    return Twist(direction * speed, 2.0 * heading), False
