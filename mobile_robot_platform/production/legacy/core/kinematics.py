"""Planar wheel kinematics. All runtime velocities and angles are SI.

Kinematics(vehicle, limits).step((vx, vy, wz), dt_s, previous=None, fine=False)
returns a Step. Feed the previous Step back on subsequent calls.
"""
from dataclasses import dataclass
from itertools import combinations
from math import atan2, ceil, cos, floor, hypot, isfinite, pi, sin, tan

from .models import Vehicle, Limits


class KinematicsError(ValueError):
    """Reject the sample. No command should be applied."""


@dataclass(frozen=True)
class Step:
    actual: tuple[float, float, float]
    wheel_radps: tuple[float, ...]
    steer_rad: tuple[float, ...]
    status: str


def _numbers(values, count):
    values = tuple(values)
    if len(values) != count or any(type(x) not in (float, int) or not isfinite(x)
                                   for x in values):
        raise KinematicsError(f"expected {count} finite numbers")
    return values


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def _cross(a, b):
    x, y, z = a
    u, v, w = b
    return y*w - z*v, z*u - x*w, x*v - y*u


def _basis(rows):
    # Use the largest independent minor, then check ALL measurements.
    i, j, k = max(combinations(range(len(rows)), 3),
                  key=lambda t: abs(_dot(rows[t[0]], _cross(rows[t[1]], rows[t[2]]))))
    a, b, c = rows[i], rows[j], rows[k]
    columns = _cross(b, c), _cross(c, a), _cross(a, b)
    det = _dot(a, columns[0])
    if not isfinite(det) or abs(det) <= 1e-10 * hypot(*a)*hypot(*b)*hypot(*c):
        raise KinematicsError("degenerate wheel layout")
    return (i, j, k), tuple(tuple(x / det for x in row) for row in zip(*columns))


def _nearest(angle, current, lower, upper):
    """Pick the closest equivalent angle in joint space, including reverse."""
    first = ceil((lower - angle - 1e-12) / pi)
    last = floor((upper - angle + 1e-12) / pi)
    if first > last:
        raise KinematicsError("steering target unreachable")
    k = max(first, min(last, round((current - angle) / pi)))
    return max(lower, min(upper, angle + k * pi)), (-1 if k % 2 else 1)


def _scaled(values, factor):
    return tuple(v * factor for v in values)


def _limit(twist, limits, fine):
    vx, vy, wz = twist
    ratios = [1., vx / limits.forward_mps, -vx / limits.reverse_mps,
              abs(wz) / limits.yaw_radps]
    if vy:
        ratios.append(abs(vy) / limits.lateral_mps)
    if fine:
        ratios.append(hypot(vx, vy) / limits.fine_mps)
    return _scaled(twist, 1 / max(ratios))


def _ramp(start, target, increment):
    delta = tuple(b - a for a, b in zip(start, target))
    distance = hypot(*delta[:2])
    if distance <= increment:
        return target
    return tuple(a + d * (increment / distance) for a, d in zip(start, delta))


class Kinematics:
    """Stateless solver. Wheel tuples always follow vehicle configuration order."""

    def step(self, twist, dt_s, previous=None, fine=False):
        """Apply one simulation interval, returning only executable velocities."""
        _numbers((dt_s,), 1)
        if dt_s <= 0:
            raise KinematicsError("dt_s must be positive")
        twist = _numbers(twist, 3)
        if self.drive == "diff" and twist[1]:
            raise KinematicsError("diff cannot move laterally")
        start = (0., 0., 0.) if previous is None else previous.actual
        angles = self.initial if previous is None else previous.steer_rad
        limit = self.limits
        delta = dt_s * limit.accel_mps2
        target = _limit(twist, limit, fine)
        speeds, desired = self.inverse(target, angles)
        ratio = max([1.] + [abs(s) / cap for s, cap in zip(speeds, self.caps)])
        target = _scaled(target, 1 / ratio)
        status = "limited" if twist != target else "ok"

        # Interpolation between feasible fixed-wheel twists preserves wheel
        # limits. Steering modules need a stationary interval to change axes.
        if any(abs(b - a) > 1e-12 for a, b in zip(angles, desired)):
            if any(start):
                target = (0., 0., 0.)
                status = "braking"
            else:
                moved = tuple(a + max(-rate*dt_s, min(rate*dt_s, b-a))
                              for a, b, rate in zip(angles, desired, self.rates))
                return Step(start, (0., 0.), moved, "steering")

        command = _ramp(start, target, delta)
        if command != target and status == "ok":
            status = "limited"
        if fine and hypot(*command[:2]) > limit.fine_mps + 1e-12:
            raise KinematicsError("brake before entering fine mode")
        speeds, angles = self.inverse(command, angles)
        actual = self.forward(speeds, angles)
        return Step(actual, speeds, angles, status)

    def __init__(self, vehicle: Vehicle, limits: Limits):
        self.drive = vehicle.drive
        self.limits = limits
        self.wheels = vehicle.wheels
        if len(self.wheels) != {"diff": 2, "omni4": 4, "mecanum": 4,
                                "dual_steer": 2}.get(self.drive):
            raise KinematicsError("unknown drive or incorrect wheel count")
        self.caps = tuple(w.drive_max_radps for w in self.wheels)
        self.initial = ()
        self.rates = ()
        rows = []
        if self.drive == "dual_steer":
            self.initial = tuple(w.steer_zero_rad for w in self.wheels)
            self.rates = tuple(min(limits.steer_radps, w.steer_max_radps)
                               for w in self.wheels)
            self._angles(self.initial)
            for w in self.wheels:
                x, y, _ = w.xyz_m
                rows.extend(((1., 0., -y), (0., 1., x)))
        else:
            for w in self.wheels:
                x, y, _ = w.xyz_m
                c, s = cos(w.yaw_rad), sin(w.yaw_rad)
                if self.drive == "diff" and (abs(s) > 1e-9 or abs(x) > 1e-9):
                    raise KinematicsError("diff requires longitudinal wheels at x=0")
                if self.drive == "mecanum":
                    if w.handedness not in (-1, 1) or not 0 < w.roller_angle_rad < pi/2:
                        raise KinematicsError("invalid roller geometry")
                    h = w.handedness / tan(w.roller_angle_rad)
                    c, s = c - h*s, s + h*c
                rows.append((c, s, x*s - y*c))
            if self.drive == "diff":
                rows.append((0., 1., 0.))
            elif self.drive == "omni4":
                if any(sum(abs(sin(w.yaw_rad - v.yaw_rad)) > 1 - 1e-9
                           for v in self.wheels) != 2 for w in self.wheels):
                    raise KinematicsError("omni4 requires two orthogonal pairs")
            elif sum(w.handedness for w in self.wheels) != 0:
                raise KinematicsError("mecanum requires two wheels of each hand")
        self.rows = tuple(rows)
        self.indices, self.matrix = _basis(rows)

    def _angles(self, angles):
        angles = _numbers(angles, len(self.initial))
        for q, w in zip(angles, self.wheels):
            if not w.steer_min_rad <= q <= w.steer_max_rad:
                raise KinematicsError(f"{w.id}: outside steering range")
        return angles

    def inverse(self, twist, steer_rad=None):
        """Unscaled body twist to signed joint rates and target joint angles."""
        vx, vy, wz = _numbers(twist, 3)
        angles = self.initial if steer_rad is None else self._angles(steer_rad)
        if self.drive == "diff" and vy:
            raise KinematicsError("diff cannot move laterally")
        rates, targets = [], []
        for i, w in enumerate(self.wheels):
            if self.drive == "dual_steer":
                x, y, _ = w.xyz_m
                u, v = vx - wz*y, vy + wz*x
                speed = hypot(u, v)
                if speed <= 1e-12:
                    q, speed = angles[i], 0.
                else:
                    target = w.steer_zero_rad + w.steer_sign*(atan2(v, u) - w.yaw_rad)
                    q, sign = _nearest(target, angles[i], w.steer_min_rad, w.steer_max_rad)
                    speed *= sign
                targets.append(q)
            else:
                speed = _dot(self.rows[i], (vx, vy, wz))
            rates.append(w.drive_sign * speed / w.radius_m)
        return _numbers(rates, len(self.wheels)), tuple(targets)

    def forward(self, wheel_radps, steer_rad=()):
        """Reconstruct body twist, rejecting inconsistent no-slip constraints."""
        rates = _numbers(wheel_radps, len(self.wheels))
        angles = self._angles(steer_rad)
        values = []
        for i, (w, rate) in enumerate(zip(self.wheels, rates)):
            speed = rate * w.drive_sign * w.radius_m
            if self.drive == "dual_steer":
                yaw = w.yaw_rad + w.steer_sign*(angles[i] - w.steer_zero_rad)
                values.extend((speed*cos(yaw), speed*sin(yaw)))
            else:
                values.append(speed)
        if self.drive == "diff":
            values.append(0.)
        sample = tuple(values[i] for i in self.indices)
        twist = _numbers([_dot(row, sample) for row in self.matrix], 3)
        if any(abs(_dot(row, twist) - value) > 1e-8
               for row, value in zip(self.rows, values)):
            raise KinematicsError("inconsistent wheel speeds or steering angles")
        return twist
