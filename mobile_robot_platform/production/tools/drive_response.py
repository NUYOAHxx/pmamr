"""Optional navigation-only rise response for GT stress tests, after safety commands."""
from math import expm1, isfinite

from vehicle_core.model import Twist


class DriveRise:
    """A first-order response on rising commands, with no stored braking demand.

    Apply the same scalar to all axes to preserve the safe command direction.
    Braking and zero requests are never delayed. Actual accelerations are still
    bounded by motion_step. This is a sensitivity experiment, not a motor model.
    """
    def __init__(self, milliseconds, radius):
        if type(milliseconds) is not int or not 0 <= milliseconds <= 300:
            raise ValueError('驱动建速时间常数应为 0–300 ms 的整数')
        if not isfinite(radius) or radius <= 0:
            raise ValueError('Invalid footprint radius')
        self.ms = milliseconds
        self.radius = radius
        self.previous = (0., 0., 0.)
        self.steps = self.affected = 0
        self.min_scale = 1.

    def apply(self, cmd, dt):
        if not self.ms:
            return cmd
        if not isfinite(dt) or dt <= 0 or not all(map(isfinite, cmd.vector)):
            raise ValueError('Invalid drive response sample')
        self.steps += 1
        # Convert rotation to speed at the farthest footprint corner, then
        # project onto the new command. A tiny lateral sign change must not
        # restart acceleration on a steady forward run.
        requested = (cmd.v, cmd.vy, cmd.w * self.radius)
        norm_sq = sum(v*v for v in requested)
        along = sum(v*u for v, u in zip(requested, self.previous, strict=True))
        alpha = -expm1(-1000. * dt / self.ms)
        scale = 1.
        if norm_sq and along < norm_sq:
            scale = alpha + (1. - alpha) * max(0., along / norm_sq)
        if scale < 1. - 1e-10:
            self.affected += 1
            self.min_scale = min(scale, self.min_scale)
        out = Twist(cmd.v * scale, cmd.w * scale, cmd.vy * scale)
        self.previous = tuple(v*scale for v in requested)
        return out

    def evidence(self):
        return dict(model='projected_rise_v1', tau_ms=self.ms, radius_m=self.radius,
                    steps=self.steps, affected=self.affected, min_scale=self.min_scale)
