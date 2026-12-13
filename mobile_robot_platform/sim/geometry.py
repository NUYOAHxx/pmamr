"""Check the exact projection of cylinders over the allowed steering interval."""
from math import atan2, ceil, cos, hypot, isfinite, pi, sin

from core.models import Vehicle


def _reach(radius, half_width, low, high):
    # r |cos t| + w |sin t| peaks at ±atan(w/r) modulo pi.
    peak = atan2(half_width, radius)
    if any(a + ceil((low-a)/pi)*pi <= high for a in (peak, -peak)):
        return hypot(radius, half_width)
    return max(radius*abs(cos(a)) + half_width*abs(sin(a)) for a in (low, high))


def check_geometry(vehicle: Vehicle):
    """Return unpadded dimensions in metres. Input must be a validated Vehicle."""
    e = vehicle.envelope
    size = (e.length_m, e.width_m, e.height_m)
    pose = vehicle.base_T_center
    c, s = cos(pose.yaw_rad), sin(pose.yaw_rad)
    if not all(isfinite(n) and n > 0 for n in size):
        raise ValueError("invalid envelope")
    counts = dict(diff=2, mecanum=4, omni4=4, dual_steer=2)
    if counts.get(vehicle.drive) != len(vehicle.wheels):
        raise ValueError("drive / wheel count mismatch")
    if vehicle.source == "carter" and vehicle.drive != "diff":
        raise ValueError("Nova Carter requires diff")

    def fits(item, extents):
        x, y, z = item.xyz_m
        x, y = x-pose.x_m, y-pose.y_m
        local = (c*x+s*y, c*y-s*x, z-vehicle.center_z_m)
        for axis, p, r, d in zip("xyz", local, extents, size):
            excess = abs(p)+r-d/2
            if not isfinite(excess) or excess > 1e-9:
                raise ValueError(f"{item.id} outside envelope on {axis} by {excess:g} m")

    for w in vehicle.wheels:
        low = high = w.yaw_rad-pose.yaw_rad
        if w.steer_joint:
            low, high = sorted(low+w.steer_sign*(q-w.steer_zero_rad)
                               for q in (w.steer_min_rad, w.steer_max_rad))
        r, b = w.radius_m, w.width_m/2
        fits(w, (_reach(r, b, low, high), _reach(b, r, low, high), r))
    for a in (*vehicle.sensors, *vehicle.payload):
        if a.enabled:
            x, y, z = a.size_m
            fits(a, ((abs(c)*x+abs(s)*y)/2, (abs(s)*x+abs(c)*y)/2, z/2))
    return size
