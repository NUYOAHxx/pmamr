"""Planar geometry in the synthetic aisle frame (+x forward, +y left)."""

from math import cos, isfinite, sin


def transform(pose, points):
    """Place planar points using an (x_m, y_m, yaw_rad) rigid transform."""
    x, y, yaw = pose
    c, s = cos(yaw), sin(yaw)
    return [(x + c*u - s*v, y + s*u + c*v) for u, v in points]


def hull(points):
    """Counterclockwise convex hull without a repeated closing vertex."""
    points = sorted(set(points))

    def chain(sequence):
        result = []
        for x, y in sequence:
            while len(result) >= 2:
                a, b = result[-2]
                c, d = result[-1]
                if (c-a)*(y-b) > (d-b)*(x-a):
                    break
                result.pop()
            result.append((x, y))
        return result

    if len(points) < 2:
        return points
    return chain(points)[:-1] + chain(reversed(points))[:-1]


def swept_segment(start, end, travel_m, turn_rad, radius_m):
    """Conservative interval cover for a constant body twist.

    Corner acceleration <= |omega| * (speed + |omega| * radius).
    Linear interpolation error <= max acceleration * dt^2 / 8.
    Expand the hull by a square containing that error disk. Also covers
    linear base interpolation with constant yaw rate.
    """
    if not all(map(isfinite, (travel_m, turn_rad, radius_m))) or min(travel_m, radius_m) < 0:
        raise ValueError("invalid travel, turn or radius")
    error = abs(turn_rad) * (travel_m + abs(turn_rad)*radius_m) / 8
    vertices = [*start, *end]
    if not error:
        return hull(vertices)
    return hull((x+i, y+j) for x, y in vertices
                for i in (-error, error) for j in (-error, error))


def clearance(polygon, aisle_m):
    """Signed perpendicular gaps. Zero means touching, negative means intrusion."""
    if not isfinite(aisle_m) or aisle_m <= 0:
        raise ValueError("aisle width must be positive and finite")
    ys = [y for _, y in polygon]
    return {"left_m": aisle_m/2 - max(ys), "right_m": aisle_m/2 + min(ys)}


def summarize(frames, aisle_m):
    """Use the full interval cover, including frame zero, to locate the bottleneck."""
    segments = [frame["sweep"] for frame in frames]
    gaps = [clearance(segment, aisle_m) for segment in segments]
    minimum, index, side = min((value, i, key) for i, pair in enumerate(gaps)
                               for key, value in pair.items())
    ys = [y for segment in segments for _, y in segment]
    return {
        "clearance_lower_m": minimum,
        "side": side.split("_")[0],
        "frame": index,
        "interval_s": [frames[max(0, index-1)]["t_s"], frames[index]["t_s"]],
        "span_upper_m": max(ys) - min(ys),
        "centered_width_upper_m": 2 * max(abs(min(ys)), abs(max(ys))),
        "sample_contact": any(min(clearance(f["body"], aisle_m).values()) <= 0
                              for f in frames),
    }
