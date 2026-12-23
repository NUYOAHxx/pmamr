"""Offline distance from map-frame base_link to the latest observed global polyline."""
from math import hypot, isfinite
from vehicle_core.model import Pose, raw_pose


def distance(x, y, points):
    best = float('inf')
    ax, ay = points[0]
    for bx, by in points[1:]:
        dx, dy = bx - ax, by - ay
        norm = dx*dx + dy*dy
        t = max(0., min(1., ((x-ax)*dx + (y-ay)*dy)/norm)) if norm else 0.
        best = min(best, hypot(x-ax-t*dx, y-ay-t*dy))
        ax, ay = bx, by
    return best


def measure(samples, case, trial):
    plans = [p for p in trial.get('plan_observations', []) if isinstance(p, dict) and 'route' in p]
    if not plans:
        return None
    last = None
    changes = 0
    for p in plans:
        xy = p.get('xy')
        if not xy or len(xy) < 2 or len(xy) != p['poses'] or not all(isfinite(x) and isfinite(y) for x,y in xy):
            return None
        if not p['start_ns'] <= p['stamp_ns'] <= p['available_ns']:
            return None
        if last:
            if p['available_ns'] < last['available_ns'] or p['route'] < last['route']:
                return None
            if p['route'] == last['route']:
                if p['stamp_ns'] < last['stamp_ns']:
                    return None
                changes += int(xy != last['xy'])
        last = p
    transform = Pose(*case['map_from_world'])
    i = count = budget = 0
    peak = 0.
    for row in samples:
        if row['phase'] != 'nav':
            continue
        stamp = row['stamp_ns']
        while i < len(plans) and plans[i]['available_ns'] <= stamp:
            i += 1
        if not i or (i < len(plans) and plans[i]['route'] != plans[i-1]['route'] and plans[i]['start_ns'] <= stamp):
            continue
        xy = plans[i-1]['xy']
        budget += len(xy)
        if budget > 12000000:
            return None
        pose = transform.compose(raw_pose(row))
        peak = max(peak, distance(pose.x, pose.y, xy))
        count += 1
    if count and i == len(plans):
        return dict(max_lateral_error_m=peak, replans=changes, samples=count, plans=len(plans))
