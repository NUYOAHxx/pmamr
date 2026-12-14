"""Shared start eligibility from the last committed world-frame GT samples."""
from math import hypot

from vehicle_core.course import require
from vehicle_core.model import Pose, Twist, raw_pose
from vehicle_core.protocol import NANO
from vehicle_core.traffic import forecast, overlap, parking_boxes


class DepartureQueue:
    def __init__(self, settings, models):
        self.policy = settings['fleet']['shared_start']
        self.order = self.policy['order']
        require(sorted(self.order) == sorted(models), 'invalid departure order')
        self.models = models
        self.start = Pose(*settings['map_from_world']).inverse().compose(Pose(*self.policy['center_map']))
        self.static = parking_boxes(settings)
        self.margin = max(.05, settings.get('clearance_m', {}).get('vehicle', .01))
        self.index = 0
        self.departed_ns = None

    def candidate(self, rows):
        if not rows or self.index == len(self.order):
            return None
        name = self.order[self.index]
        if not all(rows[key]['queued'] for key in self.order[self.index:]):
            return None
        if self.index:
            previous = self.order[self.index - 1]
            row = rows[previous]
            center = self.models[previous].center(raw_pose(row))
            distance = hypot(center.x - self.start.x, center.y - self.start.y)
            if self.departed_ns is None:
                if distance < .01:
                    return None
                self.departed_ns = row['stamp_ns']
            elapsed = (row['stamp_ns'] - self.departed_ns) / NANO
            timed = elapsed >= self.policy['interval_s']
            far = distance >= self.policy['min_distance_m']
            if not {'time': timed, 'distance': far, 'any': timed or far,
                    'all': timed and far}[self.policy['rule']]:
                return None
        model = self.models[name]
        box = model.envelope_pose(model.base(self.start))
        if any(overlap(box, obstacle, self.margin) for obstacle, _ in self.static.values()):
            return None
        for peer, row in rows.items():
            if peer == name:
                continue
            if 'alignment_world' in row:
                x, y, yaw, hx, hy = row['alignment_world']
                if overlap(box, (Pose(x, y, yaw), hx, hy), self.margin):
                    return None
            path = forecast(self.models[peer], raw_pose(row), Twist.from_vector(row['drive_vxyw']))
            if any(overlap(box, other, self.margin) for other in path):
                return None
        return name

    def advance(self):
        self.index += 1
        self.departed_ns = None
