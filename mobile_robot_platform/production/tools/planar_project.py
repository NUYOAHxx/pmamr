"""Project map in ROS row order, shared by collision checks, scans and Nav2."""
from array import array
import math
import base64
import zlib

from vehicle_core.course import Grid
from vehicle_core.model import Pose
from vehicle_core.direction import DirectionCheck
from tools.planar_field import Field


def check_departure_plan(plan, packet, model, exit_state):
    """Bind a preplanned route to the measured exit, the next gate and the frozen project."""
    from vehicle_core.direction import first_conflict
    if not isinstance(plan, dict) or not exit_state.get('passed'):
        raise ValueError('缺少退站前规划或出口停稳证据')
    following = packet['next_stop']
    target = model.base(Pose(*following['center']))
    if (plan.get('key') != packet['key'] or plan.get('next') != following
            or plan.get('planner') != packet['settings']['navigation']['planner']
            or len(plan.get('goal', [])) != 3
            or not math.dist(plan['goal'], [target.x, target.y, target.yaw]) <= 1e-12
            or plan.get('start') != exit_state.get('final_base')
            or plan.get('steers') != exit_state.get('final_steers')):
        raise ValueError('退站规划与实际出口、舵角或下一站不符')
    path = plan.get('path')
    if (not isinstance(path, list) or len(path) < 2 or any(
            not isinstance(point, list) or len(point) != 4 or not all(map(math.isfinite, point))
            or abs(math.hypot(*point[2:])-1.) > 1e-5 for point in path)):
        raise ValueError('退站前未取得有效的下一段路径')
    cell = math.sqrt(2) * packet['resolution'] + 1e-6
    if (math.dist(path[0][:2], plan['start'][:2]) > cell
            or math.dist(path[-1][:2], plan['goal'][:2]) > cell):
        raise ValueError('下一段路径未衔接退站出口或目标')
    if packet.get('direction_checks') and first_conflict(packet['direction_checks'], [point[:2] for point in path]):
        raise ValueError('下一段路径违反单向区规则')
    if 'corridor' in plan:
        from tools.planar_corridor import verify
        verify(ProjectField(packet, model), plan, packet)


def check_turn_endpoint(endpoint, target, heading):
    """An in-place turn may change only yaw, never bridge a missing path segment."""
    if (len(endpoint) != 3 or not all(math.isfinite(value) for value in (*endpoint, *target, heading))
            or math.dist(endpoint[:2], target[:2]) > .0005
            or abs(math.remainder(endpoint[2]-heading, math.tau)) > 1e-5):
        raise ValueError('进场路径未抵达目标轮轴位置或指定朝向，已停止跟踪')


def pivot_chord(field, endpoint, tail):
    """Only straighten the approach to a pivot inside a full turning corridor.

    Unlike the Smac endpoint link, preserve both NavFn endpoints. Cover every
    intermediate rotation by inflating the swept disk by half a sample step.
    A rejected shortcut leaves the original path intact.
    """
    from itertools import pairwise
    from vehicle_core.course import turn_space
    if (not tail or len(endpoint) != 3 or not all(map(math.isfinite, endpoint))
            or tail[-1] != list(endpoint[:2]) or math.dist(endpoint[:2], field.goal[:2]) > 1e-6
            or abs(math.remainder(endpoint[2]-field.goal[2], math.tau)) > 1e-6):
        return None
    length = math.dist(tail[0], tail[-1])
    arc = sum(math.dist(a, b) for a, b in pairwise(tail))
    if arc > min(.1, 4*field.map.resolution) + 1e-10 or length < 1e-6 or arc-length <= 1e-9:
        return None
    # A short last leg with more lateral than forward displacement can
    # trigger a premature switch to rotation. Leave gentle bends untouched.
    dx, dy = endpoint[0]-tail[0][0], endpoint[1]-tail[0][1]
    u, v = endpoint[0]-tail[-2][0], endpoint[1]-tail[-2][1]
    if math.hypot(u,v) > field.map.resolution or abs(dx*v-dy*u) <= dx*u+dy*v:
        return None
    steps = math.ceil(length / .002)
    radius = max(math.hypot(abs(x)+field.margin, abs(y)+field.margin)
                 for x,y in field.model.footprint) + length/(2*steps)
    x,y = tail[0]
    for i in range(steps+1):
        if not turn_space(field.map, Pose(x + dx*i/steps, y + dy*i/steps, 0.), radius):
            return None
    return length


def grid_link(field, endpoint, anchor):
    """Validate a final straight reference segment, not a motion command.

    Smac 2D may return the corner of the requested cell. Limit the correction
    to one cell on each axis, keeping the requested final orientation.
    Each footprint includes half a sampling step of extra clearance.
    """
    x, y, yaw = endpoint
    gx, gy, heading = field.goal
    if not all(math.isfinite(v) for v in (*endpoint, *field.goal)):
        raise ValueError('Invalid grid endpoint')
    if abs(math.remainder(yaw-heading, math.tau)) > 1e-6:
        raise ValueError('Smac 2D 末端航向与目标不符，不能补齐路径')
    dx, dy = gx-x, gy-y
    if max(abs(dx), abs(dy)) > field.map.resolution + 1e-6:
        raise ValueError('Smac 2D 末端偏差超过一格，不能补齐路径')
    # A short straight approach avoids a sharp kink at the quantised endpoint.
    if not all(math.isfinite(v) for v in anchor) or math.dist(anchor, (x, y)) > 4*field.map.resolution:
        raise ValueError('Smac 2D 末段超出四格范围')
    x, y = anchor
    dx, dy = gx-x, gy-y
    length = math.hypot(dx, dy)
    steps = max(1, math.ceil(length / .002))
    padding = field.margin + length / (2*steps)
    for i in range(steps+1):
        base = Pose(x + dx*i/steps, y + dy*i/steps, heading)
        if not field.map.footprint_free(field.model.center(base), field.model, padding):
            raise ValueError('Smac 2D 末端补线外扩净距不足')
    return length


class ProjectField:
    boxes = ()
    errors = Field.errors

    def __init__(self, data, model):
        import numpy as np
        self.np = np
        self.model = model
        self.margin = data['settings']['clearance_m']['static']
        self.clearance_failure = None
        self.start = Pose(*data['base']) if 'base' in data else model.base(Pose(*data['start']))
        self.direction = DirectionCheck(data['direction_checks']) if data.get('direction_checks') else None
        if self.direction:
            center = model.center(self.start)
            self.direction.visit('motion', center.x, center.y)
        self.entry = data.get('entry')
        self.auto_axis = data.get('point_alignment') == 'auto-axis-v2'
        self.station = data.get('station', bool(self.entry))
        self.destination = Pose(*data['target'])
        target = model.base(Pose(*self.entry['gate']) if self.entry else self.destination)
        self.goal = target.x, target.y, target.yaw
        cells = zlib.decompress(base64.b64decode(data['cells']))
        self.map = g = Grid(data['width'], data['height'], data['resolution'], data['origin'], cells)
        self.blocked = np.frombuffer(cells, dtype=np.uint8).reshape(g.height,g.width) != 1
        self.angles = np.arange(-180,180)*np.pi/180
        # Half-cell samples, bounded at 12 m. This is a planar scan, not an RTX sensor.
        self.dist = np.arange(.03,12.,max(.003,g.resolution/2))

    def grid(self):
        return array('b', self.map.data.translate(bytes((v-1)%256 for v in range(256))))

    def pose_free(self, base):
        return self.map.footprint_free(self.model.center(base), self.model, self.margin)

    def collision(self, footprint, x, y, yaw):
        base = Pose(x, y, yaw)
        if self.direction:
            center = self.model.center(base)
            if self.direction.visit('motion', center.x, center.y):
                return True
        if self.pose_free(base):
            return False
        if self.margin and self.map.footprint_free(self.model.center(base), self.model):
            self.clearance_failure = dict(required_m=self.margin, base=[x,y,yaw])
        return True

    def ranges(self, x, y, yaw):
        np, g = self.np, self.map
        angles = self.angles+yaw
        ux,uy = np.cos(angles)/g.resolution, np.sin(angles)/g.resolution
        ox,oy = (x-g.origin[0])/g.resolution, (y-g.origin[1])/g.resolution
        active = np.arange(360)
        result = np.full(360, np.inf)
        for start in range(0,len(self.dist),96):
            d = self.dist[start:start+96]
            i = np.floor(ox+ux[active,None]*d).astype(np.int32)
            j = np.floor(oy+uy[active,None]*d).astype(np.int32)
            outside = (i<0)|(j<0)|(i>=g.width)|(j>=g.height)
            hit = outside | self.blocked[j.clip(0,g.height-1),i.clip(0,g.width-1)]
            found = hit.any(axis=1)
            result[active[found]] = d[hit[found].argmax(axis=1)]
            active = active[~found]
            if not len(active):
                break
        return result.tolist()


class ScanChannel:
    """Delay whole stamped scans; keep invalid returns invalid and never modify ground truth."""
    def __init__(self, profile):
        from collections import deque
        from random import Random
        self.profile = profile
        self.pending = deque()
        self.rng = Random(profile['seed'] if profile else 0)
        self.stats = dict(input=0, dropped=0, published=0)

    def push(self, now, msg, publish):
        p = self.profile
        self.stats['input'] += 1
        if p and self.rng.random()*100 < p['loss_pct']:
            self.stats['dropped'] += 1
        else:
            if p:
                from math import isfinite, inf
                for i, r in enumerate(msg.ranges):
                    if isfinite(r):
                        v = r + self.rng.gauss(0, p['sigma_mm']/1000)
                        msg.ranges[i] = max(msg.range_min, v) if v <= msg.range_max else inf
            self.pending.append((now+(p['delay_ms']/1000 if p else 0), msg))
        self.drain(now, publish)

    def drain(self, now, publish):
        while self.pending and self.pending[0][0] <= now:
            publish(self.pending.popleft()[1])
            self.stats['published'] += 1
