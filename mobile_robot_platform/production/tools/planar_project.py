"""Project map in ROS row order, shared by collision checks, scans and Nav2."""
from array import array
import base64
import zlib
from math import cos, sin

from vehicle_core.course import Grid
from vehicle_core.model import Pose
from tools.planar_field import Field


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
        self.entry = data.get('entry')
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

    def collision(self, footprint, x, y, yaw):
        center = self.model.center(Pose(x,y,yaw))
        if self.map.footprint_free(center, self.model, self.margin):
            return False
        if self.margin and self.map.footprint_free(center, self.model):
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
