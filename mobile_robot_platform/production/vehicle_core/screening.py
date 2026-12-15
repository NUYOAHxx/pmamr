"""Conservative, optimistic 2-D rejection only. Never sends a path to Nav2."""
from array import array
from heapq import heappop, heappush
from math import hypot, pi, sqrt
from vehicle_core.model import Pose


class Corridor:
    """Widest eight-connected disc corridor. Cache the field per start cell."""
    def __init__(self, grid):
        self.grid = grid
        w,h = grid.width,grid.height
        step = w+2
        dist = array('d',[0.])*(step*(h+2))
        diag = sqrt(2)
        for y in range(h):
            for x in range(w):
                if grid.at(x,y) == 0:
                    i = (y+1)*step+x+1
                    dist[i] = min(dist[i-1]+1, dist[i-step]+1,
                                  dist[i-step-1]+diag, dist[i-step+1]+diag)
        for y in reversed(range(h)):
            for x in reversed(range(w)):
                i = (y+1)*step+x+1
                if dist[i]:
                    dist[i] = min(dist[i],dist[i+1]+1,dist[i+step]+1,
                                  dist[i+step-1]+diag,dist[i+step+1]+diag)
        self.distance, self.step, self.origin = dist, step, None

    def cell(self, pose):
        x,y = self.grid.coordinates(pose.x,pose.y)
        return (y+1)*self.step+x+1 if self.grid.at(x,y)==0 else 0

    def widest(self, start, goal):
        # Distance to a blocked cell via grid edges overestimates Euclidean
        # distance. Translating any point to the same offset in that blocked
        # cell proves this upper bound holds over the whole source cell.
        a,b = self.cell(start), self.cell(goal)
        if not a or not b:
            return 0.
        d,s = self.distance,self.step
        if self.origin != a:
            self.origin = a
            self.best = array('d',[0.])*len(d)
            self.limiting = array('L',[0])*len(d)
            self.limiting[a] = a
            self.best[a] = d[a]
            self.pending = [(-d[a],a)]
            self.visited = bytearray(len(d))
        while self.pending and not self.visited[b]:
            negative,i = heappop(self.pending)
            if self.visited[i]:
                continue
            self.visited[i] = 1
            for j in (i-1,i+1,i-s,i+s,i-s-1,i-s+1,i+s-1,i+s+1):
                reach = min(-negative,d[j])
                if reach > self.best[j]:
                    self.best[j] = reach
                    self.limiting[j] = j if d[j] < -negative else self.limiting[i]
                    heappush(self.pending,(-reach,j))
        return self.best[b]*self.grid.resolution

    def rotation(self, base, model, margin):
        # At most 2.5 degrees to the nearest sample. Pad by the maximum
        # displacement of a corner between the sample and that orientation.
        radius = max(hypot(abs(x)+margin,abs(y)+margin) for x,y in model.footprint)
        guaranteed = True
        for k in range(72):
            pose = model.center(Pose(base.x,base.y,base.yaw+k*pi/36))
            if not self.grid.footprint_free(pose,model,margin):
                return 'blocked'
            if guaranteed and not self.grid.footprint_free(pose,model,margin+radius*pi/72):
                guaranteed = False
        return 'clear' if guaranteed else 'uncertain'

    def assess(self, case):
        m = case.model
        a,b = m.base(case.start),m.base(getattr(case,'nav_goal',case.goal))
        start,hx,hy = m.envelope_pose(a)
        goal,_,_ = m.envelope_pose(b)
        margin = case.settings['clearance_m']['static']
        upper = self.widest(start,goal)
        radius = min(hx,hy)+margin
        result = dict(corridor_upper_mm=round(2000*upper,3), required_width_mm=round(2000*radius,3))
        if upper+1e-9 < radius:
            result['rejected'] = 'grid disconnected or corridor too narrow for inscribed disc'
        else:
            y,x = divmod(self.limiting[self.cell(goal)],self.step)
            bx = self.grid.origin[0]+(x-.5)*self.grid.resolution
            by = self.grid.origin[1]+(y-.5)*self.grid.resolution
            # The widest disc path is an optimistic witness, never an executable trajectory.
            offset,_,_ = m.envelope_pose(Pose(0,0,0))
            witness = Pose(bx-offset.x,by-offset.y,0)
            result.update(start_spin=self.rotation(a,m,margin),goal_spin=self.rotation(b,m,margin),
                          bottleneck_map=[bx,by],bottleneck_spin=self.rotation(witness,m,margin),
                          turn_review=upper < hypot(hx+margin,hy+margin))
        return result
