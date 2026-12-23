"""Synthetic navigation fixtures, metres in the map frame. No ROS dependencies."""
from dataclasses import dataclass
from math import cos, sin, pi, inf, hypot, atan2


@dataclass(frozen=True)
class Field:
    goal: tuple
    boxes: tuple = ()  # axis-aligned rectangles: left, bottom, right, top

    def grid(self):
        cells = [0] * 40000
        for x0, y0, x1, y1 in self.boxes:
            for j in range(round(100+20*y0), round(100+20*y1)):
                for i in range(round(100+20*x0), round(100+20*x1)):
                    cells[j*200+i] = 100
        return cells

    def ranges(self, x, y, yaw):
        if not self.boxes:
            return [inf]*360
        result = []
        for i in range(360):
            angle = yaw+(i-180)*pi/180
            dx, dy = cos(angle), sin(angle)
            best = inf
            for x0, y0, x1, y1 in self.boxes:
                lo, hi = 0., 12.
                for start, direction, a, b in ((x, dx, x0, x1), (y, dy, y0, y1)):
                    if abs(direction) < 1e-12:
                        if not a <= start <= b:
                            hi = -1.
                        continue
                    u, v = (a-start)/direction, (b-start)/direction
                    lo, hi = max(lo, min(u,v)), min(hi, max(u,v))
                if lo <= hi:
                    best = min(best, lo)
            result.append(best)
        return result

    def collision(self, footprint, x, y, yaw):
        # Oriented rectangular footprint versus each static box, including contact.
        c, s = cos(yaw), sin(yaw)
        points = [(x+c*u-s*v, y+s*u+c*v) for u,v in footprint]
        if any(max(abs(u), abs(v)) >= 5 for u,v in points):
            return True
        for x0,y0,x1,y1 in self.boxes:
            for a,b in ((1,0), (0,1), (c,s), (-s,c)):
                body = [a*u+b*v for u,v in points]
                wall = [a*u+b*v for u in (x0,x1) for v in (y0,y1)]
                if max(body) < min(wall) or min(body) > max(wall):
                    break
            else:
                return True
        return False

    def errors(self, x, y, yaw):
        gx,gy,heading = self.goal
        return hypot(x-gx, y-gy), atan2(sin(yaw-heading), cos(yaw-heading))


FIELDS = {
    'straight': Field((2.,0.,0.)),
    'corridor': Field((3.,0.,0.), ((-.8,.55,3.8,.75), (-.8,-.75,3.8,-.55))),
    'detour': Field((3.5,0.,0.), ((1.5,-.65,1.95,.35),)),
    'corner': Field((2.,2.,pi/2), ((-1.,.8,1.2,3.), (2.8,-1.,3.,3.), (-1.,-1.,2.8,-.8))),
}


def precision_trial(field, model, pose, *, allow_side=True, hold=.5):
    """Independent 50 Hz post-navigation rehearsal with ideal pose feedback."""
    from vehicle_core.drive import Actuation, PrecisionApproach, motion_step
    from vehicle_core.model import Pose, STOP, wrap
    goal = Pose(*field.goal)
    controller = PrecisionApproach(model, goal, gate=False, station=True, allow_side=allow_side)
    state = Actuation.stopped(model)
    samples = []
    quiet = 0
    failure = 'precision timeout'
    for i in range(3000):
        cmd, done = controller.command(pose, state.twist)
        pose, state, _ = motion_step(model, pose, state, cmd, .02)
        if i % 5 == 0:
            samples.append([pose.x, pose.y, pose.yaw, controller.leg])
        if field.collision(model.footprint, pose.x, pose.y, pose.yaw):
            failure = 'precision footprint contact'
            break
        quiet = quiet+1 if done and cmd == STOP and state.twist == STOP else 0
        if quiet*.02 >= hold:
            failure = None
            break
    center, target = model.center(pose), model.center(goal)
    error = hypot(center.x-target.x, center.y-target.y)
    yaw = wrap(center.yaw-target.yaw)
    if not failure and (error > .003 or abs(yaw) > pi/60):
        failure = 'precision outside center band'
    return dict(passed=not failure, failure=failure, center_error_m=error, yaw_error_rad=yaw,
                elapsed_s=(i+1)*.02, hold_s=quiet*.02, samples=samples)
