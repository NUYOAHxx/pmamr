"""Synthetic navigation fixtures, metres in the map frame. No ROS dependencies."""
from dataclasses import dataclass
from math import cos, sin, pi, inf, hypot, atan2


STANDARD_CLEARANCE_M = .1


@dataclass(frozen=True)
class Field:
    goal: tuple
    boxes: tuple = ()  # axis-aligned rectangles: left, bottom, right, top

    margin: float = 0.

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
        if any(max(abs(u), abs(v)) >= 5-self.margin for u,v in points):
            return True
        for x0,y0,x1,y1 in self.boxes:
            # Conservative square expansion for the safety check only. The map
            # and laser still describe the actual unexpanded obstacles.
            x0, y0, x1, y1 = x0-self.margin, y0-self.margin, x1+self.margin, y1+self.margin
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


def navigation_outcome(model, goal, trace, tracking_since=None):
    """Measured centre after FollowPath, before any independent correction."""
    from vehicle_core.model import Pose, wrap
    target = model.center(goal)
    end = model.center(Pose(*trace[-1][1:4]))
    result = dict(center_error_m=hypot(end.x-target.x, end.y-target.y),
                  yaw_error_rad=wrap(end.yaw-target.yaw), terminal_active=False)
    # Whole-run reverse travel, not the optional terminal controller's window.
    result['reverse_total_m'] = sum(max(0., -b[4])*(b[0]-a[0]) for a,b in zip(trace,trace[1:]))
    if tracking_since is not None:
        active = [r for r in trace if r[0] >= tracking_since]
        if active:
            inverse = target.inverse()
            along = [inverse.compose(model.center(Pose(*r[1:4]))).x for r in active]
            result.update(terminal_active=True, terminal_samples=len(active),
                          overshoot_m=max(0., max(along)),
                          reverse_m=sum(max(0.,-b[4])*(b[0]-a[0]) for a,b in zip(active,active[1:])))
    return result


def precision_trial(field, model, pose, *, allow_side=True, hold=.5, initial=None, tolerance=None):
    """Independent 60 Hz post-navigation rehearsal with ideal pose feedback."""
    from vehicle_core.drive import Actuation, PrecisionApproach, motion_step
    from vehicle_core.nav_config import NATIVE_TARGET
    from vehicle_core.course import DT
    from vehicle_core.model import Pose, STOP, wrap
    goal = Pose(*field.goal)
    entry = getattr(field, 'entry', None)
    controller = PrecisionApproach(model, goal, gate=bool(entry), station=getattr(field, 'station', True), allow_side=allow_side)
    state = initial if initial is not None else Actuation.stopped(model)
    samples = []
    quiet = 0
    corrected = False
    failure = 'precision timeout'
    # Match the formal 40 s fine phase at the real chain's 60 Hz frame cadence.
    dt = DT
    steps = round(40 / dt)
    for i in range(steps + int(hold/dt) + 1):
        if i >= steps and not quiet:
            break
        cmd, done = controller.command(pose, state.twist, finishing=not entry and i*dt >= 39)
        pose, state, _ = motion_step(model, pose, state, cmd, dt)
        corrected |= state.twist != STOP
        if i % 5 == 0:
            samples.append([pose.x, pose.y, pose.yaw, controller.leg])
        if field.collision(model.footprint, pose.x, pose.y, pose.yaw):
            failure = 'precision static clearance' if getattr(field, 'clearance_failure', None) else 'precision footprint contact'
            break
        quiet = quiet+1 if done and cmd == STOP and state.twist == STOP else 0
        if quiet*dt >= hold:
            failure = None
            break
    elapsed = (i+1)*dt
    center, target = model.center(pose), model.center(goal)
    gate_error = None
    if entry:
        from vehicle_core.slot import straight
        gate_error = hypot(center.x-target.x,center.y-target.y)
        target = field.destination
        if not failure:
            slope = -entry['lateral_m']/entry['back_m']
            limit = hypot(entry['back_m'],entry['lateral_m']) / min(
                model.fine_speed,model.reverse,model.lateral if slope else model.forward) + 15
            failure = 'insert timeout'
            quiet = 0
            for step in range(int(limit/dt)):
                try:
                    cmd = straight(model, model.center(pose), target, 'insert', slope)
                except ValueError as exc:
                    failure = 'insert: '+str(exc)
                    break
                pose, state, _ = motion_step(model, pose, state, cmd, dt)
                elapsed += dt
                if step % 5 == 0:
                    samples.append([pose.x, pose.y, pose.yaw, 'insert'])
                if field.collision(model.footprint, pose.x, pose.y, pose.yaw):
                    failure = 'insert static clearance' if getattr(field, 'clearance_failure', None) else 'insert footprint contact'
                    break
                quiet = quiet+1 if cmd == STOP and state.twist == STOP else 0
                if quiet*dt >= hold:
                    failure = None
                    break
            center = model.center(pose)
    error = hypot(center.x-target.x, center.y-target.y)
    yaw = wrap(center.yaw-target.yaw)
    limit_xy, limit_yaw = tolerance or (NATIVE_TARGET['goal_xy_m'], NATIVE_TARGET['goal_yaw_rad'])
    if not failure and (error > limit_xy or abs(yaw) > limit_yaw):
        failure = 'precision outside center band'
    return dict(passed=not failure, failure=failure, center_error_m=error, yaw_error_rad=yaw,
                elapsed_s=elapsed, corrected=corrected, gate_error_m=gate_error, hold_s=quiet*dt, final_base=[pose.x, pose.y, pose.yaw], samples=samples)


MOTION_FIELDS = ('forward', 'reverse', 'lateral', 'yaw_rate', 'linear_accel', 'angular_accel', 'fine_speed')


def trial_model(name, motion):
    """Apply motion limits only; reference geometry and wheel construction stay fixed."""
    from vehicle_core.model import load_model
    if not isinstance(motion, dict) or motion.keys() - set(MOTION_FIELDS):
        raise ValueError('二维试验只允许覆盖运动参数')
    if name == 'carter':
        from vehicle_core.carter import navigation_model
        if motion:
            raise ValueError('Carter 原车标定只读')
        return navigation_model()
    return load_model({'model': name, 'overrides': motion})
