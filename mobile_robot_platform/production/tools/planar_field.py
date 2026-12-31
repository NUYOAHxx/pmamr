"""Synthetic navigation fixtures, metres in the map frame. No ROS dependencies."""
from itertools import pairwise
from collections import deque
from dataclasses import dataclass
from math import ceil, cos, sin, pi, inf, hypot, atan2


from vehicle_core.course import SITE_MIN_STATIC_M as STANDARD_CLEARANCE_M
from vehicle_core.course import SETTLED_SECONDS as PROJECT_HOLD_S, SITE_HEARTBEAT_S as HEARTBEAT_S
PRECISION_TIMEOUT_S = 40.


class ManeuverHeartbeat(RuntimeError):
    """A live playback stall must fail the maneuver and preserve the partial run."""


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
        margin = self.margin + (1e-9 if self.margin > 0 else 0.)
        if any(max(abs(u), abs(v)) >= 5-margin for u,v in points):
            return True
        for x0,y0,x1,y1 in self.boxes:
            # Conservative square expansion for the safety check only. The map
            # and laser still describe the actual unexpanded obstacles.
            x0, y0, x1, y1 = x0-margin, y0-margin, x1+margin, y1+margin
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
    result['reverse_total_m'] = sum(max(0., -b[4])*(b[0]-a[0]) for a,b in pairwise(trace))
    if tracking_since is not None:
        active = [r for r in trace if r[0] >= tracking_since]
        if active:
            inverse = target.inverse()
            along = [inverse.compose(model.center(Pose(*r[1:4]))).x for r in active]
            result.update(terminal_active=True, terminal_samples=len(active),
                          overshoot_m=max(0., max(along)),
                          reverse_m=sum(max(0.,-b[4])*(b[0]-a[0]) for a,b in pairwise(active)))
    return result


def aligned_insertion(field, model, pose):
    from vehicle_core.drive import FINE_XY_M, GATE_YAW_RAD
    entry = field.entry
    if (not entry or entry['lateral_m'] or entry['back_m'] <= 0
            or not (getattr(field, 'auto_axis', False) or entry.get('strategy') == 'normal')):
        return False
    relative = field.destination.inverse().compose(model.center(pose))
    return (-entry['back_m'] <= relative.x <= 0 and abs(relative.yaw) <= GATE_YAW_RAD
            and abs(relative.y) + abs(relative.x * relative.yaw) <= FINE_XY_M / 2)


def insertion_goal(field, model, pose, allow_side):
    """An automatic free gate can be joined partway along its checked stroke."""
    from vehicle_core.model import Pose
    goal = Pose(*field.goal)
    entry = getattr(field, 'entry', None)
    if (not allow_side or not model.holonomic or not entry or not entry.get('automatic')
            or field.station or entry.get('strategy') != 'normal' or entry['lateral_m']):
        return goal
    along = field.destination.inverse().compose(model.center(pose)).x
    if not -entry['back_m'] < along <= 0:
        return goal
    # Keep the original goal, gate and exit in the packet. Correct the
    # lateral offset where the vehicle stopped, then finish the shorter stroke.
    from tools.planar_guard import lateral_approach_free
    join = model.base(field.destination.compose(Pose(along, 0., 0.)))
    return join if lateral_approach_free(field, pose, join) else goal


def precision_trial(field, model, pose, **options):
    """Solo callers consume the same proposals without a shared-world barrier."""
    steps = precision_steps(field, model, pose, **options)
    while True:
        try:
            next(steps)
        except StopIteration as complete:
            return complete.value


def precision_steps(field, model, pose, *, allow_side=True, hold=.5, initial=None, tolerance=None, on_step=None,
                    start_observer=None):
    """Independent 60 Hz post-navigation rehearsal with ideal pose feedback."""
    from vehicle_core.drive import Actuation, PrecisionApproach, motion_step, FINE_XY_M, FINE_YAW_RAD
    from tools.planar_approach import smooth_approach
    from vehicle_core.nav_config import NATIVE_TARGET
    from vehicle_core.course import DT
    from vehicle_core.model import Pose, STOP, wrap
    goal = insertion_goal(field, model, pose, allow_side)
    entry = getattr(field, 'entry', None)
    station = getattr(field, 'station', True)
    free_gate = bool(entry and not station and entry.get('strategy') == 'normal')
    gate_error = None
    if entry and entry.get('strategy') in ('corridor-v1', 'turn-v1'):
        # Nav2 approached the destination axle along the corridor. Measure its
        # handoff separately, then close the loop on the unmodified destination.
        center = model.center(pose)
        gate_error = hypot(center.x-entry['gate'][0], center.y-entry['gate'][1])
        goal = model.base(field.destination)
        entry = None
    pose_free = getattr(field, 'pose_free', None)
    # A free stop can correct lateral error at a map-checked pivot without
    # reserving the fixed backoff of an equipment face.
    free_pivot = bool(entry and model.name == 'differential' and
                      (entry.get('strategy') == 'point_axis' or (free_gate and pose_free)))
    controller = PrecisionApproach(model, goal, gate=bool(entry), station=station,
                                   free_pivot=free_pivot, allow_side=allow_side, pose_free=pose_free)
    state = initial if initial is not None else Actuation.stopped(model)
    limit_xy, limit_yaw = tolerance or (NATIVE_TARGET['goal_xy_m'], NATIVE_TARGET['goal_yaw_rad'])
    initial_error = (field.destination if free_gate else model.center(goal)).inverse().compose(model.center(pose))
    arrived = ((not entry or free_gate) and hasattr(field, 'destination') and state.twist == STOP
               and hypot(initial_error.x, initial_error.y) <= min(limit_xy, FINE_XY_M)
               and abs(initial_error.yaw) <= min(limit_yaw, FINE_YAW_RAD))
    joined = bool(entry and not arrived and state.twist == STOP and aligned_insertion(field, model, pose))
    curve = None if joined or arrived else smooth_approach(field, model, pose, state)
    curve_steps = []
    insertion_start = None
    if entry and (curve or arrived):
        center = model.center(pose)
        gate_error = hypot(center.x-entry['gate'][0], center.y-entry['gate'][1])
        goal = model.base(field.destination)
        entry = None
    samples = []
    quiet = 0
    corrected = False
    failure = None if joined else 'precision timeout'
    # Match the formal 40 s fine phase at the real chain's 60 Hz frame cadence.
    dt = DT
    # Keep both endpoints of the final hold at full rate, independently of the 12 Hz replay.
    start_base = [pose.x, pose.y, pose.yaw]
    tail = deque(maxlen=ceil(hold / dt) + 1)
    tick = 0
    destination = field.destination if entry else model.center(goal)
    start_distance = peak_distance = 0.
    reverse_distance = 0.
    previous_v = state.twist.v

    def record(phase=None):
        nonlocal start_distance, peak_distance, reverse_distance, previous_v
        center = model.center(pose)
        distance = hypot(center.x-destination.x, center.y-destination.y)
        if not tick:
            start_distance = distance
        peak_distance = max(peak_distance, distance)
        v = state.twist
        if tick:
            reverse_distance += max(0., -(v.v if model.steering else (previous_v+v.v)/2))*dt
        previous_v = v.v
        tail.append([tick, pose.x, pose.y, pose.yaw, v.v, v.w, v.vy])
        if on_step and phase:
            on_step('precision', phase, pose, v, destination)

    record()
    if start_observer:
        # Profile search and swept-clearance checks happen while stationary.
        # Start the 60 Hz clock before the first motion step, never mid-run.
        on_step = start_observer()
    steps = round(PRECISION_TIMEOUT_S / dt)
    for i in range(0 if joined else steps + int(hold/dt) + 1):
        if i >= steps and not quiet:
            break
        if arrived:
            cmd, done = STOP, True
            controller.leg = 'hold'
        elif curve:
            commands, insert, setup = curve
            done = i >= len(commands)
            cmd = STOP if done else commands[i]
            if i == insert and not done:
                insertion_start = [pose.x, pose.y, pose.yaw]
            controller.leg = ('adjust' if i < setup else
                              'insert' if insert < len(commands) and i >= insert else 'curve')
        else:
            cmd, done = controller.command(pose, state.twist, finishing=not entry and i*dt >= PRECISION_TIMEOUT_S - 1)
        if controller.leg == 'blocked':
            failure = 'precision no clear approach'
            break
        before = state.twist
        pose, state, bound = motion_step(model, pose, state, cmd, dt)
        yield pose, state, bound, controller.leg
        if curve and not done:
            curve_steps.append([state.twist.v, state.twist.w])
        corrected |= state.twist != STOP
        contact = field.collision(model.footprint, pose.x, pose.y, pose.yaw)
        tick += 1
        try:
            record(controller.leg)
        except ManeuverHeartbeat as exc:
            samples.append([pose.x, pose.y, pose.yaw, controller.leg])
            failure = str(exc)
            break
        if i % 5 == 0:
            samples.append([pose.x, pose.y, pose.yaw, controller.leg])
        if contact:
            failure = 'precision static clearance' if getattr(field, 'clearance_failure', None) else 'precision footprint contact'
            break
        quiet = quiet+1 if done and before == cmd == state.twist == STOP else 0
        if quiet*dt >= hold:
            failure = None
            break
    center, target = model.center(pose), model.center(goal)
    if entry:
        from vehicle_core.slot import straight
        nominal = model.center(Pose(*field.goal))
        gate_error = hypot(center.x-nominal.x, center.y-nominal.y)
        target = field.destination
        if not failure:
            slope = -entry['lateral_m']/entry['back_m']
            axial = entry.get('strategy') == 'point_axis'
            phase = 'reverse_insert' if axial and entry['back_m'] < 0 else 'insert'
            limit = hypot(entry['back_m'],entry['lateral_m']) / min(
                model.fine_speed,model.reverse,model.lateral if slope else model.forward) + 15
            failure = 'insert timeout'
            quiet = 0
            for step in range(int(limit/dt)):
                try:
                    cmd = straight(model, model.center(pose), target, phase, slope,
                                   xy_tolerance=limit_xy if axial else None)
                except ValueError as exc:
                    failure = 'insert: '+str(exc)
                    break
                before = state.twist
                pose, state, bound = motion_step(model, pose, state, cmd, dt)
                yield pose, state, bound, phase
                corrected |= state.twist != STOP
                contact = field.collision(model.footprint, pose.x, pose.y, pose.yaw)
                tick += 1
                try:
                    record(phase)
                except ManeuverHeartbeat as exc:
                    samples.append([pose.x, pose.y, pose.yaw, phase])
                    failure = str(exc)
                    break
                if step % 5 == 0:
                    samples.append([pose.x, pose.y, pose.yaw, phase])
                if contact:
                    failure = 'insert static clearance' if getattr(field, 'clearance_failure', None) else 'insert footprint contact'
                    break
                quiet = quiet+1 if before == cmd == state.twist == STOP else 0
                if quiet*dt >= hold:
                    failure = None
                    break
            center = model.center(pose)
    error = hypot(center.x-target.x, center.y-target.y)
    yaw = wrap(center.yaw-target.yaw)
    if not failure and (error > limit_xy or abs(yaw) > limit_yaw):
        failure = 'precision outside center band'
    return dict(passed=not failure, failure=failure, center_error_m=error, yaw_error_rad=yaw,
                start_distance_m=start_distance, peak_distance_m=peak_distance, reverse_m=reverse_distance,
                elapsed_s=tick*dt, corrected=corrected, gate_error_m=gate_error, hold_s=quiet*dt,
                start_base=start_base, hold_samples=list(tail), joined_insertion=joined, smooth_approach=bool(curve),
                **(dict(curve_steps=curve_steps, insert_from=curve[1], approach_from=curve[2],
                        insertion_start=insertion_start) if curve else {}),
                final_base=[pose.x, pose.y, pose.yaw], final_steers=list(state.steers), samples=samples)


def departure_trial(field, model, fine, hold=.5, *, on_step=None, alignment=None):
    """Reverse the frozen insertion, pivot at the gate, back out along the machine."""
    from vehicle_core.course import DT
    from vehicle_core.drive import Actuation, motion_step
    from vehicle_core.model import Pose, STOP
    from vehicle_core.slot import departure, rotate, straight
    if not fine['passed'] or fine['hold_s'] < hold or not field.entry or not field.entry.get('turn_rad'):
        raise ValueError('departure requires a settled insertion')
    # Both gates are centres. Use the same frozen pivot for prediction and execution.
    gate = Pose(*field.entry.get('exit_gate', field.entry['gate']))
    turn = field.entry['turn_rad']
    slope = -field.entry['lateral_m'] / field.entry['back_m']
    pivot, end = departure(model, gate, turn)
    pose = Pose(*fine['final_base'])
    state = Actuation.stopped(model)
    state = Actuation(STOP, state.rates, tuple(fine['final_steers']), 'stopped')
    elapsed = reverse = 0.
    samples = [[pose.x, pose.y, pose.yaw, 'exit']]
    def finish(reason=None):
        return dict(passed=reason is None, failure=reason, samples=samples, elapsed_s=elapsed,
                    reverse_m=reverse, final_base=[pose.x, pose.y, pose.yaw], final_steers=list(state.steers))
    phases = [('exit', gate), ('turn', pivot), ('depart', end)]
    if alignment:
        origin = Pose(*alignment['origin'])
        aligned = Pose(origin.x, origin.y, origin.yaw + alignment['turn'])
        phases.append(('align', model.center(aligned)))
    for phase, target in phases:
        if phase == 'align' and not max(abs(pose.x-origin.x), abs(pose.y-origin.y),
                                        abs(pose.yaw-origin.yaw)) <= 1e-10:
            return finish('align: departure pose changed')
        quiet = 0
        limit = 60.
        if phase == 'exit' and 'exit_gate' in field.entry:
            # A 4 m reverse at 50 mm/s alone takes 80 s. Retain the same
            # settling allowance as insertion, without changing speed or hold.
            distance = hypot(gate.x-field.destination.x, gate.y-field.destination.y)
            limit = max(limit, distance / min(model.fine_speed, model.reverse) + 15)
        for step in range(round(limit / DT)):
            try:
                if phase == 'align':
                    cmd = rotate(model, pose, aligned, alignment['turn'])
                elif phase == 'turn':
                    cmd = rotate(model, pose, model.base(pivot), turn)
                else:
                    cmd = straight(model, model.center(pose), target, phase, slope if phase == 'exit' else 0.)
                before = state.twist
                pose, state, _ = motion_step(model, pose, state, cmd, DT)
            except ValueError as exc:
                return finish(f'{phase}: {exc}')
            elapsed += DT
            reverse += max(0., -state.twist.v) * DT
            if on_step:
                try:
                    on_step('departure', phase, pose, state.twist, target)
                except ManeuverHeartbeat as exc:
                    samples.append([pose.x, pose.y, pose.yaw, phase])
                    return finish(str(exc))
            if step % 5 == 0:
                samples.append([pose.x, pose.y, pose.yaw, phase])
            if field.collision(model.footprint, pose.x, pose.y, pose.yaw):
                return finish(f'{phase}: static clearance or contact')
            quiet = quiet+1 if before == cmd == state.twist == STOP else 0
            if quiet * DT >= hold:
                samples.append([pose.x, pose.y, pose.yaw, phase])
                break
        else:
            return finish(f'{phase}: timeout')
    return finish()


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
