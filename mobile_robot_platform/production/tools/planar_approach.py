"""Rest-to-rest differential approach for map-backed Studio rehearsals."""
from copy import deepcopy
from itertools import product
from typing import NamedTuple
from math import atan2, ceil, hypot, pi, sqrt

from vehicle_core.course import DT
from vehicle_core.drive import FINE_XY_M, GATE_YAW_RAD, motion_step
from vehicle_core.model import Pose, STOP, Twist


class _Timing(NamedTuple):
    """Fractions of a rest-to-rest move. The actual duration follows the drive limits."""
    rise: float
    turn_in: float
    turn_out: float
    straight: float = 0.
    pivot: float = 0.
    bias: float = 0.
    bend: float = 0.


def _profile(np, rel, count, rise, turn_in, turn_out, straight, pivot, bias, bend):
    """Solve heading and travel with the same midpoint integration as motion_step."""
    t = np.arange(count + 1) / count

    def pulse(u, ramp):
        edge = np.clip(np.minimum(u, 1.-u)/ramp, 0., 1.)
        return .5 - .5*np.cos(pi*edge)

    v = pulse(t/(1.-pivot), rise)
    enter = pulse(t/turn_in, .2) * np.exp(-bias*t/turn_in)
    leave = pulse((1.-straight-t)/turn_out, .2)
    if bend:
        # A corner close to a wall may have room to turn at the start but
        # not at the destination. Unwind continuously with distance travelled.
        def ramp(x):
            return .5 - .5*np.cos(pi*np.clip(x, 0., 1.))
        v = ramp(t/rise)*ramp((1.-pivot-t)/(rise/2))
        enter = ramp(t/(.7*turn_in))*ramp((1.-t/turn_in)/.25)
        leave = pulse((1.-t)/turn_out, .25)
    # Both endpoints are exact stops, including after fractional time scaling.
    for signal in (v, enter, leave):
        signal[0] = signal[-1] = 0.
    enter /= enter.sum()
    leave /= leave.sum()
    if bend:
        leave = (1.-bend)*leave + bend*(2*v/v.sum()-enter)
    ds = (v[1:]+v[:-1])/2
    first, last = (enter[1:]+enter[:-1])/2, (leave[1:]+leave[:-1])/2
    a, b = np.cumsum(first)-first/2, np.cumsum(last)-last/2
    direction = 1 if rel.x < 0 else -1
    bearing = atan2(-rel.y*direction, abs(rel.x))
    heading = bearing
    # Changing the intermediate heading changes the bearing of the whole
    # displacement. Solve the lateral residual before scaling the travel.
    for _ in range(7):
        angle = rel.yaw*(1.-a) + heading*(a-b)
        turn = (heading-rel.yaw)*first - heading*last
        steps = ds * np.sinc(turn/(2*pi)) * np.exp(1j*(angle-bearing))
        delta = steps.sum()
        if abs(delta.imag) < 1e-11:
            break
        derivative = steps.real @ (a-b)
        if derivative <= 0:
            return None
        heading -= delta.imag / derivative
    else:
        return None
    if delta.real <= 0 or abs(heading) > pi/2:
        return None
    speed = v * (direction*hypot(rel.x, rel.y) / (delta.real*DT))
    omega = ((heading-rel.yaw)*enter - heading*leave)/DT
    return speed, omega


def _commands(model, np, rel, timing):
    limit = min(model.fine_speed, model.forward if rel.x < 0 else model.reverse)
    if limit <= 0:
        return
    count = max(30, ceil(hypot(rel.x, rel.y)/(limit*DT)))
    for _ in range(4):
        if count*DT > 30:
            return
        values = _profile(np, rel, count, *timing)
        if values is None:
            return
        speed, omega = values
        stretch = max(abs(speed).max()/limit, abs(omega).max()/min(.35, model.yaw_rate),
                      sqrt(abs(np.diff(speed)).max()/(DT*model.linear_accel)),
                      sqrt(abs(np.diff(omega)).max()/(DT*model.angular_accel)))
        if stretch <= 1.:
            return [Twist(float(v), float(w)) for v,w in zip(speed[1:], omega[1:])]
        count = ceil(count*stretch) + 1


def _two_strokes(np, model, rel, shapes, count):
    """Solve both signed stroke lengths from the desired axle displacement.

    A large lateral error may require changing direction. The two pulses
    meet at zero longitudinal speed, with a continuous steering motion.
    Evaluate the whole family at once before checking the best on the map.
    """
    t = np.arange(count+1)/count
    left, right, split, span = shapes.T[:, :, None]
    def ramp(u):
        return .5-.5*np.cos(pi*np.clip(u, 0., 1.))
    def angular(a, b):
        u = (t-a)/(b-a)
        w = ramp(2*u)*ramp(2*(1.-u))
        return w/w.sum(axis=-1, keepdims=True)
    def mid(signal):
        return .5*(signal[:, :-1]+signal[:, 1:])
    one = ramp(t/.1)*ramp((split-t)/.12)
    two = ramp((t-split)/.12)*ramp((1.-t)/.1)
    first, last = split-span/2, split+span/2
    w = (left-rel.yaw)*angular(0., first)+(right-left)*angular(first, last)-right*angular(.7, 1.)
    dyaw = mid(w)
    yaw = rel.yaw+np.cumsum(dyaw, axis=1)
    rot = np.exp(1j*(yaw-dyaw/2))*np.sinc(dyaw/(2*pi))
    a, b = ((mid(x)*rot).sum(axis=1, keepdims=True) for x in (one, two))
    target = -complex(rel.x, rel.y)
    det = (a.conj()*b).imag
    det = np.where(abs(det) < 1e-10, np.inf, det)
    v = (one*(target.conjugate()*b).imag + two*(a.conj()*target).imag)/det
    axle = np.cumsum(rot*mid(v), axis=1)-target
    offset = complex(model.center_x, model.center_y)
    center = axle+offset*(np.exp(1j*yaw)-1.)
    initial = abs(offset*(np.exp(1j*rel.yaw)-1.)-target)
    drift = np.maximum(0., np.diff(abs(center), axis=1, prepend=initial)).sum(axis=1)
    duration = count*np.maximum.reduce([
        abs(v).max(axis=1)/model.fine_speed, abs(w).max(axis=1)/min(.35, model.yaw_rate),
        np.sqrt(abs(np.diff(v)).max(axis=1)/model.linear_accel),
        np.sqrt(abs(np.diff(w)).max(axis=1)/model.angular_accel)])
    drift[(duration > 15.) | (v.max(axis=1) <= 0.) | (v.min(axis=1) >= 0.)] = np.inf
    return drift, duration, v, w


def _compact_turn(np, model, rel):
    """Bound the search to a local correction and rank by outward travel, then time."""
    sign = 1 if rel.y >= 0. else -1
    angles = np.deg2rad(np.arange(5, 46, 5))*sign
    shapes = np.array([s for s in product(-angles, angles, (.35,.4,.45,.5,.55), (.3,.4,.5))
                       if s[2]+s[3]/2 <= .7])
    for step in (2.5, 1., .5, 0.):
        drift, seconds, _, _ = _two_strokes(np, model, rel, shapes, 100)
        best = np.argsort(drift + FINE_XY_M*seconds/2)[:8]
        if not np.isfinite(drift[best[0]]):
            return
        shapes = shapes[best]
        if not step:
            break
        da = np.deg2rad(step)
        ds = step/100
        offsets = np.array(list(product((-da,0,da), (-da,0,da), (-ds,0,ds), (-ds,0,ds))))
        shapes = np.unique((shapes[:,None,:]+offsets).reshape(-1,4), axis=0)
        mid, span = shapes[:,2], shapes[:,3]
        shapes = shapes[(mid-span/2 > .07) & (mid+span/2 <= .7)]
    for shape, estimate in zip(shapes, seconds[best]):
        if not 0. < estimate <= 15.:
            continue
        count = max(60, ceil(estimate/DT)+3)
        outward, duration, v, w = _two_strokes(np, model, rel, shape[None,:], count)
        if outward[0] <= FINE_XY_M and duration[0] <= count*DT:
            return [Twist(float(x/DT), float(y/DT)) for x,y in zip(v[0,1:], w[0,1:])]


def _preview(field, model, pose, state, commands, straight, setup=0, *, insert=None):
    target = field.destination
    direction = deepcopy(field.direction)
    radius = max(hypot(abs(x)+field.margin, abs(y)+field.margin) for x,y in model.footprint)
    center = model.center(pose)
    distance = hypot(center.x-target.x, center.y-target.y)
    outward = 0.
    if insert is None:
        insert = setup + ceil((len(commands)-setup)*(1.-straight))
    # Keep a straight run-in, scaled down when the handoff is already close.
    run_in = min(.04, distance/4)
    if field.auto_axis:
        # A map point has no machine face. Leave a full-speed braking
        # distance and one replay interval at the requested heading.
        run_in = min(run_in, model.fine_speed**2/(2*model.linear_accel)+5*DT*model.fine_speed)
    for i, cmd in enumerate(commands):
        before = state.twist
        if i == setup and before != STOP:
            return
        if i == insert:
            aligned = target.inverse().compose(center)
            if (abs(aligned.y) > FINE_XY_M or abs(aligned.yaw) > GATE_YAW_RAD
                    or not run_in <= -aligned.x <= field.entry['back_m']):
                return
        if i >= insert and (before.w or cmd.w or cmd.v < 0):
            return
        next_pose, state, _ = motion_step(model, pose, state, cmd, DT)
        if state.twist != cmd:
            return
        sweep = DT*(max(before.speed, cmd.speed) + radius*max(abs(before.w),abs(cmd.w)))
        if not field.map.footprint_free(center, model, field.margin+sweep):
            return
        pose = next_pose
        center = model.center(pose)
        if direction and direction.visit('motion', center.x, center.y):
            return
        remaining = hypot(center.x-target.x, center.y-target.y)
        if i >= setup:
            outward += max(0., remaining-distance)
        if outward > FINE_XY_M:
            return
        distance = remaining
    if state.twist != STOP or distance > FINE_XY_M or abs(target.inverse().compose(center).yaw) > GATE_YAW_RAD:
        return
    return commands, insert, setup


def _short_adjustment(field, model, pose, state, timing):
    """For an automatic point only, use the shortest safe longitudinal setup.

    Keep the measured yaw and ramp reverse speed from and to zero. Never
    search beyond one map cell or a quarter of the remaining distance.
    """
    target = model.base(field.destination)
    center = model.center(pose)
    remaining = hypot(center.x-field.destination.x, center.y-field.destination.y)
    limit = min(field.map.resolution, remaining/4)
    speed = min(model.reverse, model.fine_speed)
    np = field.np
    for fraction in (1/8, 1/4, 1/2, 1.):
        length = fraction*limit
        count = max(4, ceil(max(2*length/speed, sqrt(2*pi*length/model.linear_accel))/DT)+1)
        if count*DT > 5:
            break
        rel = target.inverse().compose(pose.compose(Pose(-length, 0., 0.)))
        commands = _commands(model, np, rel, timing)
        if not commands:
            continue
        rates = (np.cos(2*pi*np.arange(1,count+1)/count)-1)*length/(count*DT)
        rates[-1] = 0.
        adjust = [Twist(float(v), 0.) for v in rates]
        plan = _preview(field, model, pose, state, adjust+commands, timing.straight, setup=count)
        if plan:
            return plan


def _free_gate(field, model, pose, state, rel):
    """Join a checked free-station stroke without first backing away.

    A differential base can pivot about its axle, not about the chassis
    centre. Validate the whole centre trajectory, including both turns.
    """
    from math import cos
    from vehicle_core.model import wrap
    start = model.center(pose)
    distance = hypot(start.x-field.destination.x, start.y-field.destination.y)
    run = min(.04, distance/4) + FINE_XY_M
    if run > field.entry['back_m'] or -rel.x <= run:
        return
    heading = atan2(-rel.y, -rel.x-run)
    first = wrap(heading-rel.yaw)
    if abs(first) > pi/2:
        return
    def stroke(amount, turning=False):
        if not amount:
            return []
        speed = min(.35, model.yaw_rate) if turning else min(model.fine_speed, model.forward)
        accel = model.angular_accel if turning else model.linear_accel
        n = max(4, ceil(max(2*abs(amount)/speed, sqrt(2*pi*abs(amount)/accel))/DT)+1)
        if n*DT > 30:
            return None
        rates = [(1-cos(2*pi*i/n))*amount/(n*DT) for i in range(1,n)] + [0.]
        return [Twist(w=v) if turning else Twist(v=v) for v in rates]
    segments = (stroke(first, True), stroke(hypot(rel.x+run, rel.y)), stroke(-heading, True), stroke(run))
    if any(s is None for s in segments) or sum(map(len, segments))*DT > 30:
        return
    commands = [cmd for segment in segments for cmd in segment]
    return _preview(field, model, pose, state, commands, 0., insert=len(commands)-len(segments[-1]))


def smooth_approach(field, model, pose, state):
    """Prefer a single closing motion. Check the full sweep before executing."""
    if (model.name != 'differential' or state.twist != STOP
            or not hasattr(field, 'map') or not hasattr(field, 'np')):
        return
    entry = field.entry
    if entry:
        if not (entry.get('strategy') == 'normal' or
                (field.auto_axis and entry.get('strategy') == 'point_axis')):
            return
        if entry['lateral_m'] or entry['back_m'] <= 0:
            return
    elif field.station:
        return
    rel = model.base(field.destination).inverse().compose(pose)
    if abs(rel.x) < FINE_XY_M or abs(rel.yaw) > pi/2 or (entry and rel.x >= 0):
        return
    if entry and not field.station and entry.get('strategy') == 'normal':
        # Preserve the frozen gate for a straight or already aligned entry.
        if (getattr(field, 'join_free_stroke', False) and abs(rel.y) > FINE_XY_M
                and abs(rel.yaw) > GATE_YAW_RAD):
            return _free_gate(field, model, pose, state, rel)
        return
    if entry:
        # Reserve the end of the stroke for straight travel at the final yaw.
        timings = (_Timing(.1, .2, .2, straight=1/3), _Timing(.15, .2, .2, straight=.5))
        if field.auto_axis:
            # Unwind earlier in a narrowing aisle, without a fixed dock stroke.
            timings += (_Timing(.03, .15, .65, straight=.08),)
    elif rel.x * model.center_x < 0:
        # When travelling axle-last, taper translation throughout the turn.
        timings = (_Timing(.2, .3, .3), _Timing(.45, .4, .4, pivot=.2, bias=1.))
    else:
        # A centre behind the axle may swing out during an in-place turn.
        # Try translating through the turn, then taper speed before the last pivot.
        timings = (_Timing(.2, .3, .3), _Timing(.2, .55, .35, pivot=.25, bias=2.),
                   _Timing(.2, 2/3, 1/3, pivot=.2, bias=3.), _Timing(.2, .2, .2, pivot=.2, bend=.2))
    for timing in timings:
        commands = _commands(model, field.np, rel, timing)
        if commands:
            plan = _preview(field, model, pose, state, commands, timing.straight)
            if plan:
                return plan
    if entry and field.auto_axis and model.reverse > 0:
        return _short_adjustment(field, model, pose, state, timings[-1])
    if not entry and model.reverse and abs(rel.y) > FINE_XY_M:
        commands = _compact_turn(field.np, model, rel)
        if commands:
            return _preview(field, model, pose, state, commands, 0.)
