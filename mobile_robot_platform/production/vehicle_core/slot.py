"""Freeze a map-checked approach before navigation. Execute it from measured poses."""
from math import hypot, pi, sqrt

from vehicle_core.model import Pose, Twist, STOP, wrap


def entry(goal, distance, lateral=0.):
    return goal.compose(Pose(-distance, lateral, 0.))


def departure(model, gate, turn):
    """Pivot around the actual control origin and back out along the rod."""
    pivot = model.base(gate).compose(Pose(0.,0.,turn))
    length = model.envelope[2]-model.envelope[0]
    return model.center(pivot), model.center(pivot.compose(Pose(-length,0.,0.)))


def reference(case,phase):
    if phase in ('insert','settle'):
        return case.goal
    if case.turn and phase in ('turn','depart','done'):
        pivot,end = departure(case.model,case.nav_goal,case.turn)
        return pivot if phase=='turn' else end
    return case.nav_goal


def turn_clear(grid, model, gate, turn, margin):
    pivot, _ = departure(model,gate,turn)
    half = (model.envelope[2]-model.envelope[0])/2
    if not grid.footprint_free(entry(pivot,half),model,margin,longitudinal=half):
        return False
    # Each midpoint covers a 2-degree interval including the padded corners.
    radius = max(hypot(abs(x)+margin,abs(y)+margin) for x,y in model.footprint)
    base = model.base(gate)
    def interval(angle, half, depth):
        center = model.center(base.compose(Pose(0,0,angle)))
        if grid.footprint_free(center,model,margin+radius*half):
            return True
        if not depth or not grid.footprint_free(center,model,margin):
            return False
        return (interval(angle-half/2,half/2,depth-1) and
                interval(angle+half/2,half/2,depth-1))

    for k in range(45):
        if not interval(turn*(k+.5)/45,abs(turn)/90,4):
            return False
    return True


def rotate(model, base, pivot, turn):
    delta = wrap(pivot.yaw-base.yaw)*(1 if turn>0 else -1)
    if hypot(base.x-pivot.x,base.y-pivot.y)>.002 or not -.0006 <= delta <= abs(turn)+.0006:
        raise ValueError('outside turn corridor')
    if delta <= .00015:
        return STOP
    return Twist(w=(1 if turn>0 else -1)*min(.3,model.yaw_rate,2*delta,sqrt(model.angular_accel*delta)))


def clear_peers(model, goal, gate, turn, parked, gap):
    """Cover the three maneuvers with conservative swept boxes in map coordinates."""
    from vehicle_core.traffic import overlap
    from math import ceil
    def free(base,pad):
        box = model.envelope_pose(base)
        return not any(overlap(box,other,gap+pad+.004) for other in parked)
    def translation(a,b):
        n = max(1,ceil(hypot(b.x-a.x,b.y-a.y)/.02))
        dx,dy = (b.x-a.x)/n,(b.y-a.y)/n
        return all(free(model.base(Pose(a.x+dx*(i+.5),a.y+dy*(i+.5),a.yaw)),hypot(dx,dy)/2)
                   for i in range(n))
    if turn is None:
        return translation(goal, gate)
    pivot,end = departure(model,gate,turn)
    radius = max(hypot(*p) for p in model.footprint)
    base = model.base(gate)
    return (translation(goal,gate) and translation(pivot,end) and
            all(free(base.compose(Pose(0,0,turn*(i+.5)/90)),radius*abs(turn)/180) for i in range(90)))


def search(grid, model, goal, preferred, margin, start, capture, parked=(), gap=.01, direction='auto', *, side_sign=0, allow_side=True):
    """Prefer the full normal stroke, then the smallest feasible along-rod offset."""
    from vehicle_core.drive import steer_targets
    if not grid.footprint_free(goal,model,margin+.003):
        raise ValueError('entry footprint is not map-free at final pose with tracking allowance')
    attempts = feasible = peer_conflicts = 0
    turns = {'auto':(pi/2,-pi/2),'left':(pi/2,),'right':(-pi/2,)}[direction]
    zeros = [0.]*len(model.wheels)
    def reachable(cmd):
        return not model.steering or all(steer_targets(model,cmd,zeros))
    if not reachable(Twist(-1.)):
        raise ValueError('blocked relative sweep: cannot steer for departure')
    offsets = (0., .25, -.25, .5, -.5, .75, -.75, 1., -1., 1.5, -1.5, 2., -2.) if model.holonomic and allow_side else (0.,)
    for mm in range(round(preferred*1000), 79, -10):
        back = mm / 1000
        for ratio in offsets:
            if side_sign and ratio*side_sign<.5:
                continue
            attempts += 1
            side = back * ratio
            gate = entry(goal, back, side)
            if hypot(start.x-gate.x, start.y-gate.y) <= capture:
                continue
            if not reachable(Twist(1., vy=-ratio)) or not reachable(Twist(-1., vy=ratio)):
                continue
            # Reserve space at handoff for small alignment corrections. Cover
            # the entire translated rectangle, including the two diagonal edges.
            if not grid.footprint_free(gate, model, margin+.004):
                continue
            if grid.footprint_free(entry(goal, back/2, side/2), model, margin+.003,
                                   longitudinal=back/2, lateral=-side/2):
                feasible += 1
                for turn in turns:
                    if not reachable(Twist(w=turn)):
                        continue
                    if not turn_clear(grid,model,gate,turn,margin+.004):
                        continue
                    if parked and not clear_peers(model,goal,gate,turn,parked,gap):
                        peer_conflicts += 1
                        continue
                    return dict(back_m=back, lateral_m=side, attempts=attempts, turn_rad=turn,
                            strategy=('normal' if not side else
                                      'steer_then_diagonal' if model.steering else 'diagonal'))
    if peer_conflicts:
        raise ValueError('blocked relative sweep: parked vehicle across maneuver')
    if feasible:
        raise ValueError(f'blocked relative sweep: no turn and reverse departure among {feasible} clear entries')
    raise ValueError(f'entry footprint is not map-free or cannot align after {attempts} candidates')


def search_free(grid, model, goal, preferred_mm, margin, start, capture, *, automatic, depart,
                parked=(), gap=.01):
    """Freeze a straight centre-line insertion and, only if needed, its reverse exit."""
    from vehicle_core.drive import steer_targets

    def reachable(cmd):
        return not model.steering or all(steer_targets(model, cmd, [0.] * len(model.wheels)))

    def swept(back):
        return grid.footprint_free(entry(goal, back/2), model, margin+.003, longitudinal=back/2)

    if not reachable(Twist(1.)) or (depart and not reachable(Twist(-1.))):
        raise ValueError('舵轮无法完成工位直线进退')
    if not grid.footprint_free(goal, model, margin+.003):
        raise ValueError('工位终点缺少切入跟踪余量')

    def ingress(mm):
        back = mm / 1000
        gate = entry(goal, back)
        if (hypot(start.x-gate.x, start.y-gate.y) <= capture
                or hypot(start.x-goal.x, start.y-goal.y) <= back + capture
                or not grid.footprint_free(gate, model, margin+.004) or not swept(back)
                or (parked and not clear_peers(model, goal, gate, None, parked, gap))):
            return None
        return dict(strategy='normal', back_m=back, lateral_m=0.,
                    gate=[gate.x, gate.y, gate.yaw], preferred_mm=preferred_mm,
                    **({'automatic': True} if automatic and model.holonomic else {}))

    # Prefer the shortest safe automatic stroke. An explicit preference can
    # shrink, but never put a gate behind the start of a short navigation leg.
    distances = range(80, preferred_mm+1, 10) if automatic else range(preferred_mm, 79, -10)
    for mm in distances:
        plan = ingress(mm)
        if plan:
            break
    else:
        raise ValueError('进站直线净距或接管前导航距离不足')
    if not depart:
        return plan

    turns = [angle for angle in (pi/2, -pi/2, pi/4, -pi/4, pi/6, -pi/6)
             if reachable(Twist(w=angle))]
    from vehicle_core.course import turn_space
    radius = max(hypot(abs(x)+margin+.004, abs(y)+margin+.004) for x, y in model.footprint)

    def exit_at(distance):
        swivel = entry(goal, distance)
        fallback = None
        for turn in turns:
            if (turn_clear(grid, model, swivel, turn, margin+.004)
                    and (not parked or clear_peers(model, goal, swivel, turn, parked, gap))):
                candidate = dict(exit_gate=[swivel.x, swivel.y, swivel.yaw], turn_rad=turn)
                # A safe reverse stroke can still leave the next controller
                # facing a wall. Prefer room to turn about the actual axle
                # without lengthening the exit or overriding a custom stroke.
                if not automatic or turn_space(grid, model.base(departure(model, swivel, turn)[1]), radius):
                    return candidate
                fallback = fallback or candidate
        return fallback

    # A clear pivot beyond an obstacle is unreachable. Test the whole reverse
    # stroke, including the section between the entry gate and the pivot.
    for sw_mm in (mm, *range((mm//50+1)*50, 4001, 50)):
        if not swept(sw_mm / 1000):
            break
        if exit_plan := exit_at(sw_mm / 1000):
            return plan | exit_plan
    # A shorter custom stroke can leave room to turn before a rear wall.
    for shorter in range(mm-10, 79, -10):
        if (candidate := ingress(shorter)) and (exit_plan := exit_at(shorter / 1000)):
            return candidate | exit_plan
    raise ValueError('来路轴线 4 m 内无满足全程净距的退站摆尾点')


def straight(model, center, target, phase, slope=0., *, xy_tolerance=None):
    if phase not in ('insert','reverse_insert','exit','depart') or (slope and not model.holonomic):
        raise ValueError('unsupported bay motion')
    relative = target.inverse().compose(center)
    direction = 1 if phase=='insert' else -1
    length = hypot(1., slope)
    remaining = -(relative.x + slope*relative.y)*direction/length
    cross = (relative.y - slope*relative.x)/length
    if abs(cross)>.002 or abs(relative.yaw)>.0006 or remaining<-.002:
        raise ValueError('outside straight approach corridor')
    # Reserve part of the requested centre tolerance for cross-track error.
    from vehicle_core.drive import FINE_XY_M
    stop_band = FINE_XY_M / 2 if phase in ('insert', 'reverse_insert') else .00005
    if xy_tolerance is not None:
        stop_band = min(stop_band, xy_tolerance / 4)
    if remaining <= stop_band:
        return STOP
    speed = min(model.fine_speed, model.reverse, model.forward, remaining*2)
    if slope:
        speed = min(speed, model.lateral*length/abs(slope))
    vx = direction*speed/length
    return Twist(vx, vy=vx*slope)
