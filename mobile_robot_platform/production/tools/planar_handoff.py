"""Active FollowPath cancellation for independent, map-backed precision stops."""
from copy import copy, deepcopy
from dataclasses import replace
from itertools import pairwise
import math

from tools.planar_field import HEARTBEAT_S, PROJECT_HOLD_S, insertion_goal, precision_steps
from tools.planar_guard import NavigationGuard, braking_arc, corner_radius, lateral_approach_free, swept_free
from vehicle_core.course import DT, FINE_CAPTURE_M
from vehicle_core.drive import Actuation, FINE_XY_M, increment
from vehicle_core.model import MODELS, Pose, STOP, Twist, wrap
from vehicle_core.nav_config import arrival_limits, effective_travel_policy


def eligible(station, entry, controller, tuning):
    # Keep explicit direct-terminal and centre-budget contracts intact.
    return (station is False and (not entry or entry.get('strategy') in ('normal', 'point_axis'))
            and controller in ('graceful', 'dwb', 'mppi', 'rpp')
            and not tuning.get('terminal_range_m') and not tuning.get('rpp_center_budget'))


def distance(model, pose, goal):
    a, b = model.center(pose), model.center(Pose(*goal))
    return math.hypot(a.x-b.x, a.y-b.y)


def progress(model, goal, samples, tracking):
    """Compare best errors over consecutive 0.8 s windows, including pure turns."""
    end = samples[-1][0]
    best = [[math.inf]*3 for _ in range(2)]
    target = model.center(Pose(*goal))
    for s in reversed(samples):
        if s[0] < tracking:
            return
        age = end-s[0]
        values = best[int(age < .8)]
        center = model.center(Pose(*s[1:4]))
        values[0] = min(values[0], math.hypot(center.x-target.x, center.y-target.y))
        values[1] = min(values[1], math.hypot(s[1]-goal[0], s[2]-goal[1]))
        values[2] = min(values[2], abs(wrap(s[3]-goal[2])))
        if age >= 1.6-1e-8:
            break
    else:
        return
    # Scale down the threshold near zero so a slow but converging fine
    # approach is allowed to finish under its own checker.
    gains = [a-b for a,b in zip(*best)]
    # If both position errors are growing beyond the end of the polyline,
    # continuing to improve yaw alone can carry the vehicle out of capture.
    # Check the latest motion too, so a vehicle already returning is left alone.
    last = samples[-1]
    previous = next(s for s in reversed(samples) if end-s[0] >= .25)
    diverging = (max(gains[:2]) < -.001
                 and distance(model, Pose(*last[1:4]), goal) > distance(model, Pose(*previous[1:4]), goal)
                 and math.dist(last[1:3], goal[:2]) > math.dist(previous[1:3], goal[:2]))
    if not diverging and any(gain > max(floor, min(.02*old, cap)) for old, gain, floor, cap in
           zip(best[0], gains, (1e-6, 1e-6, 1e-5), (.001, .001, math.radians(.5)))):
        return
    return dict(distance_gain_m=gains[0], base_gain_m=gains[1], yaw_gain_rad=gains[2],
                diverging=diverging)


def candidate(model, goal, plan, samples, tracking, checker=None):
    """Use only this FollowPath leg. A nearby endpoint alone proves no progress."""
    if not samples:
        return
    last = samples[-1]
    if (checker and math.dist(last[1:3], goal[:2]) <= checker['xy_goal_tolerance']
            and abs(wrap(last[3]-goal[2])) <= checker['yaw_goal_tolerance']):
        # Nav2 may spend another cycle stopping or returning success. Never
        # interrupt a controller already inside both requested pose bands.
        return
    d = distance(model, Pose(*last[1:4]), goal)
    if not d <= FINE_CAPTURE_M or last[0]-tracking < 1.6:
        return
    speed = math.hypot(last[4], last[13])
    stalled = speed <= .002 and abs(last[5]) <= .02
    for s in reversed(samples):
        if (s[0] < tracking or any(v is None or not math.isfinite(v) for v in s[4:16])
                or not all(0 <= age < .2 and s[0]-age >= tracking for age in s[10:13])
                or math.hypot(s[4], s[13]) > .12 or abs(s[5]) > .3):
            return
        stalled &= math.hypot(s[4], s[13]) <= .002 and abs(s[5]) <= .02
        if last[0]-s[0] >= .25-1e-8:
            break
    else:
        return
    if len(plan) < 2 or math.dist(plan[-1], goal[:2]) > .05:
        return
    gains = progress(model, goal, samples, tracking)
    if not gains:
        return
    if (checker and math.dist(last[1:3], goal[:2]) <= checker['xy_goal_tolerance']
            and gains['yaw_gain_rad'] > math.radians(.5)):
        # Small drift inside the checker's position band during a converging
        # final rotation is not a reason to cancel an otherwise healthy goal.
        return
    # Project onto the whole tracked polyline, retaining the earlier branch at ties.
    x, y = last[1:3]
    arc = along = 0.
    offset = math.inf
    for (ax, ay), (bx, by) in pairwise(plan):
        dx, dy = bx-ax, by-ay
        length = math.hypot(dx, dy)
        if length:
            u = min(length, max(0., ((x-ax)*dx+(y-ay)*dy)/length))
            gap = math.hypot(x-ax-u*dx/length, y-ay-u*dy/length)
            if gap < offset-1e-9:
                offset, along = gap, arc+u
            arc += length
    remaining = arc-along
    # Beyond the last vertex, projection distance includes the longitudinal
    # overshoot. Never use this exception beside an intermediate segment.
    diverging = gains.pop('diverging')
    at_end = ((stalled or diverging) and remaining <= 1e-9 and offset <= FINE_CAPTURE_M
              and math.hypot(x-goal[0], y-goal[1]) <= FINE_CAPTURE_M)
    if diverging and not at_end:
        return
    if not ((offset <= .05 or at_end) and remaining <= FINE_CAPTURE_M and along >= .02):
        return
    leg = [s for s in samples if s[0] >= tracking]
    travel = sum(math.dist(a[1:3], b[1:3]) for a,b in pairwise(leg))
    if (math.dist(leg[0][1:3], plan[0]) > .08 or travel < max(.02, .8*along)
            or math.dist(leg[0][1:3], last[1:3]) < .02):
        return
    return dict(reason='overshoot' if diverging else 'stalled' if stalled else 'slow', distance_m=d, remaining_m=remaining,
                speed_mps=speed, angular_rps=last[5], offset_m=offset, **gains)


def reachable(field, pose, velocity, allow_side=True):
    """Check braking, then direct or short axial approaches to the same leg goal."""
    radius = corner_radius(field)
    seconds = braking_arc(field.model, velocity)
    if not swept_free(field, pose, velocity, seconds, radius):
        return False
    start = increment(pose, velocity, seconds)
    if distance(field.model, start, field.goal) > FINE_CAPTURE_M:
        return False
    goal = Pose(*field.goal)
    if not field.pose_free(field.model.base(field.destination)):
        return False
    if field.model.holonomic and allow_side:
        # Match fine_command: keep the current heading while translating to
        # the axle goal, then align in place. A pivot at the start can be unsafe.
        return lateral_approach_free(field, start, insertion_goal(field, field.model, start, allow_side))
    # A direct axle pivot can hit the wall even where a shallower diagonal
    # and a short straight fit. Bound each alternative by the original error.
    budget = distance(field.model, start, field.goal)
    for ratio in (0., -.5, .5, -1., 1.):
        offset = budget*ratio
        join = goal.compose(Pose(offset, 0., 0.))
        dx, dy = join.x-start.x, join.y-start.y
        angle = math.atan2(dy, dx) if dx or dy else start.yaw
        reverse = abs(wrap(angle-start.yaw)) > math.pi/2
        if reverse:
            angle = wrap(angle+math.pi)
        if ((reverse or offset > 0) and not field.model.reverse):
            continue
        if (swept_free(field, start, Twist(w=wrap(angle-start.yaw)), 1., radius)
                and swept_free(field, Pose(start.x, start.y, angle), Twist(v=-1. if reverse else 1.),
                               math.hypot(dx, dy), radius)
                and swept_free(field, Pose(join.x, join.y, angle), Twist(w=wrap(goal.yaw-angle)), 1., radius)
                and (not offset or swept_free(field, join, Twist(v=-offset), 1., radius))):
            return True
    return False


def preview(field, pose, state, allow_side):
    """Dry-run from the actual stop, including the gate, without mutating the live audit."""
    trial = copy(field)
    trial.direction = deepcopy(field.direction)
    guard = NavigationGuard(trial)
    if state.twist != STOP or not trial.pose_free(pose):
        raise ValueError('近点交接未停稳或起点净距不足')
    steps = precision_steps(trial, trial.model, pose, initial=state, allow_side=allow_side,
                            hold=PROJECT_HOLD_S, tolerance=arrival_limits())
    count = 0
    while True:
        try:
            step = next(steps)
        except StopIteration as done:
            fine = done.value
            if (not fine['passed'] or fine['hold_s'] < PROJECT_HOLD_S
                    or fine['peak_distance_m'] > fine['start_distance_m'] + FINE_XY_M):
                raise ValueError('近点交接无法安全收敛至原目标')
            return fine
        if not guard.safe(pose, state, DT, step[:3]):
            raise ValueError('近点精停制动扫掠净距不足')
        pose, state = step[:2]
        count += 1
        if count % 32 == 0:
            yield  # Keep the ROS executor and every other fleet member running.


def check_request(trace, stopped):
    """Reconstruct eligibility from the samples immediately preceding the cancel."""
    note = trace['near_handoff']
    if (trace['scene'] != 'project' or trace['execution'] != 'planner_controller'
            or trace['arrival_contract'] != 'independent-v1'
            or not eligible(trace['station'], trace.get('entry'), trace['controller'], trace['tuning'])
            or trace['navigation_passed'] is not False or trace['nav2_action_succeeded'] is not False
            or 'at_success' in trace or note['version'] != 1 or note['passed'] is not True
            or note['status'] != 5 or note['error_code'] != 0 or note['cancel_confirmed'] is not True
            or len(bytes.fromhex(note['goal_id'])) != 16 or note['goal_id'] != note['canceled_goal_id']
            or not trace.get('planner_path') or not trace.get('navigation_guard')
            or trace['navigation_guard'].get('blocked') or (trace.get('direction_audit') or {}).get('failure')):
        raise ValueError('近点交接缺少匹配的主动取消或安全检查证据')
    request, elapsed = note['request_s'], trace['elapsed_s']
    if trace.get('reservation') is not None:
        # Only an already granted final route can enter precision control.
        # The route remains occupied through braking, correction and hold.
        route = trace['routes'][-1]
        last = (trace.get('fleet_precision_samples') or trace['samples'])[-1][0]
        if (route['kind'] != 'goal' or route['path'] != trace['plan']
                or not 0 <= route['granted_s'] <= note['tracking_s']
                or (route['released_s'] is not None and not route['released_s'] >= last)):
            raise ValueError('车队近点交接未持有目标路线预约')
    samples = trace['samples']
    before = [s for s in samples if s[0] <= request]
    monitor = next((e['action'] for e in reversed(trace.get('monitor_events', [])) if e['seconds'] <= request), 0)
    if (monitor or not before or before[-1][0] != note['sample_s']
            or not 0 <= note['tracking_s'] <= note['sample_s'] <= request <= elapsed < note['deadline_s']
            or not 0 <= request-note['sample_s'] <= HEARTBEAT_S or elapsed-request > 2.
            or trace['columns'][6:] != ['nav_v','nav_w','smooth_v','smooth_w','nav_age_s','smooth_age_s',
                                        'output_age_s','vy','output_v','output_w','center_error_m','output_vy']
            or not 0 <= stopped[0][12] <= stopped[0][0]-request+1e-8):
        raise ValueError('近点交接时序、监控或取消后的零速指令不符')
    cx, cy = note['center_offset']
    model = replace(MODELS[trace['model']], center_x=cx, center_y=cy)
    goal = trace['goal']
    target = Pose(*((trace.get('entry') or {}).get('gate') or trace['destination']))
    measured = candidate(model, goal, trace['plan'], before, note['tracking_s'], trace['checker'])
    if (not measured or measured['reason'] != note['reason']
            or any(not math.isclose(v, note[k], abs_tol=1e-9) for k,v in measured.items() if k != 'reason')
            or distance(model, model.base(target), goal) > 1e-9
            or abs(wrap(target.yaw-goal[2])) > 1e-9):
        raise ValueError('近点交接不满足末段、低速或进展不足条件')
    final = distance(model, Pose(*samples[-1][1:4]), goal)
    if (not final <= FINE_CAPTURE_M or not math.isclose(final, note['stopped_m'], abs_tol=1e-9)
            or not math.isclose(final, trace['navigation_outcome']['center_error_m'], abs_tol=1e-9)
            or not 0 <= note['preview_peak_m'] < math.inf):
        raise ValueError('近点交接停稳距离不符')
    if 'precision' in trace:
        fine = trace['precision']
        dest = Pose(*trace['destination'])
        center = model.center(Pose(*fine['final_base']))
        xy, yaw = arrival_limits()
        tail = fine['hold_samples']
        if (fine['passed'] is not True or fine.get('failure')
                or not math.isclose(note['preview_peak_m'], fine['peak_distance_m'], abs_tol=1e-9)
                or not fine['peak_distance_m'] <= fine['start_distance_m']+FINE_XY_M
                or not math.hypot(center.x-dest.x, center.y-dest.y) <= xy
                or not abs(wrap(center.yaw-dest.yaw)) <= yaw
                or len(tail) != 1+round(PROJECT_HOLD_S/DT)
                or any(len(s) != 7 or s[0] != tail[0][0]+i or s[1:4] != fine['final_base'] or any(s[4:])
                       for i,s in enumerate(tail))):
            raise ValueError('近点交接精停终点、修正范围或停稳证据不符')


def verify_map(trace, packet, model):
    """Recheck the brake and reproduce the complete maneuver on the frozen map."""
    from tools.planar_project import ProjectField
    from vehicle_core.drive import limited_twist
    note = trace['near_handoff']
    if (packet.get('precision_stop') is not True or 'cells' not in packet or packet.get('strict_handoff')
            or (('members' in packet) != (trace.get('reservation') is not None))
            or ('members' in packet and (packet.get('fleet_protocol') != 2
                or packet['reservations'].get(trace['robot']) != trace['reservation']))
            or packet.get('station') or trace.get('entry') != packet.get('entry')
            or trace['destination'] != packet['target']
            or note['center_offset'] != [model.center_x, model.center_y]):
        raise ValueError('近点交接与冻结任务不符')
    field = ProjectField(packet, model)
    if 'free_stroke' in note:
        if (note['free_stroke'] is not True or not packet.get('continuous') or model.name != 'differential'
                or (field.entry or {}).get('strategy') != 'normal' or 'members' in packet):
            raise ValueError('自由工位直线接续与冻结任务不符')
        field.join_free_stroke = True
    samples = trace['samples']
    index = next(i for i,s in enumerate(samples) if s[0] == note['sample_s'])
    request = samples[index]
    pose = Pose(*request[1:4])
    velocity = Twist(request[4], request[5], request[13])
    allow_side = effective_travel_policy(model, packet['settings']) != 'no_strafe'
    if not reachable(field, pose, velocity, allow_side):
        raise ValueError('近点交接制动或接近路径净距不足')
    # ROS timestamps were shifted by begin before serialization.
    for a,b in pairwise(samples[index:]):
        dt = b[0]-a[0]
        new = limited_twist(velocity, STOP, model, dt)
        motion = new if model.steering else Twist.from_vector(tuple(
            (x+y)/2 for x,y in zip(velocity.vector, new.vector)))
        after = increment(pose, motion, dt)
        if (math.dist(new.vector, (b[4], b[13], b[5])) > 1e-8
                or math.hypot(after.x-b[1], after.y-b[2]) > 1e-8 or abs(wrap(after.yaw-b[3])) > 1e-8
                or not distance(model, after, field.goal) <= FINE_CAPTURE_M):
            raise ValueError('近点交接的实测制动轨迹不符')
        pose, velocity = Pose(*b[1:4]), Twist(b[4], b[5], b[13])
    if field.direction:
        for s in samples:
            center = model.center(Pose(*s[1:4]))
            if field.direction.visit('motion', center.x, center.y):
                raise ValueError('近点交接违反单向区约束')
    steers = note['settled_steers']
    if (len(steers) != len(model.wheels) or any(not math.isfinite(v) or not w.steer_min <= v <= w.steer_max
                                              for v,w in zip(steers, model.wheels))):
        raise ValueError('近点交接舵角无效')
    state = replace(Actuation.stopped(model), steers=tuple(steers))
    steps = preview(field, pose, state, allow_side)
    while True:
        try:
            next(steps)
        except StopIteration as done:
            expected = done.value
            break
    fine = trace['precision']
    if (len(fine['samples']) != len(expected['samples'])
            or (expected['gate_error_m'] is not None and not math.isclose(
                fine['gate_error_m'], expected['gate_error_m'], abs_tol=1e-9))
            or math.dist(fine['final_base'], expected['final_base']) > 1e-8
            or any(a[3] != b[3] or math.dist(a[:3], b[:3]) > 1e-8
                   for a,b in zip(fine['samples'], expected['samples']))):
        raise ValueError('近点交接实测轨迹与冻结地图试算不符')
