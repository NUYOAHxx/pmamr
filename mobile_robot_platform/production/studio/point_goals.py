"""Reproducible point-goal experiments shared by Studio and the slice matrix."""
from math import ceil, hypot, pi, radians, sqrt
import random

from vehicle_core.course import turn_space
from vehicle_core.model import Pose
from vehicle_core.nav_config import GOAL_XY_M, GOAL_YAW_RAD, NAV_XY_M, lattice_filepath, uses_smac_hybrid
from .passage import Passage


def point_candidate(model, planner, controller, precision, options, *, resolution=None, link_grid_goal=False,
                    align_before_goal=False, start_conflicts=None):
    """Explicit, reviewable deltas. Never change the target, costmaps, safety or hold period."""
    if options.get('terminal_range_m') or options.get('path_xy_reserve_m') or options.get('path_yaw_reserve_rad'):
        return None
    if align_before_goal:
        # Do not carry the longer lookahead to unconstrained starts. It caused
        # a clearance regression even with the same goal and strict checker.
        if (precision and start_conflicts and (planner, controller) == ('navfn', 'graceful')
                and options.get('graceful_initial_yaw') == .42 and options.get('graceful_max_m') == .45):
            return dict(label='起点转向受限，试验跟踪起步与 0.75 m 前视',
                        changes=dict(graceful_initial_yaw=3.14, graceful_max_m=.75))
        return None
    if (planner, controller) == ('smac', 'graceful') and options.get('angle_quantization_bins') == 360:
        if (options.get('goal_xy_m'), options.get('goal_yaw_rad')) not in ((None, None), (.000005, .00004)):
            return None
        # One half bin at 360 headings displaces the centre by up to 1.05 mm on a 120 mm axle offset.
        yaw = ceil(1000*pi/360)/1000
        margin = max(.002, ceil(1000*yaw*hypot(model.center_x, model.center_y))/1000)
        if margin > .002:
            return None
        return dict(label='预留 Hybrid 航向量化误差', changes=dict(
            goal_xy_m=.002005, path_xy_reserve_m=margin, goal_yaw_rad=.00904, path_yaw_reserve_rad=yaw))
    if (link_grid_goal and not precision and planner == 'smac2d' and controller == 'graceful'
            and (options.get('goal_xy_m'), options.get('goal_yaw_rad')) in ((None, None), (.000005, .00004))):
        return dict(label='补齐栅格末段后按 0.3 mm 和 0.001 rad 收敛',
                    changes=dict(goal_xy_m=.0003, goal_yaw_rad=.001))
    if precision and resolution and controller in ('nmpc', 'graceful'):
        # Add the planner's discretisation budget only to the original-goal
        # handoff. Subtract it again in Nav2 so path tracking stays unchanged.
        if planner == 'lattice' and controller == 'nmpc' and 'goal_yaw_rad' not in options:
            from .nav_inventory import lattice_metadata
            meta = lattice_metadata(lattice_filepath(model, resolution))
            angles = sorted(a % (2*pi) for a in meta['heading_angles'])
            gaps = [b-a for a, b in zip(angles, angles[1:] + [angles[0]+2*pi], strict=True)]
            reserve = ceil(1000*max(gaps)/2)/1000
            if reserve + GOAL_YAW_RAD <= .35:
                return dict(label='按 Lattice 基元预留半个最大航向间隔', changes=dict(
                    goal_yaw_rad=GOAL_YAW_RAD+reserve, path_yaw_reserve_rad=reserve))
        grid_planner = planner == 'smac2d' or (planner == 'smac' and not uses_smac_hybrid(
            model, dict(planner=planner, controller=controller)))
        if grid_planner and (options.get('goal_xy_m') == .000005 or
                             (controller == 'nmpc' and 'goal_xy_m' not in options)):
            # Jazzy Smac 2D can return the cell corner. Arbitrary goals can
            # be almost a full diagonal away, not just half as for cell centres.
            reserve = ceil(1000*resolution*sqrt(2))/1000
            xy = options.get('goal_xy_m', GOAL_XY_M)
            if reserve + xy <= .10:
                return dict(label='按全局栅格预留一格对角线', changes=dict(
                    goal_xy_m=round(reserve+xy, 9), path_xy_reserve_m=reserve))
    if precision or 'goal_xy_m' in options or 'goal_yaw_rad' in options:
        return None
    if model.name == 'differential' and controller == 'rpp' and planner in ('navfn', 'smac', 'lattice'):
        return dict(label='分配车身中心误差并降低末段速度', changes=dict(
            rpp_center_budget=1, rpp_approach_mps=.009, rpp_rotate_speed=.3,
            rpp_rotate_accel=.45, goal_angular_rps=.015))
    if model.name in ('mecanum', 'orthogonal_omni') and controller == 'mppi':
        return dict(label='缩短 MPPI 预测时域并提高终点权重', changes=dict(
            mppi_goal_weight=65., mppi_vx_std=.1, mppi_vy_std=.1, mppi_wz_std=.18,
            mppi_temperature=.07, mppi_time_steps=32, mppi_goal_angle_weight=10.))
    return None


def initial_turn_conflicts(grid, model, start, margin):
    """First conflicting one-degree sample on either side of the initial heading.

    This is a diagnostic for small turns from rest, not a clearance certificate.
    Keep base_link fixed and move the body centre as the chassis rotates.
    """
    if not grid.footprint_free(start, model, margin):
        return {}
    base = model.base(start)
    conflicts = {}
    for name, sign in (('clockwise', -1), ('counterclockwise', 1)):
        for degree in range(1, 11):
            pose = Pose(base.x, base.y, base.yaw + sign*radians(degree))
            if not grid.footprint_free(model.center(pose), model, margin):
                conflicts[name] = degree
                break
    return conflicts


def departure_radius_advice(grid, model, start, goal, margin, radius):
    """Check one forward arc towards the goal. Never substitute a path or move the start."""
    from math import atan2, cos, sin
    from vehicle_core.model import wrap
    origin, target = model.base(start), model.base(goal)
    dx, dy = target.x-origin.x, target.y-origin.y
    delta = wrap(atan2(dy, dx)-origin.yaw)
    angle = min(abs(delta), pi/2)
    if hypot(dx, dy) < radius or angle < radians(5):
        return None
    sign = 1 if delta > 0 else -1
    corner = max(hypot(abs(x)+margin, abs(y)+margin) for x, y in model.footprint)

    def clear(r, extra):
        # Bound the motion of any inflated corner between consecutive samples.
        length = angle*(r+corner)
        steps = ceil(length/grid.resolution)
        for i in range(steps+1):
            phi = angle*i/steps
            axle = origin.compose(Pose(r*sin(phi), sign*r*(1-cos(phi)), sign*phi))
            if not grid.footprint_free(model.center(axle), model, extra):
                return False
        return True

    # Require an actual conflict at the current radius. Screen alternatives
    # more conservatively with two cells of additional room for tracking.
    if clear(radius, margin):
        return None
    step = ceil(200*grid.resolution)/100
    count = 1
    while (candidate := round(radius-count*step, 2)) >= max(.05, radius/2):
        if clear(candidate, margin+2*grid.resolution):
            return dict(current_m=radius, proposed_m=candidate, direction='left' if sign > 0 else 'right')
        count += 1
    return None


def corridor_entry(grid, model, goal, margin, start):
    """Choose a forward approach on the start side, keeping the destination axle fixed.

    Rank straight swept rectangles, not free centre rays. The length is a
    planning heuristic, never a claim that Nav2 can reach the approach.
    """
    from math import atan2, cos
    from vehicle_core.model import wrap
    base, origin = model.base(goal), model.base(start)
    radius = max(hypot(abs(x)+margin, abs(y)+margin) for x, y in model.footprint)
    if not turn_space(grid, base, radius):
        raise ValueError('目标处没有整圈转向净空，不能按通道方向进场')
    distance = hypot(base.x-origin.x, base.y-origin.y)
    bearing = atan2(base.y-origin.y, base.x-origin.x)
    span = min(distance, 2*radius)
    best = None
    # Whole degrees are representable by the 360-bin differential preset.
    for angle in range(-180, 180, 5):
        yaw = radians(angle)
        if cos(yaw-bearing) < 0:
            continue
        gate = model.center(Pose(base.x, base.y, yaw))
        lo, hi = 0, int(span/grid.resolution)
        while lo < hi:
            count = (lo+hi+1)//2
            half = count*grid.resolution/2
            middle = gate.compose(Pose(-half, 0., 0.))
            if grid.footprint_free(middle, model, margin+.003, longitudinal=half):
                lo = count
            else:
                hi = count-1
        score = (lo, -abs(wrap(yaw-bearing)), -abs(wrap(yaw-goal.yaw)))
        if best is None or score > best[0]:
            best = score, gate
    if best is None or best[0][0]*grid.resolution < radius:
        raise ValueError('起点一侧没有足够长的直线进场空间，请关闭通道进场或调整目标')
    score, gate = best
    return dict(strategy='corridor-v1', gate=[gate.x, gate.y, gate.yaw],
                span_m=score[0]*grid.resolution)


def turn_entry(grid, model, goal, margin, start):
    """Search only the swept arc at the destination axle, not a complete circle."""
    from math import atan2, cos
    from vehicle_core.model import wrap
    base, origin = model.base(goal), model.base(start)
    radius = max(hypot(abs(x)+margin, abs(y)+margin) for x, y in model.footprint)
    bearing = atan2(base.y-origin.y, base.x-origin.x)
    distance = hypot(base.x-origin.x, base.y-origin.y)
    # The manoeuvre must have room for the final approach. Sample the swept
    # arc in each direction once. Stop at the first blocked orientation.
    length = min(distance, 2*radius)
    if length < radius:
        return None
    best = None
    for sign in (-1, 1):
        previous = base.yaw
        for step in range(37):
            yaw = radians(5*round(base.yaw/radians(5)) + sign*step*5)
            if (yaw-base.yaw)*sign <= 0:
                continue
            if abs(yaw-base.yaw) >= pi:
                break
            arc = radius*abs(yaw-previous)
            n = max(1, ceil(arc/.002))
            if not all(grid.footprint_free(model.center(Pose(base.x, base.y,
                       previous+(yaw-previous)*i/n)), model, margin+arc/(2*n)) for i in range(n+1)):
                break
            previous = yaw
            if cos(yaw-bearing) <= 0:
                continue
            gate = model.center(Pose(base.x, base.y, wrap(yaw)))
            lo, hi = 0, int(length/grid.resolution)
            while lo < hi:
                count = (lo+hi+1)//2
                half = count*grid.resolution/2
                if grid.footprint_free(gate.compose(Pose(-half, 0., 0.)), model, margin+.003, longitudinal=half):
                    lo = count
                else:
                    hi = count-1
            score = (lo, -abs(wrap(yaw-bearing)), -abs(yaw-base.yaw))
            if lo*grid.resolution >= radius and (best is None or score > best[0]):
                best = score, gate
    if not best:
        return None
    score, gate = best
    return dict(strategy='turn-v1', gate=[gate.x, gate.y, gate.yaw], span_m=score[0]*grid.resolution)


def approach_gate(mode, grid, model, goal, margin, start, precision):
    # A direct stop may finish slightly displaced from the requested axle.
    # Reserve 3 mm for that displacement throughout the static turn test.
    choose = {'corridor': corridor_entry, 'turn': turn_entry}[mode]
    return choose(grid, model, goal, margin if precision else margin+.003, start)


def approach_advice(grid, model, goal, margin, start, radius, *, precision=True):
    """Select a preview adjustment before planning. Do not move the user's goal."""
    from math import atan2
    from vehicle_core.model import wrap
    base, origin = model.base(goal), model.base(start)
    bearing = atan2(base.y-origin.y, base.x-origin.x)
    half = min(radius, hypot(base.x-origin.x, base.y-origin.y))/2
    direct = grid.footprint_free(goal.compose(Pose(-half, 0., 0.)), model, margin+.003, longitudinal=half)
    away = abs(wrap(goal.yaw-bearing)) > pi/2
    if not direct or away:
        try:
            gate = approach_gate('corridor', grid, model, goal, margin, start, precision)
        except ValueError:
            gate = approach_gate('turn', grid, model, goal, margin, start, precision)
        if gate and abs(wrap(gate['gate'][2]-goal.yaw)) > radians(5):
            return dict(mode='corridor' if gate['strategy'] == 'corridor-v1' else 'turn',
                        heading_rad=gate['gate'][2], span_m=gate['span_m'],
                        reason='short' if not direct else 'away')
    return dict(mode='handoff' if precision else 'reserve', reason='tolerance' if direct else 'constrained')


def forward_access(grid, model, start, goal, margin):
    """Check one cell of straight travel in the actual footprint at each end.

    This is a reason to try a reversing controller, never a test of route
    feasibility. A steering arc could still work when a straight move cannot.
    """
    if not all(grid.footprint_free(p, model, margin) for p in (start, goal)):
        return None
    half = grid.resolution / 2

    def fits(pose, distance):
        middle = pose.compose(Pose(distance, 0., 0.))
        return grid.footprint_free(middle, model, margin, longitudinal=distance)

    start_short = not fits(start, half)
    goal_short = not fits(goal, -half)
    if not (start_short or goal_short):
        return None
    can_back = model.reverse > 0 and fits(start, -half)
    stroke = None
    if goal_short:
        # This advice selects the differential NavFn + MPPI point preset.
        status, gate = point_entry(grid, model, goal, margin, start, handoff_m=NAV_XY_M)
        if status == 'reverse':
            stroke = -gate['back_m']
    return dict(start_short=start_short, goal_short=goal_short, reverse_m=stroke,
                can_try_reverse=(not start_short or can_back) and (not goal_short or stroke is not None))


def supports_point_entry(model, planner, controller, *, straighten=False):
    """Only Graceful uses the optional modification of the last plan segment."""
    return planner == 'navfn' and (controller == 'graceful' or (
        model == 'differential' and not straighten and controller in ('mppi', 'dwb')))


def precision_entry(grid, model, goal, margin, start, handoff_m, *, legacy=False):
    """Find a short swept insertion with room for the controller's handoff radius."""
    from vehicle_core.course import FINE_CAPTURE_M
    from vehicle_core.slot import entry
    allowance = max(grid.resolution if legacy else .004, handoff_m)
    if (grid.footprint_free(goal, model, margin + allowance)
            or not grid.footprint_free(goal, model, margin + .003)):
        return None
    distance = hypot(start.x-goal.x, start.y-goal.y)
    step = max(1, round(grid.resolution * 1000))
    distances = range(250, 79, -10) if legacy else range(ceil(handoff_m*1000)+step, 251, 1)
    for mm in distances:
        back = mm / 1000
        gate = entry(goal, back)
        if (distance <= back + FINE_CAPTURE_M or back <= handoff_m
                or (not legacy and hypot(start.x-gate.x, start.y-gate.y) <= FINE_CAPTURE_M)
                or not grid.footprint_free(gate, model, margin + max(.004, handoff_m))):
            continue
        if grid.footprint_free(entry(goal, back/2), model, margin+.003, longitudinal=back/2):
            return dict(strategy='point_axis', back_m=back, lateral_m=0., gate=[gate.x, gate.y, gate.yaw])
    return None


def point_entry(grid, model, goal, margin, start, *, handoff_m=0.):
    """Find a pivot with room to turn throughout the allowed base pose error."""
    from vehicle_core.slot import entry
    if not 0 <= handoff_m <= NAV_XY_M:
        raise ValueError('提前对正接管半径超出范围')
    radius = max(hypot(abs(x)+margin, abs(y)+margin) for x, y in model.footprint)
    if turn_space(grid, model.base(goal), radius+handoff_m):
        return 'clear', None
    # Freeze the signed stroke before planning. Cover the entire translated
    # box with the same 3 mm tracking reserve used for station insertion.
    # The target and its safety margin stay fixed. Allow moving the pivot by
    # the handoff distance, within the 1.34 m stroke covered by GATE_YAW_RAD.
    reserve = max(.025, handoff_m)
    for mm in range(100, 1201 + round(1000*handoff_m), 25):
        for back in (mm / 1000, -mm / 1000):
            if back < 0 and model.reverse <= 0:
                continue
            gate = entry(goal, back)
            if (hypot(start.x-gate.x, start.y-gate.y) < .15
                    or not turn_space(grid, model.base(gate), radius+reserve)):
                continue
            if grid.footprint_free(entry(goal, back/2), model, margin+.003, longitudinal=back/2):
                return 'forward' if back > 0 else 'reverse', dict(
                    strategy='point_axis', back_m=back, lateral_m=0., gate=[gate.x, gate.y, gate.yaw])
    return 'unavailable', None


def sample_pair(world, seed, start, kind='any', *, connected=True, continuous=False):
    """Use a separate deterministic stream for the start, so controller settings cannot change the draw."""
    start = list(start) if start is not None else sample_pose(
        world.grid, world.model, world.margin, seed ^ 0xA53C901B, continuous=continuous)
    stats = {}
    goal = sample_pose(world.grid, world.model, world.margin, seed, start, kind=kind,
                       connected=connected, stats=stats, continuous=continuous)
    return dict(start=start, goal=goal, seed=seed, continuous=continuous, **stats)


def sample_pose(grid, model, margin, seed, start=None, *, kind='any', connected=False, stats=None,
                continuous=False):
    """Draw a safe centre. Connectivity only rules out provably blocked passages."""
    if kind not in ('any', 'open', 'near', 'behind', 'turn'):
        raise ValueError('未知的随机目标类型')
    if start is None and kind in ('behind', 'turn'):
        raise ValueError('倒车方向或转向采样需要起点')
    rng = random.Random(seed)
    # Preserve the original cell and heading stream when the sampling mode changes.
    jitter = random.Random(seed ^ 0x7A819D53) if continuous else None
    passage = Passage(grid, model, Pose(*start), margin) if connected and start else None
    rejected = 0
    for attempt in range(1, 1501):
        i, j = rng.randrange(grid.width), rng.randrange(grid.height)
        if grid.at(i, j) != 0:
            continue
        dx, dy = (jitter.random(), jitter.random()) if jitter else (.5, .5)
        x = grid.origin[0]+(i+dx)*grid.resolution
        y = grid.origin[1]+(j+dy)*grid.resolution
        if start and hypot(x-start[0], y-start[1]) < 1.:
            continue
        p = Pose(x, y, rng.uniform(-pi, pi))
        if not grid.footprint_free(p, model, margin):
            continue
        if kind == 'open' and not grid.footprint_free(p, model, margin+.30):
            continue
        if kind == 'near' and grid.footprint_free(p, model, margin+.10):
            continue
        if kind == 'behind' and Pose(*start).inverse().compose(p).x >= 0:
            continue
        if kind == 'turn' and abs(Pose(*start).inverse().compose(p).yaw) < pi/2:
            continue
        if passage and passage.blocked(p):
            rejected += 1
            continue
        if stats is not None:
            stats.update(attempts=attempt, disconnected=rejected, kind=kind,
                         passage_checked=bool(passage and passage.component is not None))
        return [x, y, p.yaw]
    raise ValueError(f'1500 次采样未找到满足要求的位姿，其中 {rejected} 个目标与起点不连通。请检查车型、范围或目标类型')
