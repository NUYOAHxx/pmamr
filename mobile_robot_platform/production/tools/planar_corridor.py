"""Conservative pre-departure check of the swept body on a planar path."""
from dataclasses import replace
from math import atan2, dist, isfinite, hypot, pi, sqrt

from tools.planar_guard import corner_radius, swept_free
from vehicle_core.course import turn_space
from vehicle_core.model import Pose, Twist, wrap
from vehicle_core.workspace_plan import masked_cells


def eligible(packet):
    # A free-station tour, never a fleet, behaviour tree or one-way rule.
    return (packet.get('continuous') and packet.get('precision_stop') and not packet.get('members')
            and (packet.get('entry') or {}).get('strategy') == 'normal' and not packet.get('station')
            and not packet.get('direction_checks') and not packet.get('link_grid_goal')
            and not packet.get('controller_turn') and not packet.get('point_alignment')
            and packet['settings']['clearance_m']['static'] >= .1)


def applies(packet, index):
    """A pair of ordinary free-station gates in the same frozen itinerary."""
    entries = packet.get('entries') or []
    flags = packet.get('station_flags') or []
    return (type(index) is int and 0 < index < min(len(entries), len(flags))
            and all(not flags[i] and (entries[i] or {}).get('strategy') == 'normal'
                    for i in (index-1, index))
            and eligible(packet))


def assess(field, points, start, goal):
    """Check the middle of the path for a swept collision in the tangent frame.

    NavFn and Smac2D orientations can be placeholders. Estimate the travel
    tangent over several cells. Test the entire translation and yaw between
    adjacent knots. Gate and launch manoeuvres have separate checks.
    """
    radius, grid = corner_radius(field), field.map
    cell = grid.resolution
    if (len(points) < 2 or any(len(p)!=2 or not all(map(isfinite, p)) for p in points)
            or dist(start[:2],points[0]) > sqrt(2)*cell+1e-6
            or dist(goal[:2],points[-1]) > sqrt(2)*cell+1e-6):
        raise ValueError('路径首尾未接上当前起点与原目标')
    if any(dist(a,b) > radius for a,b in zip(points, points[1:])):
        raise ValueError('路径采样间隔超过车身转动半径')
    # Exclude only the contiguous launch and arrival regions. A later loop
    # passing near the launch pose is still part of the middle sweep.
    first, last = 0, len(points)-1
    while first <= last and dist(points[first], start[:2]) <= radius:
        first += 1
    while last >= first and dist(points[last], goal[:2]) <= radius:
        last -= 1
    previous = None
    for i in range(first, last+1):
        xy = points[i]
        a, b = points[max(0,i-4)], points[min(len(points)-1,i+4)]
        yaw = atan2(b[1]-a[1], b[0]-a[0])
        here = Pose(*xy,yaw)
        if previous is not None:
            delta = previous.inverse().compose(here)
            # Enclose all orientations over this short chord by one disk
            # when possible. Otherwise compute separate translation and pivot.
            if not turn_space(grid, here, radius + hypot(delta.x,delta.y)):
                turn = Pose(*xy,previous.yaw)
                if (not swept_free(field, previous, Twist(delta.x,vy=delta.y), 1., radius)
                        or not swept_free(field, turn, Twist(w=wrap(delta.yaw)), 1., radius)):
                    return i
        elif not field.pose_free(here):
            return i
        previous = here


def barrier(field, points, index, start, goal):
    """Block four cells at the neck nearest the measured sweep conflict."""
    grid, radius = field.map, corner_radius(field)
    def room(xy):
        lo, hi = 0., radius
        for _ in range(10):
            value = (lo+hi)/2
            if turn_space(grid,Pose(*xy,0.),value):
                lo = value
            else:
                hi = value
        return lo
    neighbors = [p for p in points if dist(points[index],p) <= radius and
                 min(dist(p,start[:2]),dist(p,goal[:2])) > radius + 5*grid.resolution]
    if not neighbors:
        return None
    gap, neck = min((room(p), p) for p in neighbors)
    half = 2*grid.resolution
    if gap <= half or gap+grid.resolution >= radius:
        return None
    return dict(conflict=index, disk_lower_m=gap, turn_radius_m=radius,
                avoid=[round(p+s*half,5) for s in (-1,1) for p in neck])


def restricted(field, area):
    from copy import copy
    other = copy(field)
    other.map = replace(field.map, data=bytes(masked_cells(field.map,[area])))
    return other


def launch_turn(field, packet, start, goal):
    """One in-place alignment attempt after a forward-only detour has no path."""
    nav = packet['settings']['navigation']
    if (not eligible(packet) or field.model.name not in ('mecanum', 'orthogonal_omni')
            or nav['planner'] != 'smac' or nav['controller'] != 'graceful'
            or packet['settings']['nav_tuning'].get('hybrid_forward') != 1):
        return None
    turn = wrap(atan2(goal[1]-start[1], goal[0]-start[0])-start[2])
    if (not .001 < abs(turn) < 3.141 or not swept_free(
            field, Pose(*start), Twist(w=turn), 1., corner_radius(field))):
        return None
    return turn


def align_to_route(field, packet, start, points):
    """At a free exit, face a steep first chord before starting a 2-D DWB route."""
    nav = packet['settings']['navigation']
    if (not eligible(packet) or field.model.steering
            or nav['controller'] != 'dwb' or nav['planner'] == 'lattice'
            or (nav['planner'] == 'smac' and not field.model.holonomic)):
        return None
    radius = corner_radius(field)
    ahead = next((p for p in points if dist(p[:2], start[:2]) >= radius), None)
    if ahead is None:
        return None
    turn = wrap(atan2(ahead[1]-start[1], ahead[0]-start[0])-start[2])
    if pi/4 < abs(turn) < pi-.001 and swept_free(
            field, Pose(*start), Twist(w=turn), 1., radius):
        return dict(origin=start, turn=turn, kind='route')


def check_ends(field, points, start, goal):
    """Sweep both end regions of a replacement route on the restricted grid.

    Permit a transition between tangent and docking heading anywhere in the
    end region. A rigid-body sweep is only a geometric prerequisite. It is
    never sent as a lateral motion command to a differential chassis.
    """
    from tools.planar_guard import lateral_approach_free
    radius = corner_radius(field)
    for end, indices in ((start, range(len(points))), (goal, reversed(range(len(points))))):
        fixed = Pose(*end)
        tangent = None
        for i in indices:
            xy = points[i]
            a, b = points[max(0, i-4)], points[min(len(points)-1, i+4)]
            heading = atan2(b[1]-a[1], b[0]-a[0])
            nxt, travel = Pose(*xy, end[2]), Pose(*xy, heading)
            fixed = nxt if fixed and lateral_approach_free(field, fixed, nxt) else None
            if ((tangent and lateral_approach_free(field, tangent, travel)) or
                    (fixed and lateral_approach_free(field, fixed, travel))):
                tangent = travel
            else:
                tangent = None
            if dist(end[:2], xy) > radius or not (fixed or tangent):
                break
        if not tangent or dist(end[:2], xy) <= radius:
            raise ValueError('临时绕行无法衔接起终点的转向扫掠')


def check_maneuver(field, packet, plan):
    """Recheck the frozen next gate, insertion, exit and pivot on the temporary map."""
    from vehicle_core.slot import turn_clear
    index = plan['next']['index']
    action = packet['entries'][index]
    model = field.model
    if not action or action.get('strategy') != 'normal' or action['gate'] != plan['next']['center']:
        raise ValueError('绕行须使用原工位直线切入方案')
    target = model.base(Pose(*packet['stops'][index][1]))
    radius = corner_radius(field)
    departing = index+1 < len(packet['stops'])
    for name in (('gate', 'exit_gate') if departing else ('gate',)):
        gate = model.base(Pose(*action[name]))
        delta = target.inverse().compose(gate)
        if (abs(wrap(delta.yaw)) > 1e-8 or abs(delta.y) > 1e-8 or delta.x >= 0.
                or not swept_free(field, target, Twist(delta.x), 1., radius)):
            raise ValueError('绕行影响下一站切入或退出净距')
    if departing and not turn_clear(
            field.map, model, Pose(*action['exit_gate']), action['turn_rad'], field.margin):
        raise ValueError('绕行影响下一站退站转向')


def verify(field, plan, packet=None):
    """Independently recompute both the trigger and the accepted route."""
    proof = plan['corridor']
    start, goal = plan['start'], plan['goal']
    points = [p[:2] for p in plan['path']]
    if not isinstance(proof, dict) or proof.get('version') != 1:
        raise ValueError('缺少路径扫掠复核版本')
    if proof.get('rerouted') is True:
        old = proof.get('original')
        if not isinstance(old, list) or any(not isinstance(p,list) for p in old):
            raise ValueError('缺少改道前的原始路径')
        i = assess(field, old, start, goal)
        if i is None or not proof.get('barrier') or barrier(field,old,i,start,goal) != proof['barrier']:
            raise ValueError('绕行触发位置与原始路径不符')
        field = restricted(field,proof['barrier']['avoid'])
        if 'alignment' in proof and proof['alignment'].get('kind') != 'route':
            align = proof['alignment']
            origin = align['origin']
            turn = launch_turn(field, packet, origin, goal) if packet else None
            if (not turn or align != dict(origin=origin, turn=align['turn'], code=208, status=6)
                    or not abs(align['turn']-turn) <= 1e-12
                    or start[:2] != origin[:2] or abs(wrap(start[2]-origin[2]-turn)) > .0006):
                raise ValueError('绕行起步转向与出口或扫掠证据不符')
        if packet is not None:
            check_maneuver(field, packet, plan)
        candidate = [p[:2] for p in proof.get('before_centering', plan['path'])]
        if (candidate != proof.get('candidate') or not field.pose_free(Pose(*start)) or not field.pose_free(Pose(*goal))
                or dist(points[0],old[0]) > 2*field.map.resolution
                or dist(points[-1],old[-1]) > 2*field.map.resolution):
            raise ValueError('绕行会改变出发点或目标')
        check_ends(field, points, start, goal)
    elif {k: v for k, v in proof.items() if k not in ('alignment', 'before_centering')} != dict(version=1,rerouted=False):
        raise ValueError('未确认绕行证据')
    if 'before_centering' in proof:
        if not packet or packet.get('center_bends') != 'trial-v1':
            raise ValueError('冻结任务未启用弯道调整试验')
        original = proof['before_centering']
        if (not isinstance(original, list) or len(original) != len(points)
                or any(not isinstance(p, list) or len(p) != 4 or not all(map(isfinite,p)) for p in original)
                or assess(field, [p[:2] for p in original], start, goal) is not None
                or center_bends(field, packet, original, start, goal) != plan['path']):
            raise ValueError('弯道净距调整与原始路径不符')
        check_maneuver(field, packet, plan)
    if 'alignment' in proof and (not proof['rerouted'] or proof['alignment'].get('kind') == 'route'):
        align = proof['alignment']
        origin = align['origin']
        rebuilt = align_to_route(field, packet, origin, points) if packet else None
        if (not rebuilt or not abs(rebuilt['turn']-align['turn']) <= 1e-12
                or dict(rebuilt, turn=align['turn']) != align
                or start[:2] != origin[:2] or abs(wrap(start[2]-origin[2]-align['turn'])) > .0006):
            raise ValueError('起步转向与预规划路线不符')
    if assess(field, points, start, goal) is not None:
        raise ValueError('下一段路径车身扫掠净距不足')


def center_bends(field, packet, path, start, goal):
    """Ease omni tracking near inside corners without changing gates or lanes.

    Push away from the nearest occupied cell, taper over a body radius and
    cap the displacement below half a body width. Exact sweeps, not this
    heuristic, decide whether the modified line is admissible.
    """
    import numpy as np
    if (not packet or not eligible(packet) or not field.model.holonomic
            or packet['settings']['navigation']['controller'] not in ('dwb', 'graceful')
            or packet['settings']['navigation']['planner'] not in ('navfn', 'smac2d', 'smac')
            or (packet['settings']['navigation']['planner'] == 'smac'
                and packet['settings']['navigation']['controller'] == 'graceful')):
        return None
    grid = field.map
    cell, radius = grid.resolution, corner_radius(field)
    xy = np.asarray([p[:2] for p in path], dtype=float)
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    inner = np.minimum(arc, arc[-1]-arc)
    if arc[-1] < 3*radius or len(path) > 10000:
        return None
    cells = np.frombuffer(grid.data, dtype=np.uint8).reshape(grid.height, grid.width)
    room = radius + 2*cell
    n = int(room/cell)+2
    offsets = np.zeros_like(xy)
    for i in np.flatnonzero(inner > radius):
        x, y = grid.coordinates(*xy[i])
        left, bottom = max(0, x-n), max(0, y-n)
        rows, cols = np.nonzero(cells[bottom:y+n+1, left:x+n+1] != 1)
        if not len(rows):
            continue
        delta = xy[i] - grid.origin[:2] - (np.column_stack((cols+left, rows+bottom))+.5)*cell
        distances = np.sum(delta*delta, axis=1)
        j = distances.argmin()
        gap = sqrt(distances[j])
        if 0 < gap < room:
            offsets[i] = delta[j] * ((room-gap)/gap)
    if not offsets.any():
        return None
    # Distance-weighted smoothing also works for nonuniform NavFn samples.
    shifted = xy.copy()
    for i in np.flatnonzero(inner > radius):
        left, right = np.searchsorted(arc, [arc[i]-radius, arc[i]+radius])
        weights = np.maximum(0., 1.-abs(arc[left:right]-arc[i])/radius)
        shift = weights @ offsets[left:right] / weights.sum()
        shifted[i] += shift * min(1., (inner[i]-radius)/radius,
                                  field.model.width / (2*max(1e-9, hypot(*shift))))
    changed = np.round(shifted, 7)
    changed[inner <= radius] = xy[inner <= radius]
    if np.max(np.linalg.norm(changed-xy, axis=1)) < cell:
        return None
    points = changed.tolist()
    try:
        if assess(field, points, start, goal) is not None:
            return None
        check_ends(field, points, start, goal)
    except ValueError:
        return None
    return [p + original[2:] for p, original in zip(points, path, strict=True)]
