"""Map-frame task dispatch and world-frame inter-vehicle guards."""
from functools import lru_cache
from itertools import combinations
from math import isfinite, ceil, cos, hypot, inf, pi, sin

from vehicle_core.course import require, vector
from vehicle_core.model import Pose, STOP, load_model, raw_pose, wrap
from vehicle_core.drive import FINE_XY_M, FINE_YAW_RAD, increment
from vehicle_core.nav_config import NAV_XY_M
from vehicle_core.perception import ANGLES, SCAN_RANGE_MIN, SCAN_RANGE_MAX, scan_heights


def overlap(first, second, margin=0.):
    left, half_x, half_y = first
    right, other_x, other_y = second
    delta = right.yaw - left.yaw
    cosine, sine = abs(cos(delta)), abs(sin(delta))
    dx, dy = right.x - left.x, right.y - left.y
    for pose, width, height, cross_x, cross_y in (
            (left, half_x, half_y, other_x, other_y), (right, other_x, other_y, half_x, half_y)):
        if (abs(dx*cos(pose.yaw) + dy*sin(pose.yaw)) > width + cosine*cross_x + sine*cross_y + margin
                or abs(dy*cos(pose.yaw) - dx*sin(pose.yaw)) > height + sine*cross_x + cosine*cross_y + margin):
            return False
    return True


def parked_vehicles(settings):
    result = {}
    for entry in settings.get('parked', []):
        name = entry['robot']
        require(isinstance(name, str) and name.isascii() and name.isidentifier() and name not in result
                and name != settings['robot'], 'invalid or duplicate parked vehicle name')
        require(entry['vehicle']['model'] != 'carter', 'use the audited scene USD for a stationary Carter')
        model = load_model(entry['vehicle'])
        center = Pose(*vector(entry['center_map'], 3, 'parking center'))
        result[name] = model, model.base(center)
    return result


def parking_boxes(settings):
    world = Pose(*settings['map_from_world']).inverse()
    return {name: (model.envelope_pose(world.compose(base)), 0.)
            for name, (model, base) in parked_vehicles(settings).items()}


def validate_parking(case):
    parking = parked_vehicles(case.settings)
    gaps = case.settings['clearance_m']
    occupied = {}
    for name, (model, base) in parking.items():
        require(case.grid.footprint_free(model.center(base), model, gaps['static']), f'parking position outside free map: {name}')
        occupied[name] = model.envelope_pose(base), 0.
    for center in (case.start, case.goal, case.staging):
        occupied[case.robot] = case.model.envelope_pose(case.model.base(center)), 0.
        check_sweeps(occupied, gaps['vehicle'])


def alignment_box(model, base, goal, phase, actual, demand, active=False):
    """Local swept rectangle about the control origin, in the input pose frame."""
    if phase not in ('nav', 'fine'):
        return None
    limit = NAV_XY_M if phase == 'nav' else FINE_XY_M
    if hypot(base.x-goal.x, base.y-goal.y) > limit or max(actual.speed, demand.speed) > .03:
        return None
    remaining = wrap(goal.yaw - base.yaw)
    if not (actual.w or demand.w) and not (active and abs(remaining) > FINE_YAW_RAD):
        return None
    # Reserve the turn towards the goal plus any braking arc in the other direction.
    stop_angle = actual.w * abs(actual.w) / (2 * model.angular_accel)
    turn = min(abs(remaining), 2 * model.yaw_rate) * (1 if remaining >= 0 else -1)
    lo, hi = min(0., turn, stop_angle), max(0., turn, stop_angle)
    # Keep the box aligned with the parking bay as the car rotates.
    axis = remaining
    steps = max(1, ceil((hi-lo) / (pi/36)))
    step = (hi-lo) / steps
    corners = model.footprint
    # A chord misses its circular arc by at most r*(1-cos(step/2)).
    pad = max(hypot(x, y) for x, y in corners) * (1-cos(step/2)) + 2*max(actual.speed, demand.speed)
    points = []
    for i in range(steps+1):
        c, s = cos(lo+i*step-axis), sin(lo+i*step-axis)
        points.extend((x*c-y*s, x*s+y*c) for x, y in corners)
    xs, ys = zip(*points)
    center = Pose((min(xs)+max(xs))/2, (min(ys)+max(ys))/2, 0.)
    return (base.compose(Pose(0., 0., axis)).compose(center),
            (max(xs)-min(xs))/2 + pad, (max(ys)-min(ys))/2 + pad)


def ray_hits(origin, boxes):
    for center, half_x, half_y in boxes:
        local = center.inverse().compose(origin)
        if hypot(local.x, local.y) > SCAN_RANGE_MAX + hypot(half_x, half_y):
            continue
        for index, angle in enumerate(ANGLES):
            near, far = 0., SCAN_RANGE_MAX
            for coord, direction, half in ((local.x, cos(local.yaw + angle), half_x),
                                           (local.y, sin(local.yaw + angle), half_y)):
                if abs(direction) < 1e-12:
                    if abs(coord) > half:
                        far = -1.
                    continue
                start, end = (-half - coord) / direction, (half - coord) / direction
                near, far = max(near, min(start, end)), min(far, max(start, end))
            if near <= far:
                yield index, max(near, SCAN_RANGE_MIN)


def planning_ranges(ranges, origin, boxes):
    result = list(ranges)
    for index, distance in ray_hits(origin, boxes):
        result[index] = min(result[index], distance)
    return result


def vehicle_ranges(case, sample):
    """Fleet GT only. Never insert USD scene hits into the vehicle layer."""
    gaps = case.settings['clearance_m']
    extra = max(0., gaps['vehicle'] - gaps['static'])
    boxes = []
    for name, _, x, y, yaw, width, height, _ in sample['fleet_view']:
        if name != case.robot:
            boxes.append((Pose(x, y, yaw), width/2 + extra, height/2 + extra))
    for entry in sample['peer_turns']:
        x, y, yaw, hx, hy = vector(entry, 5, 'peer alignment box')
        require(min(hx, hy) > 0, 'invalid alignment box')
        boxes.append((case.map_from_world.compose(Pose(x, y, yaw)), hx + extra, hy + extra))
    origin = case.model.center(case.map_from_world.compose(raw_pose(sample)))
    return planning_ranges([inf] * len(ANGLES), origin, boxes)


def add_peers(rings, model, base, peers):
    origin = model.center(base)
    heights = scan_heights(model)
    for other, pose in peers:
        for index, distance in ray_hits(origin, [other.envelope_pose(pose)]):
            for ring, height in zip(rings, heights):
                if other.bottom_z <= height <= other.bottom_z + other.envelope_height:
                    ring[index] = min(ring[index] if ring[index] is not None else inf, distance)
    return rings


def assignment(starts, tasks):
    names = sorted(starts)
    require(2 <= len(names) <= 9 and len(names) == len(tasks), 'need 2–9 vehicles and one task per vehicle')
    require(len({task['id'] for task in tasks}) == len(tasks), 'duplicate task ID')
    for task in tasks:
        require(isinstance(task['id'], str) and task['id'] and type(task['priority']) is int
                and isinstance(task['eligible'], list) and set(task['eligible']) <= set(names)
                and isinstance(task['resources'], list)
                and all(isinstance(resource, str) and resource for resource in task['resources']),
                'invalid task ID, priority, eligible vehicles or resources')

    @lru_cache(None)
    def match(index, remaining):
        if not remaining:
            return 0., ()
        robot = names[index]
        best = (inf, ())
        for number in remaining:
            task = tasks[number]
            if robot not in task['eligible']:
                continue
            distance = hypot(*(start - goal for start, goal in zip(starts[robot][:2], task['goal_center_map'][:2])))
            if distance <= 0.20:
                continue
            cost, order = match(index + 1, tuple(item for item in remaining if item != number))
            best = min(best, (cost + distance, (number,) + order))
        return best

    total, indices = match(0, tuple(range(len(names))))
    require(total < inf, 'no feasible one-to-one task assignment')
    return {name: tasks[index] for name, index in zip(names, indices)}


def segments_close(start, goal, other_start, other_goal, width):
    def distance(point, first, last):
        dx, dy = last.x - first.x, last.y - first.y
        along = ((point.x - first.x)*dx + (point.y - first.y)*dy) / (dx*dx + dy*dy)
        along = min(1., max(0., along))
        return hypot(point.x - first.x - dx*along, point.y - first.y - dy*along)

    def side(first, last, point):
        return (last.x-first.x)*(point.y-first.y) - (last.y-first.y)*(point.x-first.x)

    if (side(start, goal, other_start)*side(start, goal, other_goal) < 0
            and side(other_start, other_goal, start)*side(other_start, other_goal, goal) < 0):
        return True
    return min(distance(point, first, last)
               for first, last, points in ((start, goal, (other_start, other_goal)),
                                           (other_start, other_goal, (start, goal))) for point in points) <= width


def schedule(cases, jobs):
    resources = {name: set(job['resources']) for name, job in jobs.items()}
    boxes = {}
    for name, case in cases.items():
        boxes[name] = [case.model.envelope_pose(case.model.base(point))
                       for point in (getattr(case, 'staging', case.start), case.goal)]
    for left, right in combinations(sorted(cases), 2):
        for first, second in zip(boxes[left], boxes[right]):
            margin = getattr(cases[left], 'settings', {}).get('clearance_m', {}).get('vehicle', .01)
            require(not overlap(first, second, max(.03, margin)), f'unsafe parking or staging positions: {left}, {right}')
        first, second = cases[left], cases[right]
        width = sum(hypot(*boxes[name][0][1:]) for name in (left, right)) + 0.1
        if segments_close(first.start, first.goal, second.start, second.goal, width):
            resource = f'crossing:{left}:{right}'
            resources[left].add(resource)
            resources[right].add(resource)
    order = sorted(jobs, key=lambda name: (-jobs[name]['priority'], name))
    return {name: [prior for prior in order[:index] if resources[name] & resources[prior]]
            for index, name in enumerate(order)}


def validate_zones(zones, jobs):
    require(isinstance(zones, dict), 'zones must be keyed by name')
    for name, zone in zones.items():
        require(name and zone['kind'] in ('junction', 'lane_x', 'lane_y'), 'invalid traffic zone')
        low_x, low_y, high_x, high_y = vector(zone['bounds'], 4, 'zone bounds')
        require(low_x < high_x and low_y < high_y, 'empty traffic zone')
        angle = zone.get('heading_rad',0)
        require(type(angle) in (int,float) and isfinite(angle) and abs(angle)<=pi,'invalid zone angle')
    for job in jobs.values():
        require(set(job['resources']) <= zones.keys(), 'task references an unknown traffic zone')
    return zones


def zone_box(zone):
    x,y,u,v = zone['bounds']
    return Pose((x+u)/2,(y+v)/2,zone.get('heading_rad',0.)),(u-x)/2,(v-y)/2


def zone_holds(zones, states, order, aligning=(),paths=None):
    waiting = set()
    if not zones:
        return waiting
    if paths is None:
        paths = {k:forecast(*v) for k,v in states.items()}
    for zone in zones.values():
        area = zone_box(zone)
        heading = area[0].yaw + (pi/2 if zone['kind']=='lane_y' else 0.)
        inside, approaching = [], []
        directions = {}
        for name in order:
            model, pose, twist = states[name]
            if twist == STOP or name in aligning:
                continue
            future = increment(pose, twist, 2.)
            if hypot(pose.x-area[0].x,pose.y-area[0].y)>hypot(*area[1:])+2*twist.speed+max(hypot(*p) for p in model.footprint)+.05:
                continue
            delta = (future.x-pose.x)*cos(heading)+(future.y-pose.y)*sin(heading)
            directions[name] = 0 if abs(delta) < 0.02 else (1 if delta > 0 else -1)
            if overlap(model.envelope_pose(pose), area):
                inside.append(name)
            elif any(overlap(box, area, 0.04) for box in paths[name]):
                approaching.append(name)
        if not approaching:
            continue
        holders = inside or [approaching.pop(0)]
        for name in approaching:
            if (zone['kind'] == 'junction'
                    or any(directions[name] * directions[owner] <= 0 for owner in holders)):
                waiting.add(name)
    return waiting


def forecast(model, pose, twist):
    if twist == STOP:
        return [model.envelope_pose(pose)]*21
    return [model.envelope_pose(increment(pose, twist, tick * 0.1)) for tick in range(21)]


def yield_set(states, order, zones=None, aligning=None, margin=.01):
    aligning = aligning or {}
    paths = {name: forecast(*state) for name, state in states.items()}
    waiting = zone_holds(zones, states, order, aligning,paths) if zones else set()
    for owner, sweep in aligning.items():
        for name, path in paths.items():
            if name == owner or name in aligning or states[name][2] == STOP:
                continue
            if overlap(path[0], sweep, margin):
                # A neighbour already in the turn must be allowed to clear it.
                if any(overlap(box, path[0], margin) for box in paths[owner]):
                    waiting.add(owner)
            elif any(overlap(box, sweep, margin) for box in path):
                waiting.add(name)
    for name in waiting:
        paths[name] = [paths[name][0]] * len(paths[name])
    for _ in order:
        previous = len(waiting)
        for winner, loser in combinations(order, 2):
            if loser in aligning and winner not in aligning:
                winner, loser = loser, winner
            if states[winner][2] == STOP and states[loser][2] == STOP:
                continue
            if states[winner][2] == STOP or states[loser][2] == STOP:
                moving, fixed = (loser, winner) if states[winner][2] == STOP else (winner, loser)
                model, _, twist = states[moving]
                if twist != STOP:
                    brake = max(twist.speed/model.linear_accel, abs(twist.w)/model.angular_accel)
                    horizon = 0.2 + brake / 2
                    if any(overlap(box, paths[fixed][0], margin) for tick, box in enumerate(paths[moving])
                           if tick * 0.1 <= horizon):
                        waiting.add(moving)
                        paths[moving] = [paths[moving][0]] * len(paths[moving])
                continue
            clearance = margin if overlap(paths[winner][0], paths[loser][0], margin + .07) else margin + .07
            if not any(overlap(first, second, clearance) for first, second in zip(paths[winner], paths[loser])):
                continue
            if not any(overlap(position, paths[loser][0], clearance) for position in paths[winner]):
                waiting.add(loser)
            elif not any(overlap(position, paths[winner][0], clearance) for position in paths[loser]):
                waiting.add(winner)
            else:
                waiting.update((winner, loser))
            for name in (winner, loser):
                if name in waiting:
                    paths[name] = [paths[name][0]] * len(paths[name])
        if len(waiting) == previous:
            break
    return waiting


def fleet_view(channels, parked=None):
    rows = []
    for name, (model, base) in (parked or {}).items():
        point, half_x, half_y = model.envelope_pose(base)
        rows.append([name, 'parked', point.x, point.y, point.yaw, 2*half_x, 2*half_y, model.envelope_height])
    for name, channel in channels.items():
        center, half_x, half_y = channel.model.envelope_pose(channel.pose)
        point = channel.scene.case.map_from_world.compose(center)
        state = channel.control.phase
        if channel.control.queued or (state == 'ready' and not channel.released):
            state = 'queued'
        elif channel.alignment is not None:
            state = 'aligning_wait' if channel.waiting else 'aligning'
        elif state in ('nav', 'fine') and channel.waiting:
            state = 'yield'
        rows.append([name, state, point.x, point.y, point.yaw, 2*half_x, 2*half_y, channel.model.envelope_height])
    return rows


def check_sweeps(moves, margin=.01, blocked=None):
    for left, right in combinations(moves, 2):
        first, first_distance = moves[left]
        second, second_distance = moves[right]
        if overlap(first, second, first_distance + second_distance + margin):
            if blocked:
                blocked(left,right)
            raise ValueError(f'blocked relative sweep: {left} / {right}')
