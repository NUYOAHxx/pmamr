"""Exclusive grants on the actual FollowPath polylines, including pullouts."""
from itertools import combinations, pairwise
from math import atan2, cos, hypot, inf, isfinite, pi, sin

from vehicle_core.course import Grid, require, turn_space
from vehicle_core.model import Pose, load_model, wrap
from vehicle_core.traffic import overlap, segments_close


class Corridor:
    """Bound all headings about the drive base. Keep every planner vertex."""
    def __init__(self, model, start, path, goal):
        if not path or any(len(p) != 2 or not all(map(isfinite, p)) for p in path):
            raise ValueError('Missing or invalid FollowPath route')
        self.radius = max(hypot(x, y) for x, y in model.footprint)
        self.edges = list(pairwise([start, *(Pose(*p, 0.) for p in path), goal]))
        # Small bounding volumes prevent a quadratic walk on disjoint detours.
        self.chunks = []
        for i in range(0, len(self.edges), 16):
            edges = self.edges[i:i+16]
            points = [edges[0][0], *(end for _, end in edges)]
            xs, ys = [p.x for p in points], [p.y for p in points]
            self.chunks.append((min(xs), min(ys), max(xs), max(ys), edges))

    def conflicts(self, other, margin):
        gap = self.radius + other.radius + margin
        for x, y, u, v, left in self.chunks:
            for a, b, c, d, right in other.chunks:
                if a > u+gap or b > v+gap or x > c+gap or y > d+gap:
                    continue
                if any(segments_close(p, q, r, s, gap) for p, q in left for r, s in right):
                    return True
        return False

    def blocks(self, box, margin):
        for p, q in self.edges:
            mid = Pose((p.x+q.x)/2, (p.y+q.y)/2, atan2(q.y-p.y, q.x-p.x))
            if overlap((mid, hypot(q.x-p.x, q.y-p.y)/2, 0.), box, self.radius+margin):
                return True
        return False


def _precedence(wait, rank):
    """Topological order or one closed walk along mandatory wait edges."""
    left = set(wait)
    order = []
    while left:
        ready = [name for name in left if not left.intersection(wait[name])]
        if not ready:
            path = []
            name = min(left)
            while name not in path:
                path.append(name)
                name = min(left.intersection(wait[name]))
            return [], path[path.index(name):]+[name]
        name = min(ready, key=rank.get)
        order.append(name)
        left.remove(name)
    return order, []


def _channel_names(members, names):
    if names is None:
        return [f'robot{i:02}' for i in range(1, len(members)+1)]
    names = list(names)
    require(len(members) == len(names) == len(set(names)) and
            all(m.get('robot') == n for n,m in zip(names, members)), 'Changed channel identities')
    return names


def channel_plan(members, paths, margin, *, clear, pullouts=(), names=None):
    """Opt-in batch admission for a fresh set of stopped vehicles.

    paths are actual base polylines keyed by robotNN. clear(name, corridor)
    must certify the complete leg on the map, including both connectors.
    Only consider supplied pullouts with explicit outbound and resume paths.
    Return ordinary reservation rules, never controller grants. Callers still
    request each leg through RouteCoordinator and keep the world guards live.
    """
    names = _channel_names(members, names)
    if not names or set(names) != set(paths) or not isfinite(margin) or margin < 0:
        raise ValueError('Invalid route set or vehicle clearance')
    models, start, goal, rank, routes = {}, {}, {}, {}, {}
    for name, member in zip(names, members):
        model = models[name] = load_model(member['vehicle'])
        if (not isfinite(member['priority']) or any(len(member[k]) != 3 or not all(map(isfinite,member[k]))
                for k in ('start', 'target')) or len(paths[name]) < 2):
            raise ValueError('Invalid priority, parking pose or incomplete path')
        start[name], goal[name] = (model.base(Pose(*member[k])) for k in ('start', 'target'))
        rank[name] = (-member['priority'], name)
        if hypot(start[name].x-goal[name].x, start[name].y-goal[name].y) <= 1e-6:
            raise ValueError('Point-to-point admission requires a nonzero leg')
        routes[name] = Corridor(model, start[name], paths[name], goal[name])
        if not clear(name, routes[name]):
            raise ValueError(f'{name}: route lacks map clearance')
    starts = {n: models[n].envelope_pose(start[n]) for n in names}
    ends = {n: models[n].envelope_pose(goal[n]) for n in names}
    wait = {n: set() for n in names}
    conflicts = []
    crossing = {n: set() for n in names}
    for a,b in combinations(names, 2):
        if any(overlap(boxes[a], boxes[b], margin+1e-9) for boxes in (starts, ends)):
            raise ValueError(f'Unsafe parking: {a} / {b}')
        if routes[a].conflicts(routes[b], margin):
            conflicts.append([a,b])
            crossing[a].add(b)
            crossing[b].add(a)
        for n,p in ((a,b), (b,a)):
            if routes[n].blocks(starts[p], margin):
                wait[n].add(p)
            if routes[n].blocks(ends[p], margin):
                wait[p].add(n)

    order, cycle = _precedence(wait, rank)
    rules = {n: dict(after=[], bay=None) for n in names}
    retreats, cycles = [], []
    if cycle:
        # Leave one cycle at a time, then resume in reverse. A previous
        # retreat stays parked for both legs of every subsequent retreat.
        candidates = []
        for option in pullouts:
            n, point = option['owner'], option['bay']
            if (n not in models or len(point) != 3 or not all(map(isfinite, point))
                    or abs(point[2]) > pi or len(option['out']) < 2 or len(option['resume']) < 2):
                continue
            model = models[n]
            bay = model.base(Pose(*point))
            if min(hypot(bay.x-p.x, bay.y-p.y) for p in (start[n],goal[n])) < .4:
                continue
            out = Corridor(model, start[n], option['out'], bay)
            back = Corridor(model, bay, option['resume'], goal[n])
            length = sum(hypot(p.x-q.x, p.y-q.y) for p,q in out.edges)
            candidates.append(((-rank[n][0], length, n, tuple(point)), option,
                               model.envelope_pose(bay), out, back))
        candidates.sort(key=lambda c: c[0])
        trials = 0

        def search(remaining, bays):
            nonlocal trials
            ordered, ring = _precedence(remaining, rank)
            if not ring:
                if any(routes[n].blocks(box, margin+.1) for n in ordered for box in bays.values()):
                    return None
                return ordered
            for _, option, box, out, back in candidates:
                n = option['owner']
                if n not in ring:
                    continue
                trials += 1
                require(trials <= 256, 'Pullout search exhausted before admission')
                if (any(out.blocks(other, margin+.1) or back.blocks(other, margin+.1)
                        for other in bays.values()) or
                        any(out.blocks(starts[p], margin) or back.blocks(ends[p], margin)
                            for p in remaining if p != n) or not clear(n,out) or not clear(n,back)):
                    continue
                retreats.append(option)
                cycles.append(ring)
                result = search({p:v for p,v in remaining.items() if p != n}, bays | {n: box})
                if result is not None:
                    return result
                retreats.pop()
                cycles.pop()
            return None

        order = search(wait, {})
        if order is None:
            raise ValueError('No safe pullout for wait cycle: '+' -> '.join(cycle))
        for i,option in enumerate(retreats):
            owner = option['owner']
            rules[owner]['bay'] = list(option['bay'])
            if i:
                rules[owner]['bay_after'] = [retreats[i-1]['owner']+':clear']
            for n in order:
                rules[n]['after'].append(owner+':clear')
    # Orient optional conflicts only after mandatory dependencies. This
    # avoids introducing a priority cycle across otherwise feasible routes.
    for i,n in enumerate(order):
        rules[n]['after'].extend(p+':arrived' for p in order[:i]
                                if p in wait[n] or p in crossing[n])
    for option in reversed(retreats):
        owner = option['owner']
        rules[owner]['after'] = [p+':arrived' for p in order]
        order.append(owner)
    result = dict(reservations=rules, wait={n: sorted(v) for n,v in wait.items()},
                  conflicts=conflicts, cycle=cycle, pullout=retreats[0] if retreats else None, order=order)
    if len(retreats) > 1:
        result.update(cycles=cycles, pullouts=retreats)
    return result


def _map_clear(grid, model, corridor, margin):
    """Enclose every heading of the padded footprint, including connectors."""
    radius = max(hypot(abs(x)+margin, abs(y)+margin) for x,y in model.footprint)
    for a,b in corridor.edges:
        spans = [(a,b)]
        while spans:
            p,q = spans.pop()
            mid = Pose((p.x+q.x)/2, (p.y+q.y)/2, 0.)
            half = hypot(q.x-p.x,q.y-p.y)/2
            if turn_space(grid, mid, radius+half):
                continue
            if half <= grid.resolution/4 or not turn_space(grid, mid, radius):
                return False
            spans.extend(((p,mid),(mid,q)))
    return True


def _parallel_sweep(grid, model, corridor, margin):
    """Prove one feasible orientation along every edge, including connectors.

    Only for a single mover with stationary peers and equal end headings.
    Never claim the body can spin freely. The live guard and trace replay
    additionally enclose the actual turn and translation at every step.
    """
    yaw = corridor.edges[0][0].yaw
    delta = abs(wrap(corridor.edges[-1][1].yaw-yaw))
    if delta > 1e-9:
        return False
    c, s = cos(yaw), sin(yaw)
    radius = max(hypot(abs(x)+margin, abs(y)+margin) for x,y in model.footprint)
    for a,b in corridor.edges:
        mid = Pose((a.x+b.x)/2, (a.y+b.y)/2, yaw)
        dx,dy = (b.x-a.x)/2, (b.y-a.y)/2
        if not grid.footprint_free(model.center(mid), model, margin+radius*delta,
                                   longitudinal=c*dx+s*dy, lateral=c*dy-s*dx):
            return False
    return True


def _check_turn(grid, model, margin, yaw, before, reach):
    # The proposal bounds the unpadded body. Enlarge its angular travel
    # for the farthest padded corner. Arc length bounds corner displacement.
    radius = max(hypot(abs(x)+margin, abs(y)+margin) for x,y in model.footprint)
    require(0 <= reach < inf, 'Invalid channel travel')
    travel = reach * radius / max(hypot(x,y) for x,y in model.footprint)
    if not turn_space(grid, before, radius+travel):
        extra = radius*abs(wrap(before.yaw-yaw)) + travel
        anchor = Pose(before.x, before.y, yaw)
        require(grid.footprint_free(model.center(anchor), model, margin+extra),
                'Channel heading sweep lacks map clearance')


def channel_reservations(members, grid, bays, *, evidence=None, names=None):
    """Compile protocol-2 point-to-point rules from stops and bay centres only.

    Initial chords describe intent only. Check parking poses here, certify
    pullout witnesses, then check each actual path in RouteCoordinator.
    """
    require(members, 'Empty channel batch')
    gaps = members[0]['settings']['clearance_m']
    require(.1 <= gaps['static'] < inf and .05 <= gaps['vehicle'] < inf
            and all(m['settings']['clearance_m'] == gaps for m in members), 'Unsafe channel clearance')
    models, endpoints, paths, choices = {}, {}, {}, []
    for n, member in zip(_channel_names(members, names), members):
        model = models[n] = load_model(member['vehicle'])

        start, target = (Pose(*member[k]) for k in ('start','target'))
        require(hypot(start.x-target.x, start.y-target.y) > 1e-6,
                f'{n} 起终点重合，不能预约零长度路段')
        endpoints[n] = (model.base(start), model.base(target))
        a,b = paths[n] = [[p.x,p.y] for p in endpoints[n]]
        for point in bays:
            require(len(point) == 3 and all(map(isfinite,point)), 'Invalid bay')
            base = model.base(Pose(*point))
            c = [base.x,base.y]
            for back in ([c,b], [c,[b[0],c[1]],b], [c,[c[0],b[1]],b]):
                choices.append(dict(owner=n, bay=list(point), out=[a,c], resume=back))

    def clear(n, corridor):
        # A wall on a straight chord may be bypassed by the planner. A bay
        # is distinct from both endpoints, so both bay legs still sweep.
        if (corridor.edges[0][0], corridor.edges[-1][1]) == endpoints[n]:
            return all(grid.footprint_free(models[n].center(p), models[n], gaps['static'])
                       for p in endpoints[n])
        return _map_clear(grid, models[n], corridor, gaps['static'])

    plan = channel_plan(members, paths, gaps['vehicle'], clear=clear, pullouts=choices, names=names)
    if evidence is not None:
        evidence.update(cycles=plan.get('cycles', [plan['cycle']] if plan['cycle'] else []),
                        intent_conflicts=plan['conflicts'], wait=plan['wait'])
    rules = plan['reservations']
    for rule in rules.values():
        rule['channel'] = 1
        if not plan['cycle']:
            # No bay action to prearrange. Order the actual paths when all
            # controllers have requested them, even for a disjoint chord.
            rule['after'] = []
    return rules


def _priority_cycle(book):
    """Reorder soft priority ties only when they close a real wait cycle."""
    moving = [n for n in book.members if n not in book.holds]
    hard = {n: {token.split(':')[0] for token in book.rules[n]['after']} for n in moving}
    starts = {n: book.models[n].envelope_pose(p) for n,p in book.parked.items()}
    ends = {n: book.models[n].envelope_pose(path.edges[-1][1]) for n,path in book.pending.items()}
    # A parked tour member never requests a path or releases a token.
    # It remains a physical obstacle, never a vertex we can reorder away.
    if any(hard[n].intersection(book.holds) or
           any(book.pending[n].blocks(starts[p], book.margin) for p in book.holds) for n in moving):
        return
    crossings = []
    for a,b in combinations(moving,2):
        for n,p in ((a,b),(b,a)):
            if book.pending[n].blocks(starts[p],book.margin):
                hard[n].add(p)
            if book.pending[n].blocks(ends[p],book.margin):
                hard[p].add(n)
        if book.pending[a].conflicts(book.pending[b],book.margin):
            crossings.append(sorted((a,b),key=book.rank.get))
    order,stuck = _precedence(hard,book.rank)
    if stuck:
        return  # Physical or frozen dependencies must not be broken.
    waits = {n: set(v) for n,v in hard.items()}
    for winner,loser in crossings:
        if loser not in hard[winner]:
            waits[loser].add(winner)
    _,cycle = _precedence(waits,book.rank)
    if cycle:
        for i,n in enumerate(order):
            book.records[n][0]['priority_cycle'] = cycle
            book.records[n][0]['channel_after'] = [
                p+':arrived' for p in order[:i]
                if [p,n] in crossings or [n,p] in crossings]


class RouteCoordinator:
    """Plan while parked. Do not start a controller before its route is granted."""
    def __init__(self, project, *, grid=None):
        self.margin = project['settings']['clearance_m']['vehicle']
        self.rules = project['reservations']
        self.members = {f'robot{i:02}': m for i, m in enumerate(project['members'], 1)}
        self.models = {n: load_model(m['vehicle']) for n, m in self.members.items()}
        self.rank = {n: (-m['priority'], n) for n, m in self.members.items()}
        self.records = {n: [] for n in self.members}
        self.parked = {n: self.models[n].base(Pose(*m['start'])) for n, m in self.members.items()}
        self.pending, self.active = {}, {}
        self.waiting = set()
        self.exchange = any(rule['bay'] for rule in self.rules.values())
        self.initial = set() if self.exchange else set(self.members)
        self.automatic = any('channel' in r for r in self.rules.values())
        self.holds = {n for n,rule in self.rules.items() if rule.get('hold')}
        ordinary = not project.get('fleet_tour') and not self.holds
        parked_tour = (project.get('fleet_tour') and len(self.holds) == 1 and
                       all(self.members[n]['start'] == self.members[n]['target'] and
                           not self.rules[n]['after'] for n in self.holds))
        # A complete tour round has measured bases and a visit per participant.
        # Never infer a moving roster from the round number alone.
        tour = project.get('fleet_tour')
        moving_tour = (not self.automatic and not self.exchange and not self.holds
                       and isinstance(tour, dict) and tour.get('version') == 1
                       and project.get('precision_stop') is True and all(
                           m.get('robot') == n and m.get('precision_stop') is True
                           and isinstance(m.get('visit'), dict) and m['visit'].get('center') == m['target']
                           and m.get('base') and self.models[n].center(Pose(*m['base'])) == Pose(*m['start'])
                           for n,m in self.members.items()))
        self.resolve_priority = bool(not self.automatic and not self.exchange
                                     and (ordinary or parked_tour or moving_tour)
                                     and project.get('fleet_protocol') == 2 and len(self.members) <= 4
                                     and len(self.members)-len(self.holds) >= 3)
        self.releases, self.stops = {}, {}
        self.parallel = {}
        if self.automatic:
            require(set(self.rules) == set(self.members) and all(
                    r.get('channel') == 1 for r in self.rules.values()),
                    'Invalid automatic channel roster')
            if self.holds:
                require(project.get('fleet_protocol') == 2 and project.get('fleet_tour')
                        and not self.exchange and self.holds != self.members.keys()
                        and all(m.get('robot') == n and bool(m.get('visit')) == (n not in self.holds)
                                and not self.rules[n]['after'] and not self.rules[n].get('bay_after')
                                for n,m in self.members.items())
                        and all(self.members[n]['start'] == self.members[n]['target'] for n in self.holds),
                        'Invalid automatic channel roster with parked members')
            self.static = project['settings']['clearance_m']['static']
            require(.1 <= self.static < inf and .05 <= self.margin < inf and all(
                    m['settings']['clearance_m'] == project['settings']['clearance_m']
                    for m in self.members.values()), 'Unsafe channel clearance')
            if grid is None:
                import base64
                import zlib
                grid = Grid(project['width'], project['height'], project['resolution'], project['origin'],
                            zlib.decompress(base64.b64decode(project['cells'], validate=True)))
            require(grid.resolution > 0 and len(grid.data) == grid.width*grid.height, 'Invalid channel map')
            self.grid = grid

    def observe(self, name, step, now):
        """Only committed world frames count towards a measured stop."""
        from tools.planar_field import HEARTBEAT_S
        from vehicle_core.model import STOP
        if name in self.parallel:
            _check_turn(self.grid, self.models[name], self.static, self.parallel[name], step.before, step.reach)
        if name in self.parked:
            require(step.before == step.after == self.parked[name] and step.twist == STOP,
                    'Motion without channel grant')
        elif step.twist == STOP:
            start, last, base = self.stops.get(name, (now,now,step.after))
            if step.after != base or now-last > HEARTBEAT_S or now <= last:
                start = now
            self.stops[name] = start, now, step.after
        else:
            self.stops.pop(name, None)

    def request(self, name, kind, path, now):
        model = self.models[name]
        require(name not in self.holds, 'Parked member cannot request a route')
        if self.automatic:
            sequence = ['bay','goal'] if self.rules[name]['bay'] else ['goal']
            index = len(self.records[name])
            require(name in self.parked and name not in self.pending and index < len(sequence)
                    and kind == sequence[index] and len(path) >= 2 and 0 <= now < inf,
                    'Invalid channel request')
        goal = self.rules[name]['bay'] if kind == 'bay' else self.members[name]['target']
        corridor = Corridor(model, self.parked[name], path, model.base(Pose(*goal)))
        if self.automatic and not _map_clear(self.grid, model, corridor, self.static):
            require(self.holds and len(self.holds)+1 == len(self.members)
                    and _parallel_sweep(self.grid, model, corridor, self.static),
                    f'{name}: route lacks map clearance')
            self.parallel[name] = self.parked[name].yaw
        self.records[name].append(dict(kind=kind, requested_s=now, granted_s=None, released_s=None,
                                       blockers=[], points=len(path), path=path))
        self.pending[name] = corridor
        if name in self.parallel:
            self.records[name][-1]['sweep_heading_rad'] = self.parallel[name]
        self.waiting.clear()
        if self.automatic and not self.exchange and self.initial - self.holds == {name}:
            # A stationary peer has no route. Its footprint stays in parked
            # for every grant, even if it registers after the final request.
            moving = [n for n in self.members if n not in self.holds]
            paths = {n: self.records[n][0]['path'] for n in moving}
            actual = channel_plan([self.members[n] for n in moving], paths, self.margin,
                                  names=moving if self.holds else None, clear=lambda n,c:
                                  (_parallel_sweep if n in self.parallel else _map_clear)(
                                      self.grid, self.models[n], c, self.static))
            for n,rule in actual['reservations'].items():
                self.records[n][0]['channel_after'] = rule['after']
        elif (self.resolve_priority and self.initial - self.holds == {name}
              and self.pending.keys() == self.members.keys() - self.holds):
            # A parked participant can register later. grant() still waits
            # for its own readiness signal, even after we have a route order.
            _priority_cycle(self)
        self.initial.discard(name)

    def grant(self, name, released, now):
        if self.initial or name in self.waiting:
            return False
        current = self.pending[name]
        record = self.records[name][-1]
        rule = self.rules[name]
        tokens = rule.get('bay_after', []) if record['kind'] == 'bay' else rule['after'] + record.get('channel_after', [])
        if 'priority_cycle' in record:
            require(all(self.records[n][0]['requested_s'] <= now for n in self.members if n not in self.holds),
                    'Priority cycle before all requests')
        if self.automatic or rule.get('bay_after') or 'priority_cycle' in record:
            require(record['requested_s'] <= now < inf and all(
                    t not in released or (self.releases.get(t) == released[t] and released[t] <= now)
                    for t in tokens), 'Unverified channel release')
        blockers = {t.split(':')[0] for t in tokens if t not in released}
        if record['kind'] == 'bay' and blockers:
            record['blockers'] = sorted(set(record['blockers']) | blockers)
            return False
        for peer, other in self.active.items():
            if current.conflicts(other, self.margin):
                blockers.add(peer)
        for peer, base in self.parked.items():
            if peer == name:
                continue
            if current.blocks(self.models[peer].envelope_pose(base), self.margin):
                if peer+':arrived' in released or peer+':clear' in released:
                    raise ValueError(f'{name}: actual route blocked by parked {peer}')
                if self.automatic and record['kind'] == 'bay':
                    raise ValueError(f'{name}: pullout blocked by parked {peer}')
                blockers.add(peer)
            if peer in self.pending:
                other = self.pending[peer]
                peer_record = self.records[peer][-1]
                if (peer_record['kind'] == 'bay' and
                        any(t not in released for t in self.rules[peer].get('bay_after', []))):
                    continue  # Still a parked obstacle, not yet competing for motion.
                # Do not strand the other route by parking on it. Otherwise
                # resolve unexpected crossings by priority, then vehicle id.
                if (other.blocks(self.models[name].envelope_pose(current.edges[-1][1]), self.margin)
                        or (self.rank[peer] < self.rank[name] and current.conflicts(other, self.margin)
                            and name+':arrived' not in self.rules[peer]['after']
                            and name+':arrived' not in peer_record.get('channel_after', [])
                            and not other.blocks(self.models[name].envelope_pose(self.parked[name]), self.margin)
                            and not current.blocks(self.models[peer].envelope_pose(other.edges[-1][1]), self.margin))):
                    blockers.add(peer)
        record['blockers'] = sorted(set(record['blockers']) | blockers)
        if blockers:
            self.waiting.add(name)
            if not self.active and not self.initial and self.waiting == self.pending.keys():
                raise ValueError('实际路线互锁，车辆保持停稳，请设置退让位或调整起终点')
            return False
        record['granted_s'] = now
        del self.parked[name]
        self.active[name] = self.pending.pop(name)
        self.waiting.clear()
        return True

    def release(self, name, base, now):
        record = self.records[name][-1]
        bay = record['kind'] == 'bay'
        if self.automatic:
            from tools.planar_field import HEARTBEAT_S, PROJECT_HOLD_S
            require(name in self.active and name in self.stops, 'No measured channel stop')
            start,last,pose = self.stops[name]
            require(record['granted_s'] <= start and last-start >= PROJECT_HOLD_S-1e-8
                    and 0 <= now-last <= HEARTBEAT_S and base == pose, 'Incomplete channel stop')
            self.check_stop(name, base, bay)
            del self.stops[name]
        del self.active[name]
        record['released_s'] = now
        self.releases[name+(':clear' if bay else ':arrived')] = now
        self.parked[name] = base
        self.waiting.clear()

    def check_stop(self, name, base, bay):
        from vehicle_core.drive import FINE_XY_M, FINE_YAW_RAD
        member = self.members[name]
        goal = self.rules[name]['bay'] if bay else member['target']
        center = self.models[name].center(base)
        error = hypot(center.x-goal[0],center.y-goal[1])
        if bay:
            require(error <= .1, 'Missed channel bay')
        elif member.get('precision_stop'):
            require(error <= FINE_XY_M and abs(wrap(center.yaw-goal[2])) <= FINE_YAW_RAD,
                    'Missed channel precision target')


def _measured_stop(trace, grant, end):
    from tools.planar_field import HEARTBEAT_S, PROJECT_HOLD_S
    rows = trace['samples'] + trace.get('fleet_precision_samples', [])
    tail = [r for r in rows if grant <= r[0] <= end]
    require(tail and end-tail[-1][0] <= HEARTBEAT_S, 'Missing channel release pose')
    last = tail[-1]
    previous = None
    for row in reversed(tail):
        require((previous is None or 0 < previous-row[0] <= HEARTBEAT_S)
                and row[1:4] == last[1:4] and not any(row[k] for k in (4,5,13)),
                'Motion before channel release')
        if last[0]-row[0] >= PROJECT_HOLD_S-1e-8:
            return Pose(*last[1:4])
        previous = row[0]
    raise ValueError('Missing channel stop window')


def verify_routes(traces, project, *, grid=None):
    """Independently reconstruct grants, even if another participant failed."""
    book = RouteCoordinator(project, grid=grid)
    windows, parked = [], []
    tokens = {t['robot']+':'+e['event']: e['seconds'] for t in traces for e in t['traffic']}
    if book.automatic:
        require([t['robot'] for t in traces] == list(book.members), 'Incomplete channel roster')
    for trace in traces:
        name = trace['robot']
        events = {e['event']: e['seconds'] for e in trace['traffic']}
        expected = ['bay', 'goal'] if book.rules[name]['bay'] else ['goal']
        routes = trace['routes']
        if book.automatic:
            require(trace['reservation'] == book.rules[name], 'Changed channel reservation')
            if name in book.holds:
                require(not routes and not trace['traffic'], 'Parked member issued a release')
            require(len(events) == len(trace['traffic']) and all(
                    any(r['kind'] == ('bay' if key == 'clear' else 'goal') and
                        r['granted_s' if key == 'start' else 'released_s'] == stamp for r in routes)
                    for key,stamp in events.items()), 'Unverified channel event')
        if ([r['kind'] for r in routes] != expected[:len(routes)]
                or ('start' in events and len(routes) != len(expected))
                or ('clear' in events and not routes)):
            raise ValueError(f'{name}: invalid route sequence')
        previous = 0.
        for request in routes:
            kind = request['kind']
            grant, end = request['granted_s'], request['released_s']
            path = request['path']
            if (request['points'] != len(path) or not previous <= request['requested_s'] < float('inf')
                    or (kind == 'goal' and (path != trace['plan'] or grant != events.get('start')))
                    or end != events.get('clear' if kind == 'bay' else 'arrived')
                    or any(n == name or n not in book.members for n in request['blockers'])):
                raise ValueError(f'{name}: route does not match tracking or release')
            if grant is None:
                if end is not None or request is not routes[-1]:
                    raise ValueError('Release without route grant')
                if book.resolve_priority or (book.automatic and not book.exchange):
                    book.request(name,kind,path,request['requested_s'])
                continue
            if not (request['requested_s'] <= grant < float('inf') and
                    (end is None or grant <= end < float('inf'))):
                raise ValueError('Invalid route interval')
            rule = book.rules[name]
            bay = kind == 'bay'
            required = rule.get('bay_after', []) if bay else rule['after']
            if book.automatic or 'bay_after' in rule:
                require(all(0 <= tokens.get(k,inf) <= grant for k in required), 'Early channel grant')
            if book.automatic and book.exchange and not bay:
                require(all(tokens[k] <= request['requested_s'] for k in required),
                        'Goal requested before release')
            base = book.parked[name]
            book.request(name, kind, path, request['requested_s'])
            windows.append((name, grant, float('inf') if end is None else end, book.pending[name]))
            if book.automatic:
                del book.pending[name]
                parked.append((name, previous, grant, book.models[name].envelope_pose(base)))
                if end is None:
                    require(request is routes[-1], 'Unreleased channel leg')
                    previous = inf
                else:
                    base = _measured_stop(trace, grant, end)
                    book.check_stop(name, base, bay)
                    book.parked[name], previous = base, end
            if kind == 'bay':
                if any(any(s[i] for i in (4, 5, 13)) for s in trace['samples'] if s[0] < grant):
                    raise ValueError('Moved before pullout route grant')
                if end is not None and not book.automatic:
                    previous = end
                    book.parked[name] = Pose(*next(s for s in reversed(trace['samples']) if s[0] <= end)[1:4])
        if book.automatic:
            parked.append((name, previous, inf, book.models[name].envelope_pose(book.parked[name])))
    if book.resolve_priority and (any('priority_cycle' in leg or 'channel_after' in leg
                                      for trace in traces for leg in trace['routes'])
                                  or any(records and 'priority_cycle' in records[0]
                                         for records in book.records.values())):
        require(book.initial == book.holds and [t['robot'] for t in traces] == list(book.members),
                'Priority cycle before all requests')
        ready = max(t['routes'][0]['requested_s'] for t in traces if t['robot'] not in book.holds)
        for t in traces:
            if t['robot'] in book.holds:
                require(not t['routes'] and not t['traffic'], 'Parked member issued a release')
                continue
            leg = t['routes'][0]
            expected = book.records[t['robot']][0]
            require('priority_cycle' in expected and leg.get('priority_cycle') == expected['priority_cycle']
                    and leg.get('channel_after') == expected['channel_after']
                    and (leg['granted_s'] is None or (ready <= leg['granted_s'] and
                         all(0 <= tokens.get(k,inf) <= leg['granted_s']
                             for k in expected['channel_after'] + book.rules[t['robot']]['after']))),
                    'Changed priority cycle or channel precedence')
    if book.automatic and not book.exchange and (windows or book.initial == book.holds):
        require(book.initial == book.holds, 'Channel grant before all requests')
        moving = [t for t in traces if t['robot'] not in book.holds]
        ready = max(t['routes'][0]['requested_s'] for t in moving)
        for t in moving:
            leg = t['routes'][0]
            required = book.records[t['robot']][0]['channel_after']
            require(leg.get('sweep_heading_rad') == book.parallel.get(t['robot'])
                    and leg.get('channel_after') == required and (leg['granted_s'] is None or
                    (ready <= leg['granted_s'] and all(0 <= tokens.get(k,inf) <= leg['granted_s'] for k in required))),
                    'Changed actual channel precedence')
            if t['robot'] in book.parallel:
                from vehicle_core.course import DT
                model = book.models[t['robot']]
                radius = max(hypot(x,y) for x,y in model.footprint)
                before = Pose(*t['start_base'])
                speed = turn = last = 0.
                for i, s in enumerate(t['samples'] + t.get('fleet_precision_samples', [])):
                    dt = s[0]-last if i < len(t['samples']) else DT
                    v,w = hypot(s[4],s[13]), abs(s[5])
                    reach = dt*(max(speed,v)+radius*max(turn,w))
                    _check_turn(book.grid, model, book.static, book.parallel[t['robot']], before, reach)
                    before, speed, turn, last = Pose(*s[1:4]), v, w, s[0]
    for n,a,b,corridor in windows:
        for peer,c,d,box in parked:
            if n != peer and max(a,c) < min(b,d):
                require(not corridor.blocks(box, book.margin), f'{n}: parked peer {peer} blocks grant')
    for (n, a, b, left), (m, c, d, right) in combinations(windows, 2):
        if max(a, c) < min(b, d) and (n == m or left.conflicts(right, book.margin)):
            raise ValueError(f'Overlapping actual route grants: {n} / {m}')
