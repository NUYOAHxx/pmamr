"""Exclusive grants on the actual FollowPath polylines, including pullouts."""
from itertools import combinations, pairwise
from math import atan2, hypot, isfinite

from vehicle_core.model import Pose, load_model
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


class RouteCoordinator:
    """Plan while parked. Do not start a controller before its route is granted."""
    def __init__(self, project):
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

    def request(self, name, kind, path, now):
        model = self.models[name]
        goal = self.rules[name]['bay'] if kind == 'bay' else self.members[name]['target']
        corridor = Corridor(model, self.parked[name], path, model.base(Pose(*goal)))
        self.records[name].append(dict(kind=kind, requested_s=now, granted_s=None, released_s=None,
                                       blockers=[], points=len(path), path=path))
        self.pending[name] = corridor
        self.initial.discard(name)
        self.waiting.clear()

    def grant(self, name, released, now):
        if self.initial or name in self.waiting:
            return False
        current = self.pending[name]
        record = self.records[name][-1]
        blockers = set()
        if record['kind'] != 'bay':
            blockers.update(token.split(':')[0] for token in self.rules[name]['after'] if token not in released)
        for peer, other in self.active.items():
            if current.conflicts(other, self.margin):
                blockers.add(peer)
        for peer, base in self.parked.items():
            if peer == name:
                continue
            if current.blocks(self.models[peer].envelope_pose(base), self.margin):
                if peer+':arrived' in released or peer+':clear' in released:
                    raise ValueError(f'{name}: actual route blocked by parked {peer}')
                blockers.add(peer)
            if peer in self.pending:
                other = self.pending[peer]
                # Do not strand the other route by parking on it. Otherwise
                # resolve unexpected crossings by priority, then vehicle id.
                if (other.blocks(self.models[name].envelope_pose(current.edges[-1][1]), self.margin)
                        or (self.rank[peer] < self.rank[name] and current.conflicts(other, self.margin)
                            and name+':arrived' not in self.rules[peer]['after']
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
        del self.active[name]
        self.records[name][-1]['released_s'] = now
        self.parked[name] = base
        self.waiting.clear()


def verify_routes(traces, project):
    """Independently reconstruct grants, even if another participant failed."""
    book = RouteCoordinator(project)
    windows = []
    for trace in traces:
        name = trace['robot']
        events = {e['event']: e['seconds'] for e in trace['traffic']}
        expected = ['bay', 'goal'] if book.rules[name]['bay'] else ['goal']
        routes = trace['routes']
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
                continue
            if not (request['requested_s'] <= grant < float('inf') and
                    (end is None or grant <= end < float('inf'))):
                raise ValueError('Invalid route interval')
            book.request(name, kind, path, request['requested_s'])
            windows.append((name, grant, float('inf') if end is None else end, book.pending[name]))
            if kind == 'bay':
                if any(any(s[i] for i in (4, 5, 13)) for s in trace['samples'] if s[0] < grant):
                    raise ValueError('Moved before pullout route grant')
                if end is not None:
                    previous = end
                    book.parked[name] = Pose(*next(s for s in reversed(trace['samples']) if s[0] <= end)[1:4])
    for (n, a, b, left), (m, c, d, right) in combinations(windows, 2):
        if max(a, c) < min(b, d) and (n == m or left.conflicts(right, book.margin)):
            raise ValueError(f'Overlapping actual route grants: {n} / {m}')
