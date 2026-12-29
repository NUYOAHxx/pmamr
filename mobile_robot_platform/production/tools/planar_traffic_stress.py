"""Deterministic offline fleet exercises on the configured site occupancy grid.

Run with python -m tools.planar_traffic_stress --output NEW_DIRECTORY.
Use --verify DIRECTORY to check the retained frames without running ROS.
All positions in routes are base coordinates. Start, target and bay are centres.
"""
import argparse
import gzip
from itertools import combinations, pairwise
import json
from math import ceil, dist, hypot, inf, isfinite, pi, sqrt
from pathlib import Path
from time import perf_counter, thread_time
from types import SimpleNamespace

from tools.planar_field import HEARTBEAT_S, PROJECT_HOLD_S
from tools.planar_fleet import Proposal, select_brakes, world_step
from tools.planar_guard import NavigationGuard, REACTION_S
from tools.planar_peer_guard import check_peer_braking
from tools.planar_routes import Corridor, RouteCoordinator, channel_plan, channel_reservations, verify_routes
from vehicle_core.course import DT, SITE, digest, load_grid, map_assets, read_json, require
from vehicle_core.drive import Actuation, motion_step
from vehicle_core.model import Pose, STOP, Twist, load_model
from vehicle_core.traffic import check_sweeps


HOLD = ceil(PROJECT_HOLD_S / DT)
COLUMNS = ['seconds','x','y','yaw','v','w','request_v','request_vy','request_w',
           'peer_brake','proposed_v','proposed_vy','proposed_w','vy']
BRAKING = ('parked', 'crossing', 'head_on')
BURST = ('burst_8', 'burst_16')
CHANNELS = ('channel_detour', 'double_exchange')
CASES = (*BRAKING, 'junction', 'exchange', 'parallel_8', 'parallel_16', 'parallel_32',
         'queue_8', 'queue_16', 'queue_24')


def site():
    settings = read_json(SITE)
    files = map_assets(settings, SITE.parent)
    grid = load_grid(files['map_yaml'], files['map_pgm'])
    identity = dict(sha256={k: digest(v) for k,v in files.items()}, resolution=grid.resolution,
                    width=grid.width, height=grid.height, origin=grid.origin,
                    clearance_m=settings['clearance_m'])
    return grid, identity


def fixture(case):
    """The y=6.3 main aisle and the lateral spurs on this site's 25 mm grid."""
    require(case in CASES+BURST+CHANNELS or case in ('ring_8','priority_cycle','parked_priority'), 'Unknown stress case')
    members, paths, options = [], {}, []

    def add(*points, priority=0, heading=0., model='mecanum'):
        member = dict(vehicle=dict(model=model), priority=priority,
                      start=[*points[0], heading], target=[*points[-1], heading])
        members.append(member)
        vehicle = load_model(member['vehicle'])
        bases = [vehicle.base(Pose(*point, heading)) for point in points]
        paths[f'robot{len(members):02}'] = [[p.x, p.y] for p in bases]

    if case in ('priority_cycle','parked_priority'):
        add([2.4,5.82],[10.55,5.82],[7.9,5.82], priority=3)
        add([5.5,4.3],[5.5,6.87],[10.55,6.87],[5.5,6.87],[5.5,8.1], priority=2)
        add([10.55,5.82],[10.55,8.1], priority=1)
        if case == 'parked_priority':
            add([15.425,6.3])
        for m in members:
            m.update(precision_stop=True, settings=dict(clearance_m=dict(static=.1,vehicle=.05)))
        spec = dict(members=members, paths=paths, fleet_protocol=2)
        if case == 'parked_priority':
            spec['fleet_tour'] = dict(leg=1)
        return spec
    if case in CHANNELS:
        bays = []
        if case == 'channel_detour':
            # Chords are disjoint, the actual requests share a middle segment.
            for i,y in enumerate((5.82,6.87)):
                add([2.4,y],[3.6,y],[3.6,6.3],[4.3,6.3],[4.3,y],[5.5,y], priority=i)
        else:
            for x,u in ((2.4,5.5),(10.55,15.4)):
                add([x,5.82],[u,5.82], priority=1)
                add([u,5.82],[x,5.82])
                bays.append([u,6.87,0.])
        for m in members:
            m.update(precision_stop=True, settings=dict(clearance_m=dict(static=.1,vehicle=.05)))
        return dict(members=members, paths=paths, bays=bays)
    if case in BRAKING:
        add([3.5,6.3], [7.5,6.3], priority=1, model='differential')
        if case == 'parked':
            add([5.5,6.3], model='differential')
        elif case == 'crossing':
            add([5.5,4.3], [5.5,8.3], heading=pi/2, model='differential')
        else:
            add([7.5,6.3], [3.5,6.3], heading=pi, model='differential')
    elif case in BURST:
        # All pairs have exactly the same closing speed and distance.
        # Bound the test at 16: world_step searches brake subsets by size.
        for i in range(int(case.split('_')[1])//2):
            x, y = 1.5+6.5*(i%4), (5.65,6.95)[i//4]
            add([x,y],[x+4.,y],priority=1,model='differential')
            add([x+4.,y],[x,y],heading=pi,model='differential')
    elif case == 'junction':
        add([3.5,6.3], [7.5,6.3], priority=1)
        add([5.5,4.3], [5.5,8.3])
    elif case == 'exchange':
        a, b = [2.4,5.65], [5.5,5.65]
        add(a, b, priority=1)
        add(b, a)
        # The nearer alternatives lie on the winner's route or attempt to
        # return through its final parking space.
        for bay in ([4.,5.65], [5.5,6.85], [5.5,6.95], [5.5,8.]):
            resume = ([bay, b, a] if bay[1] == 6.85 else
                      [bay, [5.5,6.95], [2.4,6.95], a] if bay[1] != 6.95 else [bay, [2.4,6.95], a])
            options.append(dict(owner='robot02', bay=[*bay,0.], out=[b,bay], resume=resume))
    elif case == 'ring_8':
        stops = [[round(2.4+3.1*i, 2), 5.65] for i in range(8)]
        for i,(a,b) in enumerate(pairwise(stops)):
            add(a,b,priority=8-i)
        start, target = stops[-1], stops[0]
        bay = [start[0], 6.95]
        resume = [bay, [target[0],6.95], target]
        add(start, *resume, priority=1)
        options.append(dict(owner='robot08', bay=[*bay,0.], out=[start,bay], resume=resume))
    elif case.startswith('parallel_'):
        for i in range(int(case.split('_')[1])):
            x, y = .1+1.85*(i//2), (5.65,6.95)[i%2]
            add([x,y], [x+.7,y])
    else:
        count = int(case.split('_')[1])
        spurs = [.1,5.5,10.55,15.425,20.45,25.6][:6 if count == 24 else 4]
        for i in range(count):
            level, lane = divmod(i, len(spurs))
            x, other = spurs[lane], spurs[lane ^ 1]
            add([x,5.1-.84*level], [x,6.3], [other,6.3], [other,10.95-.84*level],
                priority=4-level)
    return dict(members=members, paths=paths, pullouts=options)


def allocation(spec, grid, margin):
    """The offline route follower translates at a fixed yaw on each segment."""
    require(isfinite(margin['static']) and margin['static'] >= 0., 'Invalid static clearance')
    members = spec['members']
    if spec.get('fleet_protocol') == 2:
        from vehicle_core.reservations import reserve
        if spec.get('fleet_tour'):
            # The last participant stays in every world tick. Only the
            # movers have jobs that can generate an arrival token.
            rules = reserve(members[:-1], grid, [])
            rules[f'robot{len(members):02}'] = dict(hold=True, after=[], bay=None)
        else:
            rules = reserve(members, grid, [])
        return dict(reservations=rules, fleet_protocol=2)
    if 'bays' in spec:
        require(members[0]['settings']['clearance_m'] == margin, 'Channel margin mismatch')
        evidence = {}
        rules = channel_reservations(members, grid, spec['bays'], evidence=evidence)
        return dict(reservations=rules, automatic=True, **evidence)
    models = {f'robot{i:02}': load_model(item['vehicle']) for i,item in enumerate(members,1)}

    def clear(name, corridor):
        model = models[name]
        if not model.holonomic or corridor.edges[0][0].yaw or corridor.edges[-1][1].yaw:
            return False
        return all(grid.footprint_free(model.center(Pose((a.x+b.x)/2, (a.y+b.y)/2, 0.)), model, margin['static'],
                                       longitudinal=(b.x-a.x)/2, lateral=(b.y-a.y)/2)
                   for a,b in corridor.edges)

    return channel_plan(members, spec['paths'], margin['vehicle'], clear=clear, pullouts=spec['pullouts'])


def profile(path):
    """Rest-to-rest, acceleration-limited, fixed-heading commands for the actual polyline."""
    commands = []
    for (x,y),(u,v) in pairwise(path):
        length = hypot(u-x,v-y)
        if not length:
            continue
        require(x == u or y == v, 'Expected an axis-aligned stress path')
        # Discrete trapezoid. Sum of midpoint velocities equals displacement.
        ramp = min(54, ceil(sqrt(length/.45)/DT))
        ticks = max(2*ramp, ramp+ceil(length/(.45*ramp*DT**2)))
        for tick in range(1, ticks+1):
            scale = min(ramp, tick, ticks-tick) / (ramp*(ticks-ramp)*DT)
            commands.append(Twist((u-x)*scale, vy=(v-y)*scale))
    require(commands, 'Empty stress leg')
    return commands + [STOP]*HOLD


class Drive:
    """Adapter for the same atomic world_step used by the planar ROS worker."""
    def __init__(self, item, grid, margin):
        model = load_model(item['vehicle'])
        self.case = SimpleNamespace(model=model, project=item, peer_brakes=0)
        self.pose = model.base(Pose(*item['start']))
        self.state = Actuation.stopped(model)
        self.guard = NavigationGuard(SimpleNamespace(model=model, map=grid, margin=margin,
                                    pose_free=lambda pose: grid.footprint_free(model.center(pose), model, margin)))
        require(self.guard.field.pose_free(self.pose), 'Unsafe start')
        self.demand = STOP
        self.samples = []
        self.traffic = []

    def advance(self, now):
        model = self.case.model
        trial = self.guard.step(self.pose, self.state, self.demand, DT)

        def make(step, braking):
            after, state, reach = step

            def commit():
                self.pose, self.state = after, state
                q = state.twist
                self.samples.append([now,after.x,after.y,after.yaw,q.v,q.w,*self.demand.vector,
                                     braking,*trial[1].twist.vector,q.vy])

            def brake():
                stopped = motion_step(model, self.pose, self.state, STOP, DT)
                require(self.guard.safe(self.pose, self.state, DT, stopped), 'Unsafe map brake')
                return make(stopped, True)

            return Proposal(self.pose, after, reach, state.twist, commit, brake if reach and not braking else None)
        return make(trial, False)

    def publish(self, stamp, peers):
        require(len(self.samples) == stamp, 'Non-atomic world commit')


def base_list(pose):
    return [pose.x, pose.y, pose.yaw]


def channel_path(spec, name, rule, kind, base):
    """Offline planner for one requested leg. Resume only from a measured bay."""
    if kind == 'bay':
        return [base[:2], rule['bay'][:2]]
    if rule['bay']:
        goal = spec['paths'][name][-1]
        return [base[:2], [goal[0],base[1]], goal]
    return spec['paths'][name]


def simulate(case, grid, identity):
    spec = fixture(case)
    gaps = identity['clearance_m']
    cars = {f'robot{i:02}': Drive(item, grid, gaps['static']) for i,item in enumerate(spec['members'],1)}
    schedule = None if case in BRAKING+BURST else allocation(spec, grid, gaps)
    released, running, completed = {}, {}, {}
    if schedule:
        book = RouteCoordinator(dict(members=spec['members'], reservations=schedule['reservations'],
                                     settings=dict(clearance_m=gaps), fleet_tour=spec.get('fleet_tour'),
                                     fleet_protocol=schedule.get('fleet_protocol')), grid=grid)
        retreat = schedule.get('pullout')
        if book.automatic:
            for car in cars.values():
                car.case.routes, car.case.begin = book, 0.
        elif retreat:
            book.request(retreat['owner'], 'bay', retreat['out'], 0.)
        else:
            for n in cars:
                if n in book.holds:
                    book.initial.discard(n)  # Same parked acknowledgement as nav2_planar.
                else:
                    book.request(n, 'goal', spec['paths'][n], 0.)
    trigger = None
    timings, cpu = [], []
    for tick in range(1, 18001):
        now = (tick-1)*DT
        if schedule:
            if book.automatic:
                for n,base in book.parked.items():
                    if n in book.pending or n in completed:
                        continue
                    rule = book.rules[n]
                    kind = 'bay' if rule['bay'] and not book.records[n] else 'goal'
                    if kind == 'goal' and not all(t in released for t in rule['after']):
                        continue
                    book.request(n, kind, channel_path(spec,n,rule,kind,base_list(base)), now)
            for n in sorted(book.pending, key=book.rank.get):
                if book.grant(n, released, now):
                    leg = book.records[n][-1]
                    running[n] = profile(leg['path'])[::-1]
                    if leg['kind'] == 'goal':
                        cars[n].traffic.append(dict(event='start', seconds=now))
            require(running, 'All routes waiting without an owner')
            for n,car in cars.items():
                car.demand = running[n].pop() if n in running else STOP
        else:
            for n,car in cars.items():
                car.demand = Twist(.65) if trigger is None and len(spec['paths'][n]) > 1 else STOP
        started = perf_counter()
        before_cpu = thread_time()
        world_step(cars, tick*DT, tick, gaps['vehicle'])
        cpu.append(thread_time()-before_cpu)
        timings.append(perf_counter()-started)
        if not schedule:
            if trigger is None and any(car.case.peer_brakes for car in cars.values()):
                trigger = tick
            if trigger and tick > trigger+HOLD and all(
                    not any(s[k] for k in (4,5,13)) for car in cars.values() for s in car.samples[-HOLD-1:]):
                break
            require(tick < 600, 'Conflict did not produce a controlled stop')
            continue
        for n in list(running):
            car = cars[n]
            leg = book.records[n][-1]
            if running[n]:
                continue
            bay = leg['kind'] == 'bay'
            goal = book.rules[n]['bay'] if bay else book.members[n]['target']
            require(car.state.twist == STOP and dist(base_list(car.case.model.center(car.pose)),goal) < 1e-8,
                    f'{n}: missed scheduled stop')
            del running[n]
            end = tick*DT
            book.release(n, car.pose, end)
            event = 'clear' if bay else 'arrived'
            car.traffic.append(dict(event=event, seconds=end))
            released[n+':'+event] = end
            if bay and not book.automatic:
                for peer in cars:
                    if peer != n:
                        book.request(peer, 'goal', spec['paths'][peer], end)
            elif not bay:
                completed[n] = tick
        if len(completed) + len(book.holds) == len(cars):
            break
        if retreat and len(completed) == len(cars)-1 and not running:
            book.request(retreat['owner'], 'goal', retreat['resume'], tick*DT)
    else:
        raise ValueError('Traffic simulation timeout')
    traces = []
    for n,car in cars.items():
        trace = dict(robot=n, columns=COLUMNS, samples=car.samples[:completed.get(n,tick)],
                     start_base=base_list(car.case.model.base(Pose(*car.case.project['start']))),
                     peer_brakes=car.case.peer_brakes, static_limits=car.guard.stats['limited'],
                     traffic=car.traffic)
        if schedule:
            trace.update(routes=book.records[n], plan=book.records[n][-1]['path'] if book.records[n] else [],
                         reservation=book.rules[n], checker=dict(xy_goal_tolerance=1e-5, yaw_goal_tolerance=.000174))
        traces.append(trace)
    data = dict(version=1, mode='offline_world_step', case=case, site=identity, dt=DT, reaction_s=REACTION_S,
                spec=spec, schedule=schedule, traces=traces)
    slowest = timings.index(max(timings))
    return data, dict(world_ms_p95=sorted(timings)[ceil(.95*len(timings))-1]*1000,
                      intervention_ms=timings[trigger-1]*1000 if trigger else None,
                      max_tick=slowest+1, thread_ms_at_max=cpu[slowest]*1000,
                      over_period=sum(t > DT for t in timings),
                      over_heartbeat=sum(t > HEARTBEAT_S for t in timings),
                      world_ms_max=max(timings)*1000, world_s=sum(timings))


def check_schedule(data, grid, gaps):
    """Bind grants to the original legs, parked obstacles, dependencies and measured stops."""
    spec, traces = data['spec'], data['traces']
    expected = allocation(spec, grid, gaps)
    require(data['schedule'] == expected, 'Channel allocation or wait graph changed')
    rules = expected['reservations']
    project = dict(members=spec['members'], reservations=rules, settings=dict(clearance_m=gaps),
                   fleet_protocol=expected.get('fleet_protocol'), fleet_tour=spec.get('fleet_tour'))
    verify_routes(traces, project, grid=grid)
    retreat = expected.get('pullout')
    tokens = {t['robot']+':'+e['event']: e['seconds'] for t in traces for e in t['traffic']}
    commands, parked, active = {}, [], []
    for item,t in zip(spec['members'], traces, strict=True):
        name, legs = t['robot'], t['routes']
        rule = rules[name]
        if rule.get('hold'):
            require(t['reservation'] == rule and not (legs or t['traffic'] or t['plan'])
                    and len(t['samples']) == max(len(r['samples']) for r in traces),
                    'Incomplete parked participant or unexpected departure')
            commands[name] = [STOP]*len(t['samples'])
            model = load_model(item['vehicle'])
            parked.append((name, 0, inf, model.envelope_pose(Pose(*t['start_base']))))
            continue
        is_owner = rule['bay'] is not None
        if expected.get('automatic'):
            expected_paths = [channel_path(spec,name,rule,leg['kind'], t['start_base'] if not i else
                              t['samples'][round(legs[i-1]['released_s']/DT)-1][1:4])
                              for i,leg in enumerate(legs)]
        else:
            expected_paths = [retreat['out'], retreat['resume']] if is_owner else [spec['paths'][name]]
        events = (['clear'] if is_owner else []) + ['start','arrived']
        require(t['reservation'] == rule and [r['path'] for r in legs] == expected_paths
                and [e['event'] for e in t['traffic']] == events, 'Missing or changed route or release')
        dependencies = rule['after'] + legs[-1].get('channel_after', [])
        after = max((tokens[k] for k in dependencies), default=0.)
        require(legs[-1]['granted_s'] == after, 'Early or delayed channel grant')
        rows = t['samples']
        commands[name] = [STOP]*len(rows)
        model = load_model(item['vehicle'])
        base, since = Pose(*t['start_base']), 0
        for leg in legs:
            bay = leg['kind'] == 'bay'
            requested = 0. if bay or not retreat else (
                after if is_owner else tokens[retreat['owner']+':clear'])
            if expected.get('automatic') and not bay:
                requested = max((tokens[k] for k in rule['after']), default=0.)
            needed = rule.get('bay_after', []) if bay else dependencies
            blockers = sorted({k.split(':')[0] for k in needed if tokens[k] > requested})
            require(leg['requested_s'] == requested and leg['blockers'] == blockers
                    and (not bay or leg['granted_s'] == max((tokens[k] for k in needed), default=0.)),
                    'Incorrect request, blockers or bay grant')
            start, end = (round(leg[key]/DT) for key in ('granted_s','released_s'))
            stream = profile(leg['path'])
            require(start*DT == leg['granted_s'] and end*DT == leg['released_s']
                    and 0 <= start < end <= len(rows) and end-start == len(stream), 'Invalid route duration')
            commands[name][start:end] = stream
            goal = rule['bay'] if bay else item['target']
            target = base_list(model.base(Pose(*goal)))
            require(all(not any(r[k] for k in (4,5,13)) and dist(r[1:4],target) <= 1e-8
                        for r in rows[end-HOLD-1:end]), 'Route released before full stop')
            if since < start:
                parked.append((name, since, start, model.envelope_pose(base)))
            active.append((name, start, end, Corridor(model, base, leg['path'], Pose(*target))))
            base, since = Pose(*rows[end-1][1:4]), end
        parked.append((name, since, inf, model.envelope_pose(base)))
        require(end == len(rows) and t['checker'] == dict(xy_goal_tolerance=1e-5, yaw_goal_tolerance=.000174),
                'Trace did not end at release or stop tolerance changed')
    # Rebuild idle intervals from measured releases, independently of the
    # dependency graph. A car stays an obstacle after its own trace ends.
    for n,a,b,corridor in active:
        for peer,c,d,box in parked:
            if n != peer and max(a,c) < min(b,d):
                require(not corridor.blocks(box, gaps['vehicle']), f'{n}: parked peer {peer} blocks grant')
    return commands


def check_rejection(raw, selected, margin):
    """The original tick itself must be clear. Prove future braking caused rejection."""
    check_sweeps({n: p[0] for n,p in raw.items()}, margin)
    try:
        check_peer_braking({n: p[1] for n,p in raw.items()}, margin)
    except ValueError as exc:
        if not str(exc).startswith('blocked peer braking sweep:'):
            raise
        cause = str(exc)
    else:
        raise ValueError('Unnecessary or fabricated peer brake')
    # For a joint intervention, demonstrate that omitting any one brake fails.
    for n in selected:
        trial = {k: p[1] if k == n or k not in selected else selected[k] for k,p in raw.items()}
        try:
            check_peer_braking(trial, margin)
        except ValueError as exc:
            if not str(exc).startswith('blocked peer braking sweep:'):
                raise
            continue
        raise ValueError('Redundant brake in joint intervention')
    return cause


def compare_brakes(data, grid, metrics, repeats=11):
    """Time selection on the first rejected proposals from a verified baseline."""
    require(repeats > 0, 'Expected at least one timing sample')
    event, = metrics['intervention']
    gaps = data['site']['clearance_m']
    cars, proposals = {}, {}
    for t,item in zip(data['traces'], data['spec']['members'], strict=True):
        car = cars[t['robot']] = Drive(item, grid, gaps['static'])
        for s in t['samples'][:event['tick']]:
            car.demand = Twist.from_vector(s[6:9])
            proposal = car.advance(s[0])
            if s[0] < event['seconds']:
                proposal.commit()
                require(car.samples[-1] == s, 'Comparison prefix mismatch')
            else:
                proposals[t['robot']] = proposal
    ms = []
    for _ in range(repeats):
        start = perf_counter()
        chosen = select_brakes(cars, proposals, gaps['vehicle'])
        ms.append((perf_counter()-start)*1000)
        require(sorted(chosen) == event['brakes'], 'Selection differs from world_step')
    for t in data['traces']:
        n = t['robot']
        chosen.get(n, proposals[n]).commit()
        require(cars[n].samples[-1] == t['samples'][event['tick']-1], 'Comparison commit mismatch')
    return dict(case=data['case'], mode='selection_only', tick=event['tick'],
                brakes=sorted(chosen), matches_world_step=True, selection_ms=ms)


def minimum_gap(traces, models):
    """Exact boundary distance at sample instants for these axis-aligned fixtures."""
    import numpy as np
    size = max(len(t['samples']) for t in traces)
    boxes = []
    for t,m in zip(traces, models, strict=True):
        start = Pose(*t['start_base'])
        center, half_x, half_y = m.envelope_pose(start)
        if start.yaw == pi/2:
            half_x, half_y = half_y, half_x
        xy = np.array([t['start_base'][:2]]+[s[1:3] for s in t['samples']])
        xy += [center.x-start.x, center.y-start.y]
        boxes.append((np.pad(xy, ((0,size+1-len(xy)),(0,0)), mode='edge'), np.array([half_x,half_y])))
    return min(float(np.linalg.norm(np.maximum(abs(a-b)-u-v, 0.), axis=1).min())
               for (a,u),(b,v) in combinations(boxes, 2))


def verify(data, grid, identity):
    """Replay actuators and both guards without calling world_step or trusting counters."""
    case = data['case']
    spec = fixture(case)
    require(data['version'] == 1 and data['mode'] == 'offline_world_step' and data['site'] == identity
            and data['spec'] == spec and data['dt'] == DT and data['reaction_s'] == REACTION_S,
            'Site, task or timing mismatch')
    gaps = identity['clearance_m']
    margin = gaps['vehicle']
    traces = data['traces']
    cars = {f'robot{i:02}': Drive(item, grid, gaps['static']) for i,item in enumerate(spec['members'],1)}
    require([t['robot'] for t in traces] == list(cars), 'Invalid member order')
    for t in traces:
        require(t['columns'] == COLUMNS and t['samples'] and t['start_base'] == base_list(cars[t['robot']].pose),
                'Missing samples or wrong initial pose')
    ticks = max(len(t['samples']) for t in traces)
    commands = None
    if case in BRAKING+BURST:
        require(data['schedule'] is None and ticks <= 600 and all(
                len(t['samples']) == ticks and not t['traffic'] and not t.get('routes') for t in traces),
                'Conflict probe should have no route releases')
    else:
        commands = check_schedule(data, grid, gaps)
    interventions = []
    peak = 0
    counts = dict.fromkeys(cars, 0)
    for i in range(ticks):
        moves, states, original, selected = {}, {}, {}, {}
        for t in traces:
            n = t['robot']
            car = cars[n]
            model = car.case.model
            box = model.envelope_pose(car.pose)
            if i >= len(t['samples']):
                moves[n], states[n] = (box,0.), (model,car.pose,STOP)
                continue
            s = t['samples'][i]
            demand = commands[n][i] if commands else (
                Twist(.65) if not interventions and len(spec['paths'][n]) > 1 else STOP)
            require(len(s) == len(COLUMNS) and s[0] == (i+1)*DT and s[6:9] == list(demand.vector)
                    and type(s[9]) is bool, 'Clock or requested motion mismatch')
            step = car.guard.step(car.pose, car.state, demand, DT)
            after, state, bound = step
            require(s[10:13] == list(state.twist.vector), 'Uncommitted proposal mismatch')
            original[n] = (box,bound), (model,after,state.twist)
            if s[9]:
                require(not commands and not interventions and demand != STOP, 'Unexpected brake')
                step = motion_step(model, car.pose, car.state, STOP, DT)
                require(car.guard.safe(car.pose, car.state, DT, step), 'Unsafe brake sweep')
                after, state, bound = step
                counts[n] += 1
                selected[n] = model,after,state.twist
            require(s[1:6] == [after.x,after.y,after.yaw,state.twist.v,state.twist.w]
                    and s[13] == state.twist.vy, 'Committed motion mismatch')
            car.pose, car.state = after, state
            moves[n], states[n] = (box,bound), (model,after,state.twist)
        if selected:
            cause = check_rejection(original, selected, margin)
            interventions.append(dict(tick=i+1, seconds=(i+1)*DT, brakes=sorted(selected), cause=cause))
        check_sweeps(moves, margin)
        check_peer_braking(states, margin)
        peak = max(peak, sum(v != STOP for _,_,v in states.values()))
    for t in traces:
        n = t['robot']
        tail = t['samples'][-HOLD-1:]
        require(len(tail) == HOLD+1 and all(s[1:4] == tail[0][1:4] and not any(s[k] for k in (4,5,13))
                                           for s in tail), 'Missing final stop')
        require(t['peer_brakes'] == counts[n] and t['static_limits'] == cars[n].guard.stats['limited'] == 0,
                'Guard counters or static limits mismatch')
    if case in BRAKING+BURST:
        expected = {'parked':['robot01'], 'crossing':['robot02'], 'head_on':['robot01','robot02']}
        require(len(interventions) == 1 and interventions[0]['brakes'] == expected.get(case, list(cars)),
                'Expected braking intervention was not observed')
    schedule = data['schedule'] or {}
    legs = [r for t in traces for r in t.get('routes', ())]
    metrics = dict(case=case, vehicles=len(cars), ticks=ticks, simulated_s=ticks*DT, peak_moving=peak,
                pair_ticks=ticks*len(cars)*(len(cars)-1)//2, intervention=interventions,
                min_sample_gap_m=minimum_gap(traces,[c.case.model for c in cars.values()]),
                completed=sum(bool(t.get('routes')) for t in traces), conflicts=len(schedule.get('conflicts', [])),
                wait_cycle=schedule.get('cycle', []), pullout=schedule.get('pullout'),
                queued=sum(r['granted_s']>r['requested_s'] for r in legs),
                max_wait_s=max((r['granted_s']-r['requested_s'] for r in legs),default=0.))
    if schedule.get('automatic') or schedule.get('fleet_protocol') == 2:
        actual = []
        for t,m in zip(traces,spec['members'],strict=True):
            name = t['robot']
            base, model = Pose(*t['start_base']), cars[name].case.model
            for leg in t['routes']:
                goal = t['reservation']['bay'] if leg['kind'] == 'bay' else m['target']
                actual.append((name, Corridor(model,base,leg['path'],model.base(Pose(*goal)))))
                base = Pose(*t['samples'][round(leg['released_s']/DT)-1][1:4])
        cycles = schedule.get('cycles', [legs[0].get('priority_cycle', [])])
        metrics.update(wait_cycles=cycles, intent_conflicts=schedule.get('intent_conflicts'),
                       wait_cycle=next(iter(cycles), []),
                       conflicts=sum(a.conflicts(b, margin) for (n,a),(p,b) in combinations(actual,2) if n != p),
                       bay_grants=sorted([r['granted_s'],r['released_s'],t['robot']]
                                         for t in traces for r in t['routes'] if r['kind']=='bay'),
                       arrivals=sorted([t['routes'][-1]['released_s'],t['robot']] for t in traces if t['routes']))
    return metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--output', type=Path)
    mode.add_argument('--verify', type=Path)
    mode.add_argument('--compare-brakes', type=Path, help='Replay only conflict probes and time offline selection')
    suite = parser.add_mutually_exclusive_group()
    suite.add_argument('--ring', action='store_true', help='Exercise the eight-vehicle wait cycle separately')
    suite.add_argument('--channels', action='store_true', help='Exercise online grants and two wait cycles')
    suite.add_argument('--parked-priority', action='store_true', help='Three moving vehicles and one parked tour member')
    suite.add_argument('--priority', action='store_true', help='Resolve a priority cycle with ordinary protocol 2')
    suite.add_argument('--burst', action='store_true', help='Simultaneous conflicts, up to 16 braking vehicles')
    args = parser.parse_args()
    root = args.output or args.verify or args.compare_brakes
    if args.compare_brakes and (args.ring or args.channels or args.priority or args.parked_priority):
        parser.error('This suite has no braking probes')
    grid, identity = site()
    cases = ('ring_8',) if args.ring else BURST if args.burst else CHANNELS if args.channels else CASES
    if args.priority:
        cases = ('priority_cycle',)
    if args.parked_priority:
        cases = ('parked_priority',)
    summary = dict(mode='offline_world_step', nav2_closed_loop=False, site=identity, dt=DT, cases=[])
    if args.output:
        root.mkdir(exist_ok=True, parents=True)
        require(not any(root.iterdir()), 'Output directory must be empty')
    else:
        manifest = read_json(root/'summary.json')
        require(len(manifest['cases']) == len(cases) and all(manifest[k] == summary[k]
                for k in summary if k != 'cases'), 'Manifest mismatch')
    for index,case in enumerate(cases):
        if args.compare_brakes and case not in BRAKING+BURST:
            continue
        path = root/(case+'.json.gz')
        if args.output:
            data, timing = simulate(case, grid, identity)
            with path.open('xb') as stream:
                with gzip.GzipFile(fileobj=stream, mode='wb', compresslevel=3, mtime=0) as out:
                    out.write(json.dumps(data, allow_nan=False, separators=(',',':')).encode())
            del data
        else:
            entry = manifest['cases'][index]
            require(entry['file'] == path.name and digest(path) == entry['sha256'], 'Trace digest mismatch')
        with gzip.open(path, 'rt') as stream:
            data = json.load(stream)
        require(data['case'] == case, 'Unexpected case')
        metrics = verify(data, grid, identity)
        if args.output:
            summary['cases'].append(dict(file=path.name, sha256=digest(path), metrics=metrics, timing=timing))
        else:
            require(entry['metrics'] == metrics, 'Recomputed metrics differ')
        result = compare_brakes(data, grid, metrics) if args.compare_brakes else metrics
        del data
        print(json.dumps(result, allow_nan=False), flush=True)
    if args.output:
        with (root/'summary.json').open('x') as stream:
            json.dump(summary, stream, indent=2, allow_nan=False)


if __name__ == '__main__':
    main()
