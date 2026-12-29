"""Per-step clearance bounds and timing diagnostics. No change to motion authority."""
from math import ceil, isfinite
from vehicle_core.clearance import chassis_probes
from vehicle_core.course import COMMAND_TIMEOUT, SITE_HEARTBEAT_S, feedback_timeout, require
from vehicle_core.traffic import overlap

ACTIVE = ('nav','nav_stop','fine','insert','settle','exit','turn','depart')
RESOLUTION = .0005


class Minimum:
    """Probe the previous best first. Only refine when a closer sweep is possible."""
    def __init__(self, limit):
        self.bound = limit

    def observe(self, query):
        high = self.bound
        hits = query(high)
        if not hits:
            return None
        # Most new minima differ from the previous one by just a few mm.
        # Verify a local bracket rather than assuming a maximum displacement.
        low = max(0.,high-.016)
        if low:
            near = query(low)
            if near:
                high,hits,low = low,near,0.
        while high-low > RESOLUTION:
            mid = (low+high)/2
            paths = query(mid)
            if paths:
                high, hits = mid, paths
            else:
                low = mid
        self.bound = low
        return dict(low=low, high=high, hits=sorted(hits))


class SweepLog:
    def __init__(self, limit):
        self.static = Minimum(limit)
        self.peer = Minimum(limit)

    def step(self, channel, moves):
        scene = channel.scene
        box, travel = moves[channel.name]
        peers = {key:value for key,value in moves.items() if key != channel.name}

        def obstacles(extra):
            return chassis_probes(channel.model, channel.previous, scene.floor_z,
                                  scene.floor_clearance, travel+extra, scene.overlap)

        def vehicles(extra):
            return [name for name,(other,reach) in peers.items()
                    if overlap(box, other, travel + reach + extra)]

        record = {'static': self.static.observe(obstacles)}
        if peers:
            record['peer'] = self.peer.observe(vehicles)
        return record


def percentile(values, fraction=.95):
    return sorted(values)[ceil(len(values)*fraction)-1] if values else None


def diagnostics(samples, case, center_in_map, colliders=None):
    """Replay recorded threshold changes, checking the time base and bisection bounds."""
    active = [i for i,s in enumerate(samples) if s['phase'] in ACTIVE]
    timeout = feedback_timeout(case)
    if timeout == SITE_HEARTBEAT_S:
        require(len(active) >= 2 and all('sweep_log' in samples[i] for i in active),
                'missing site heartbeat or sweep evidence')
        max_gap = 0
        previous_wall = None
        for row in samples:
            wall = row.get('wall_ns')
            require(type(wall) is int and wall > 0, 'invalid site heartbeat timestamp')
            if previous_wall is not None:
                max_gap = max(max_gap, wall - previous_wall)
                require(0 < wall - previous_wall <= timeout * 1e9, 'site heartbeat stalled or reversed')
            previous_wall = wall
    if not active or not any('sweep_log' in samples[i] for i in active):
        return {}
    first = samples[active[0]]
    limit = case['measurement_range_m']
    keys = {'static'}
    if case.get('parked') or case.get('fleet'):
        keys.add('peer')
    bounds = dict.fromkeys(keys, limit)
    allowed = {'peer': set(case.get('fleet',{}).get('roster',[])) |
               {v['robot'] for v in case.get('parked',[])}}
    allowed['peer'].discard(case['robot'])
    if colliders is not None:
        allowed['static'] = {p for group in colliders['obstacles'].values() for p in group}
    closest, ages, delays, intervals = {}, [], [], []
    previous = None
    for index in active:
        row = samples[index]
        wall = row['wall_ns']
        require(type(wall) is int and wall >= 0 and index > 0 and set(row['sweep_log']) == keys,
                'incomplete sweep timing evidence')
        if previous is not None:
            require(wall > previous, 'wall clock not monotonic')
        if previous is not None and samples[index-1]['phase'] in ACTIVE:
            require(wall-previous <= timeout*1e9, 'feedback stalled between active samples')
            intervals.append((wall-previous)/1e6)
        previous = wall
        if row['source_ns'] is not None:
            age = (row['stamp_ns']-row['source_ns'])/1e6
            require(0 <= age <= COMMAND_TIMEOUT*1000, 'command age outside allowed interval')
            ages.append(age)
        for delay in row['wire_ms']:
            require(isfinite(delay) and delay >= 0, 'negative command delivery time')
            delays.append(delay)
        for key, item in row['sweep_log'].items():
            if item is None:
                continue
            lo, hi = item['low'], item['high']
            require(0 <= lo < hi <= bounds[key] and hi-lo <= RESOLUTION+1e-12
                    and isinstance(item['hits'],list) and item['hits']
                    and all(isinstance(v,str) and v for v in item['hits'])
                    and (key not in allowed or set(item['hits']) <= allowed[key]),
                    'invalid minimum clearance refinement')
            bounds[key] = lo
            before = samples[index-1]
            x,y,yaw = center_in_map(before,case)
            closest[key] = dict(seq=row['seq'], stamp_ns=before['stamp_ns'],
                                elapsed_s=max(0,(before['stamp_ns']-first['stamp_ns'])/1e9),
                                center_map=[x,y,yaw], hits=item['hits'], upper_mm=hi*1000)
    require(intervals, 'missing active intervals')
    seconds = (previous-first['wall_ns'])/1e9
    duration = (samples[active[-1]]['stamp_ns']-first['stamp_ns'])/1e9
    median = percentile(intervals,.5)
    result = dict(wall_s=seconds, rtf=duration/seconds, frame_p95_ms=percentile(intervals),
                  frame_median_ms=median, jitter_spikes=sum(x>max(50,median*3) for x in intervals),
                  frame_max_ms=max(intervals), stalls_250ms=sum(x>250 for x in intervals),
                  command_age_sim_p95_ms=percentile(ages), command_age_sim_max_ms=max(ages,default=None),
                  wire_p95_ms=percentile(delays),
                  wire_max_ms=max(delays,default=None))
    if timeout == SITE_HEARTBEAT_S:
        result['site_heartbeat_max_ns'] = max_gap
    for key in sorted(keys):
        result[key+'_min_mm'] = bounds[key]*1000
        result[key+'_capped'] = key not in closest
        result[key+'_closest'] = closest.get(key)
    result['min_clearance_mm'] = min(bounds.values())*1000
    return result
