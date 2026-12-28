"""Frozen alternate gates. Change gates in Nav2 or reverse the exit turn at stopped settlement."""
from math import cos, sin, pi, hypot
from vehicle_core.course import FINE_CAPTURE_M, require
from vehicle_core.model import Pose
from vehicle_core.slot import entry, departure, search
from vehicle_core.traffic import parked_vehicles


def options(case):
    comp = case.settings['comparison']
    primary = comp['entry_plan']
    result = [primary]
    gap = case.settings['clearance_m']
    parked = [m.envelope_pose(base) for m,base in parked_vehicles(case.settings).values()]
    request = comp['target'].get('turn_direction','auto')
    distances = []
    for direction in ('right','left'):
        if request=='auto' and (direction=='right')==(primary['turn_rad']>0):
            distances.append((comp['entry_distance_m'],direction))
    for ratio in (.8,.6,.4):
        distances.append((max(.08,round(primary['back_m']*ratio,2)),request))
    candidates = [(d,direction,0) for d,direction in distances]
    allow_side = case.settings.get('travel_policy') != 'no_strafe'
    if case.model.holonomic and allow_side:
        candidates += [(primary['back_m'],request,sign) for sign in (-1,1)]
    for d,direction,sign in candidates:
        try:
            plan = search(case.planning_grid,case.model,case.goal,d,gap['static'],case.start,
                          FINE_CAPTURE_M,parked,gap['vehicle'],direction,side_sign=sign,allow_side=allow_side)
        except ValueError:
            continue
        if not any(all(p[k]==plan[k] for k in ('back_m','lateral_m','turn_rad')) for p in result):
            result.append(plan)
    if request=='auto':
        # Every feasible gate can have its own return direction. Recheck rotation
        # and departure with the exact same offsets already approved on entry.
        from vehicle_core.slot import turn_clear,clear_peers
        from vehicle_core.drive import steer_targets
        from vehicle_core.model import Twist
        for plan in tuple(result):
            if any(same_gate(plan,p) for p in result):
                continue
            turn = -plan['turn_rad']
            gate = entry(case.goal,plan['back_m'],plan['lateral_m'])
            if case.model.steering and not all(steer_targets(case.model,Twist(w=turn),[0.]*len(case.model.wheels))):
                continue
            if turn_clear(case.planning_grid,case.model,gate,turn,gap['static']+.004) and (
                    not parked or clear_peers(case.model,case.goal,gate,turn,parked,gap['vehicle'])):
                result.append(dict(plan,turn_rad=turn))
    return result


def apply(case,index):
    comp = case.settings['comparison']
    plans = comp['entry_options']
    require(type(index) is int and 0<=index<len(plans),'unapproved gate')
    comp['entry_plan'] = plans[index]


def volumes(model, goal, plan, margin):
    """Conservatively tile the approach, rotating corners and departure in map XY."""
    gate = entry(goal,plan['back_m'],plan['lateral_m'])
    pivot,end = departure(model,gate,plan['turn_rad'])
    base = model.base(gate)
    radius = max(hypot(abs(x)+margin,abs(y)+margin) for x,y in model.footprint)
    def box(pose,pad,dx=0.,dy=0.):
        c,a,b = model.envelope_pose(pose)
        return c,a+margin+pad+dx,b+margin+pad+dy
    for k in range(16):
        f = (k+.5)/16
        yield box(model.base(entry(goal,f*plan['back_m'],f*plan['lateral_m'])),0.,
                  plan['back_m']/32,abs(plan['lateral_m'])/32)
    for k in range(90):
        yield box(base.compose(Pose(0.,0.,plan['turn_rad']*(k+.5)/90)),radius*pi/360)
    length = hypot(end.x-pivot.x,end.y-pivot.y)
    yield box(model.base(entry(pivot,length/2)),0.,length/2)


class Watch:
    """Confirm a new obstacle twice. Replan only to another audited sweep."""
    def __init__(self,case):
        self.case = case
        self.plans = case.settings['comparison']['entry_options']
        self.boxes = []
        for plan in self.plans:
            self.boxes.append([(p.x,p.y,cos(p.yaw),sin(p.yaw),a,b)
                               for p,a,b in volumes(case.model,case.goal,plan,case.settings['clearance_m']['static'])])
        self.index = self.count = 0
        self.used = {0}
        self.pending = self.phase = None

    def update(self,center,ranges,stamp,phase='nav'):
        if self.phase!=phase:
            self.phase,self.count,self.pending = phase,0,None
        from vehicle_core.perception import ANGLES
        grid = self.case.grid
        goal = self.case.goal
        points = []
        for angle,r in zip(ANGLES, ranges, strict=True):
            if r is None or r>12:
                continue
            x,y = center.x+r*cos(center.yaw+angle),center.y+r*sin(center.yaw+angle)
            if hypot(x-goal.x,y-goal.y)>4:
                continue
            # Mapped surfaces have already been checked with the full swept polygon.
            if grid.at(*grid.coordinates(x,y))==0:
                points.append((x,y))
        def hit(i):
            for x,y in points:
                for u,v,c,s,a,b in self.boxes[i]:
                    if abs((x-u)*c+(y-v)*s)<=a and abs((y-v)*c-(x-u)*s)<=b:
                        return [x,y]
        point = hit(self.index)
        self.count = self.count+1 if point else 0
        if not point:
            self.pending = None
        elif self.count>=2:
            choice = next((i for i in range(len(self.plans)) if i not in self.used and
                           (phase=='nav' or (phase=='settle' and
                            same_gate(self.plans[i],self.plans[self.index]))) and not hit(i)),None)
            self.pending = dict(index=choice,hit=point,stamp_ns=stamp,phase=phase)
        return self.pending

    def accept(self,index,phase='nav'):
        require(self.phase==phase,'gate request from another phase')
        require(self.pending and type(index) is int and self.pending['index']==index,'stale gate request')
        if phase=='settle':
            require(same_gate(self.plans[index],self.plans[self.index]),'exit cannot change approach')
        apply(self.case,index)
        self.index = index
        self.used.add(index)
        self.pending = None
        self.count = 0


def same_gate(a,b):
    return a['back_m']==b['back_m'] and a['lateral_m']==b['lateral_m'] and a['turn_rad']==-b['turn_rad']


def replay(samples,case,trial):
    comp = case.get('comparison',{})
    if 'entry_options' not in comp:
        return
    plans = comp['entry_options']
    require(plans and plans[0]==comp['entry_plan'],'wrong initial approach')
    index,used,changes = 0,{0},[]
    previous = exit_change = None
    for row in samples:
        current = row['gate_index']
        require(type(current) is int and 0<=current<len(plans),'invalid gate index')
        if current!=index:
            phase = row['phase']
            require(phase in ('nav','settle') and current not in used and not any(row['drive_vxyw'])
                    and not any(row['demand_vxyw']), 'unsafe gate handoff')
            req = (previous or {}).get('gate_request')
            require(req and req.get('index')==current and previous['phase']==phase and req.get('phase')==phase
                    and not any(previous['drive_vxyw']) and not any(previous['demand_vxyw'])
                    and 0<=row['stamp_ns']-req['stamp_ns']<=250000000,
                    'missing recent stopped gate request')
            if phase=='settle':
                require(not exit_change and same_gate(plans[index],plans[current]),'invalid exit change')
                exit_change = dict(index=current,seq=row['seq'])
            else:
                changes.append((current,row['seq']))
            used.add(current)
            index=current
        previous = row
    require(trial.get('exit_change')==exit_change,'exit redirection evidence mismatch')
    logs = trial.get('gate_changes',[])
    require([(log['index'],log['seq']) for log in logs]==changes and
            all(log['cancelled'] and log['old_uuid']!=log['new_uuid'] for log in logs),
            'gate redirection evidence mismatch')
    comp['entry_plan'] = plans[index]
    return index
