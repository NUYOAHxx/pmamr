"""One bounded retreat at a time, using approved map-frame pullouts and live Nav2."""
from math import hypot, pi
from vehicle_core.course import require, vector
from vehicle_core.model import Pose
from vehicle_core.traffic import overlap,zone_box


def validate_bays(bays,cases):
    require(isinstance(bays,dict) and bays.keys() <= cases.keys(), 'unknown pullout vehicle')
    for name, options in bays.items():
        case = cases[name]
        require(isinstance(options,list) and options,'expected list of pullout poses')
        for point in options:
            pose = Pose(*vector(point,3,'pullout'))
            require(abs(pose.yaw)<=pi and getattr(case,'planning_grid',case.grid).footprint_free(pose,case.model,case.settings['clearance_m']['static']),
                    'pullout footprint not free')
    return bays


def distance(a,b):
    return hypot(a.x-b.x,a.y-b.y)


class Retreat:
    def __init__(self,bays,zones=None):
        self.lanes = [zone_box(z) for z in (zones or {}).values() if z["kind"]!="junction"]
        self.bays = bays
        self.stuck = {}
        self.active = None
        self.used = set()

    def update(self, stamp, channels, states, order, waiting, gap):
        now = stamp/1e9
        centers = {k:m.center(p) for k,(m,p,_) in states.items()}
        for k,c in channels.items():
            c.retreat = None
            if (c.control.phase != 'nav' or c.alignment or c.actual.twist.speed>.015
                    or abs(c.actual.twist.w)>.04):
                self.stuck.pop(k,None)
            elif k not in self.stuck or distance(centers[k],self.stuck[k][1])>.04:
                self.stuck[k] = now,centers[k]
        if not self.active:
            stalled = [k for k in order if k in self.stuck and now-self.stuck[k][0]>=3.]
            for i,winner in enumerate(stalled):
                for loser in reversed(stalled[i+1:]):
                    if distance(centers[winner],centers[loser])>2.5:
                        continue
                    if not {winner,loser}.intersection(waiting):
                        # Two planners can both command zero when facing each other.
                        # Only infer a conflict inside a shared corridor with opposing goals.
                        if not any(all(overlap(states[n][0].envelope_pose(states[n][1]),lane)
                                       for n in (winner,loser)) for lane in self.lanes):
                            continue
                        if any(distance(channels[n].scene.case.goal,centers[n])<.35 or
                               distance(channels[n].scene.case.goal,centers[m])>=distance(channels[n].scene.case.goal,centers[n])
                               for n,m in ((winner,loser),(loser,winner))):
                            continue
                    model = channels[loser].model
                    candidates = []
                    for index,xyz in enumerate(self.bays.get(loser,[])):
                        goal = Pose(*xyz)
                        box = model.envelope_pose(model.base(goal))
                        if (loser,index) in self.used or distance(goal,centers[loser]) < .4:
                            continue
                        if any(overlap(box,m.envelope_pose(p),gap+.1) for k,(m,p,_) in states.items() if k!=loser):
                            continue
                        candidates.append((distance(goal,centers[loser]),index,xyz))
                    if candidates:
                        _,index,xyz = min(candidates)
                        self.used.add((loser,index))
                        self.active = dict(owner=loser,winner=winner,bay=xyz,token=stamp,
                                           since=now,state='retreat')
                        break
                if self.active:
                    break
        if not self.active:
            return
        a = self.active
        owner,winner = a['owner'],a['winner']
        c = channels[owner]
        require(now-a['since']<45,'retreat failed to clear conflict in 45 simulation seconds')
        if a['state']=='retreat':
            waiting.add(winner)
            if c.control.refuge == a['token']:
                require(distance(centers[owner],Pose(*a['bay']))<.20 and c.actual.twist.speed<.005,
                        'unconfirmed refuge stop')
                a.update(state='hold',hold_since=now)
        elif a['state']=='hold':
            waiting.add(owner)
            if (distance(centers[owner],centers[winner])>2.5 or channels[winner].control.phase=='done'):
                a['state']='resume'
        elif c.control.resumed == a['token']:
            self.stuck.clear()
            self.active = None
            return
        c.retreat = dict(a)
