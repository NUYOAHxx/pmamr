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
        for i, point in enumerate(options,1):
            pose = Pose(*vector(point,3,'pullout'))
            require(abs(pose.yaw)<=pi and getattr(case,'planning_grid',case.grid).footprint_free(pose,case.model,case.settings['clearance_m']['static']),
                    f'{name} 退让位 {i} 空间不足或角度无效 (pullout footprint not free)')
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
        self.notices = {}

    def update(self, stamp, channels, states, order, waiting, gap, blockers=None):
        self.notices.clear()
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
                    paired = any(k in waiting and (blockers is None or other in blockers.get(k, ()))
                                 for k,other in ((winner,loser),(loser,winner)))
                    if not paired:
                        # Two planners can both command zero when facing each other.
                        # Only infer a conflict inside a shared corridor with opposing goals.
                        if not any(all(overlap(states[n][0].envelope_pose(states[n][1]),lane)
                                       for n in (winner,loser)) for lane in self.lanes):
                            continue
                        if any(distance(channels[n].scene.case.goal,centers[n])<.35 or
                               distance(channels[n].scene.case.goal,centers[m])>=distance(channels[n].scene.case.goal,centers[n])
                               for n,m in ((winner,loser),(loser,winner))):
                            continue
                    for owner, passing in ((loser,winner),(winner,loser)):
                        model = channels[owner].model
                        visit = getattr(channels[owner].control,'visit',0)
                        candidates = []
                        for index,xyz in enumerate(self.bays.get(owner,[])):
                            goal = Pose(*xyz)
                            box = model.envelope_pose(model.base(goal))
                            if (owner,visit,index) in self.used or distance(goal,centers[owner]) < .4:
                                continue
                            if any(overlap(box,m.envelope_pose(p),gap+.1) for k,(m,p,_) in states.items() if k!=owner):
                                continue
                            if any(overlap(box,ch.destinations[ch.control.visit],gap+.1)
                                   for k,ch in channels.items() if k!=owner and getattr(ch,'destinations',[]) and ch.released):
                                continue
                            candidates.append((distance(goal,centers[owner]),index,xyz))
                        if candidates:
                            _,index,xyz = min(candidates)
                            self.used.add((owner,visit,index))
                            self.active = dict(owner=owner,winner=passing,bay=xyz,token=stamp,
                                               since=now,state='retreat',visit=visit)
                            break
                    if self.active:
                        break
                    for name,peer in ((loser,winner),(winner,loser)):
                        hint = '退让位被占用、过近或本段已使用' if self.bays else '未设置退让位'
                        self.notices[name] = f'与 {peer} 持续阻塞 · {hint}'
                if self.active:
                    break
        if not self.active:
            return
        a = self.active
        owner,winner = a['owner'],a['winner']
        c = channels[owner]
        require(c.control.phase=='nav' and getattr(c.control,'visit',0)==a['visit'],
                f'{owner} 退让期间原任务发生变化')
        require(now-a['since']<45,f"{owner} 与 {winner} 退让超时（45 仿真秒，{a['state']}），请检查退让位和通道净宽")
        if a['state']=='retreat':
            waiting.add(winner)
            if c.control.refuge == a['token']:
                require(distance(centers[owner],Pose(*a['bay']))<.20 and c.actual.twist.speed<.005 and abs(c.actual.twist.w)<.005,
                        'unconfirmed refuge stop')
                waiting.add(owner)
                self.passing_start = centers[winner]
                a.update(state='hold',hold_since=now)
        elif a['state']=='hold':
            waiting.add(owner)
            require(distance(centers[owner],Pose(*a['bay']))<.20 and c.actual.twist.speed<.005
                    and abs(c.actual.twist.w)<.005, f'{owner} 已偏离退让位')
            # A distant bay alone can increase separation. Confirm the peer also moved.
            cleared = (distance(centers[owner],centers[winner])>2.5
                       and distance(centers[winner], self.passing_start)>.4)
            if cleared or channels[winner].control.phase=='done':
                a['state']='resume'
        elif c.control.resumed == a['token']:
            self.stuck.clear()
            self.active = None
            return
        c.retreat = dict(a)
