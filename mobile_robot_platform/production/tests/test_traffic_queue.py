from math import pi
from types import SimpleNamespace as NS
from unittest import TestCase

from vehicle_core.model import MODEL, Pose, STOP, Twist
from vehicle_core.recovery import Retreat
from vehicle_core.traffic import TrafficQueue
from vehicle_core.patrol import reservations


def moving(x, yaw=0, stopped=False):
    return MODEL, Pose(x, 0, yaw), STOP if stopped else Twist(.5, 0.)


class Admission(TestCase):
    def setUp(self):
        self.queue = TrafficQueue()
        self.zones = {'Z0': dict(kind='lane_x', bounds=[-2,-1,2,1])}

    def step(self, second, **states):
        return self.queue.decide(second*10**9,states,list(states),self.zones,{},.01)

    def test_stop_preserves_ownership_until_exit(self):
        self.zones['Z0']['kind']='junction'
        self.step(1,a=moving(0),b=moving(-3))
        self.assertEqual(self.step(2,a=moving(0,stopped=True),b=moving(-3)),{'b'})
        self.assertIn('交叉口 1',self.queue.reasons['b'])
        self.assertEqual(self.queue.blockers['b'],{'a'})
        self.assertFalse(self.step(3,a=moving(6),b=moving(-3)))
        self.assertFalse(self.queue.reasons)

    def test_waiter_closes_convoy_then_gets_next_slot(self):
        self.step(1,a=moving(0),b=moving(3,pi))
        self.assertEqual(self.step(3,a=moving(0),c=moving(-3),b=moving(3,pi)),{'b'})
        self.assertEqual(self.step(8,a=moving(0),c=moving(-3),b=moving(3,pi)),{'b','c'})
        self.assertEqual(self.step(9,c=moving(-3),b=moving(3,pi)),{'c'})
        self.assertEqual(self.step(10,c=moving(-3),b=moving(9,pi)),set())


class Recovery(TestCase):
    def setUp(self):
        self.states = {'a':moving(-.8,stopped=True),'b':moving(.8,pi,True)}
        self.members = {n:NS(control=NS(phase='nav',visit=0,refuge=None,resumed=None),
                             model=MODEL,alignment=None,actual=NS(twist=STOP)) for n in self.states}

    def run_pair(self,bays,peer='a'):
        recovery=Retreat(bays)
        for t in (1,5):
            recovery.update(t*10**9,self.members,self.states,['a','b'],{'b'},.05,{'b':{peer}})
        return recovery

    def test_unrelated_blocker_never_triggers_detour(self):
        self.assertIsNone(self.run_pair({'b':[[.8,1,0]]},'c').active)

    def test_fallback_with_original_destination_protected(self):
        r=self.run_pair({'a':[[-.8,1,0]]})
        self.assertEqual(r.active['owner'],'a')
        self.members['a'].control.visit=1
        with self.assertRaisesRegex(ValueError,'原任务'):
            r.update(6*10**9,self.members,self.states,['a','b'],set(),.05)

    def test_distant_bay_alone_does_not_release_owner(self):
        r=self.run_pair({'b':[[.8,4.,0.]]})
        self.members['b'].control.refuge=r.active['token']
        self.states['b']=MODEL,MODEL.base(Pose(.8,4,0)),STOP
        def step(t):
            r.update(t*10**9,self.members,self.states,['a','b'],set(),.05)
            return r.active['state']
        self.assertEqual(step(6),'hold')
        self.assertEqual(step(7),'hold')
        self.states['a']=moving(1.,stopped=True)
        self.assertEqual(step(8),'resume')
        self.members['b'].control.resumed=r.active['token']
        r.update(9*10**9,self.members,self.states,['a','b'],set(),.05)
        self.assertIsNone(r.active)

    def test_absent_bay_reports_blocker(self):
        self.assertIn('未设置退让位',self.run_pair({}).notices['a'])

    def test_retreat_reserves_both_points(self):
        for i,ch in enumerate(self.members.values()):
            ch.scene=NS(case=NS(map_from_world=Pose(0,0,0)))
            ch.previous=Pose(6+i*2,0,0)
            ch.released=i==0
            ch.destinations=[MODEL.envelope_pose(MODEL.base(Pose(2+i,0,0)))]
        self.members['a'].retreat={'bay':[3,0,0]}
        self.members['b'].control.phase='ready'
        reservations(self.members,['a','b'],.01)
        self.assertFalse(self.members['b'].released)
        self.members['a'].retreat=None
        reservations(self.members,['a','b'],.01)
        self.assertTrue(self.members['b'].released)


class Evidence(TestCase):
    def test_peer_hold_and_same_visit_required(self):
        from evaluation.fleet import check_recovery
        req=dict(owner='a',winner='b',state='retreat',visit=2,token=1,bay=[1,2,0])
        rows={'a':dict(phase='nav',visit=2,stamp_ns=1,retreat=req),'b':dict(yielding=True)}
        check_recovery(rows,{})
        rows['b']['yielding']=False
        with self.assertRaisesRegex(ValueError,'released'):
            check_recovery(rows,{})
        rows['b']['yielding']=True
        rows['a']['visit']=3
        with self.assertRaisesRegex(ValueError,'visit'):
            check_recovery(rows,{})
        rows['a']['visit']=2
        rows['a']['stamp_ns']=45*10**9+1
        with self.assertRaisesRegex(ValueError,'window'):
            check_recovery(rows,{})

    def test_traffic_metrics_follow_simulation_clock(self):
        from evaluation.fleet import verify_frames
        import json
        stats={}
        streams={}
        for name,x in [('a',0),('b',3)]:
            row=dict(xyz=[x,0,0],xyzw=[0,0,0,1],phase='nav' if x else 'ready',dispatched=bool(x),
                     visit=1,reset=False,drive_vxyw=[0,0,0],yielding=bool(x))
            streams[name]=[json.dumps(dict(row,stamp_ns=t)) for t in (1,100000001,300000001)]
        verify_frames(streams,dict(a=MODEL,b=MODEL),traffic=stats)
        self.assertEqual(stats['a']['reservation_ns'],300000000)
        self.assertEqual(stats['b']['yield_ns'],300000000)
