"""Exercise the real per-tick loop and Unix transport with planar test geometry."""
from contextlib import ExitStack
from pathlib import Path
import socket
import tempfile
import time
from types import SimpleNamespace
from unittest import TestCase

from isaac_runtime.run import Channel, CourseLoop
from vehicle_core.course import Case, write_json
from vehicle_core.model import MODEL, STOP, Pose, Twist
from vehicle_core.patrol import reservations
from vehicle_core.perception import SCAN_COUNT
from vehicle_core.protocol import Ownership, Wire


class IndependentPatrol(TestCase):
    def test_station_grant_when_occupied_and_after_release(self):
        def member(x, target):
            return SimpleNamespace(scene=SimpleNamespace(case=SimpleNamespace(map_from_world=Pose(0,0,0))),
                previous=Pose(x,0,0), control=SimpleNamespace(visit=0,phase='ready'),
                released=False, model=MODEL, destinations=[MODEL.envelope_pose(Pose(target,0,0)),
                                                        MODEL.envelope_pose(Pose(target+4,0,0))])
        members = dict(a=member(-3,0), b=member(3,0), c=member(6,9))
        reservations(members, list(members), .05)
        self.assertTrue(members['a'].released and members['c'].released)
        self.assertFalse(members['b'].released)
        self.assertIn('· a', members['b'].reservation_wait)
        a = members['a']
        a.previous, a.control.visit, a.released = Pose(0,0,0), 1, False
        reservations(members, list(members), .05)
        self.assertFalse(members['b'].released)
        a.previous = Pose(2,0,0)
        reservations(members, list(members), .05)
        self.assertTrue(members['b'].released)
        self.assertEqual(members['b'].reservation_wait, '')

    def test_illegal_advance_locks(self):
        for phase, visit, actual in [('nav',1,STOP), ('done',2,STOP), ('done',1,Twist(.1,0))]:
            c = Ownership('sample', visits=2)
            c.connected, c.phase = True,phase
            c.check_clock(10,0)
            c.receive(dict(kind='advance',seq=1,ack_ns=10,visit=visit),0,actual)
            self.assertTrue(c.fault)
            self.assertEqual(c.visit,0)

    def test_independent_handoff_while_other_robot_navigates(self):
        with ExitStack() as stack:
            root = Path(stack.enter_context(tempfile.TemporaryDirectory(dir='/tmp')))
            channels, clients = {}, {}
            for name, y in [('fast',1.),('slow',-1.)]:
                folder = root/name
                folder.mkdir()
                visits = [dict(goal_center_map=[x,y,0], comparison=dict(target=dict(id=str(x))))
                          for x in ([.3,.6] if name=='fast' else [1.5])]
                settings = dict(robot=name, map_from_world=[0,0,0],fleet=dict(patrol=visits),
                                clearance_m=dict(static=.01,vehicle=.05),coverage={},floor_z_m=0.,
                                measurement_range_m=3.,**visits[0])
                write_json(folder/'case.json',settings)
                case = Case(settings,{},None,MODEL)
                start = MODEL.base(Pose(0,y,0))
                scene = SimpleNamespace(case=case,model=MODEL,world_from_map=case.map_from_world.inverse(),
                    start=start, current=start, floor_z=0.,floor_clearance=.01,
                    goal=MODEL.base(case.goal),preflight={'colliders':{'obstacles':{}}})
                scene.pose = lambda s=scene:s.current
                scene.set_pose = lambda p,s=scene:setattr(s,'current',p)
                scene.raw = lambda s=scene:dict(xyz=[s.current.x,s.current.y,0],xyzw=[0,0,0,1])
                scene.chassis_hits = lambda *args:[]
                scene.overlap = lambda *args:[]
                scene.set_casters = lambda angles:None
                scene.set_wheels = lambda state,spins:(state.steers,spins)
                scene.scan = lambda pose:[[None]*SCAN_COUNT for _ in range(3)]
                channels[name] = Channel(stack,scene,folder,'test')
                client = stack.enter_context(socket.socket(socket.AF_UNIX,socket.SOCK_STREAM))
                client.connect(str(folder/'io.sock'))
                clients[name] = Wire(client)
            loop = CourseLoop(SimpleNamespace(case=case,parked={},changed_environment=False),channels)
            progressed = parked = False
            for tick in range(1200):
                for name,ch in channels.items():
                    c = ch.control
                    if tick < 2:
                        continue
                    msg = dict(kind='heartbeat')
                    if not c.connected:
                        msg.update(kind='hello',case_sha256=c.digest)
                    elif c.phase=='idle':
                        msg.update(kind='reset')
                    elif c.phase=='ready' and ch.released:
                        msg.update(kind='phase',phase='nav')
                    elif c.phase=='nav':
                        # At 20 ms and 0.5 m/s²: 10 ticks to reach 0.1 m/s.
                        remaining = ch.scene.goal.x-ch.scene.current.x
                        if remaining <= .01001:
                            msg.update(kind='phase',phase='nav_stop')
                        else:
                            msg.update(kind='drive',phase='nav',source_ns=c.stamp,twist=Twist(.1,0).components())
                    elif c.phase=='nav_stop' and ch.actual.twist==STOP:
                        msg.update(kind='phase',phase='fine')
                    elif c.phase=='fine':
                        msg.update(kind='phase',phase='settle')
                    elif c.phase=='settle' and c.stamp-c.phase_stamp >= 500000000:
                        msg.update(kind='phase',phase='done')
                    elif c.phase=='done' and c.visit+1<c.visits:
                        msg.update(kind='advance',visit=c.visit+1)
                    clients[name].send(dict(msg,seq=c.seq+1,ack_ns=c.stamp))
                finished = loop.tick((tick+1)*20000000,time.monotonic())
                if not tick:
                    continue
                for name,client in clients.items():
                    packets = client.poll()
                    while channels[name].wire.tx:
                        channels[name].wire.flush()
                        packets.extend(client.poll())
                    self.assertEqual(len(packets),1)
                fast,slow = channels['fast'],channels['slow']
                if fast.control.visit==1 and slow.control.phase=='nav':
                    progressed = True
                    self.assertFalse(fast.sample['reset'])
                    self.assertGreater(fast.scene.current.x,.4)
                    if fast.control.phase=='done':
                        parked = True
                        self.assertFalse(finished)
                if finished:
                    break
            self.assertTrue(finished and progressed and parked)
            self.assertTrue((root/'fast/arrival-001.json').exists())
