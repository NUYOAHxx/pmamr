from pathlib import Path
from types import SimpleNamespace
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import Mock
from test_production import Files,ROOT
import test_production
from vehicle_core.course import read_json,write_json,verify_run,load_case
from vehicle_core.model import Pose,Twist,MODEL,STOP
from vehicle_core.protocol import Ownership,NANO
from vehicle_core.recovery import Retreat,validate_bays
from vehicle_core.mission import dispatch,prepare_mission,finish
from vehicle_core.fleet import load_fleet
from vehicle_core.perception import project_rings
from isaac_runtime.hosted import HostedMission
from isaac_runtime.sensors import validate
from isaac_runtime.dynamics import parameters,Trace,prepare


class Slow(TestCase):
    def test_5_percent_sim_clock_and_cutout(self):
        control = Ownership('abc',low_rtf=True)
        for i in range(61):
            now = i/3
            stamp = NANO+round(i*NANO/60)
            control.check_clock(stamp,now)
            def send(kind, *, control=control, stamp=stamp, now=now, **kw):
                control.receive(dict(seq=control.seq+1,ack_ns=stamp,kind=kind,**kw),now,STOP)
            if not i:
                send('hello',case_sha256='abc')
                send('reset')
                send('phase',phase='nav')
            send('heartbeat')
            if i%3==0:
                send('drive',source_ns=stamp,phase='nav',twist=Twist(.4,0).components())
            self.assertEqual(control.target(now).v,.4)
        self.assertFalse(control.fault)
        self.assertEqual(control.target(now+.76),STOP)
        self.assertTrue(control.fault)

    def test_heartbeat_cannot_extend_command(self):
        c = Ownership('x',low_rtf=True)
        c.phase,c.connected,c.stamp,c.command_stamp='nav',True,NANO,NANO
        c.demand = Twist(.5,0)
        c.ack_wall,c.ack=2.1,NANO
        self.assertEqual(c.target(2.1),STOP)
        self.assertIn('expired',c.fault)

    def test_no_cloud_same_ranges(self):
        rings = [[1.]*360 for _ in range(3)]
        full,points = project_rings(rings,MODEL)
        fast,empty = project_rings(rings,MODEL,False)
        self.assertTrue(points)
        self.assertEqual((fast,empty),(full,b''))

    def test_low_rtf_uses_fewer_candidates_with_same_limits(self):
        from vehicle_core.nav_config import nav_parameters
        for kind,key in [('dwb','vx_samples'),('mppi','batch_size')]:
            case=SimpleNamespace(model=MODEL,frame=lambda x:x,settings=dict(navigation=dict(controller=kind)))
            normal=nav_parameters(case)
            case.settings['low_rtf']=True
            fast=nav_parameters(case)
            self.assertEqual(normal['velocity_smoother'],fast['velocity_smoother'])
            def controller(config):
                return config['controller_server']['ros__parameters']['FollowPath']
            self.assertLess(controller(fast)[key],controller(normal)[key])


class Retreats(TestCase):
    def setUp(self):
        self.c = {n:SimpleNamespace(control=SimpleNamespace(phase='nav',refuge=None,resumed=None),
                                    model=MODEL,alignment=None,actual=SimpleNamespace(twist=STOP)) for n in ('a','b')}
        self.states = {'a':(MODEL,Pose(-.8,0,0),STOP),'b':(MODEL,Pose(.8,0,0),STOP)}
        self.r = Retreat({'b':[[.8,1.,0.]]})

    def tick(self,t,waiting=()):
        waiting=set(waiting)
        self.r.update(int(t*NANO),self.c,self.states,['a','b'],waiting,.05)
        return waiting

    def test_hold_then_return(self):
        self.assertEqual(self.tick(1),set())
        self.assertEqual(self.tick(4,{'b'}),{'a','b'})
        b = self.c['b']
        token = b.retreat['token']
        self.states['b'] = MODEL,MODEL.base(Pose(.8,1.,0)),STOP
        b.control.refuge=token
        self.tick(5)
        self.assertEqual(self.tick(6),{'b'})
        self.c['a'].control.phase='done'
        self.tick(7)
        self.assertEqual(b.retreat['state'],'resume')
        b.control.resumed=token
        self.tick(8)
        self.assertIsNone(self.r.active)

    def test_bad_refuge_and_timeout(self):
        self.tick(0)
        self.tick(4,{'a','b'})
        self.c['b'].control.refuge=self.r.active['token']
        with self.assertRaisesRegex(ValueError,'unconfirmed'):
            self.tick(5)
        with self.assertRaisesRegex(ValueError,'45'):
            self.tick(50)

    def test_no_bay_when_occupied_or_aligning(self):
        self.states['parked']=MODEL,Pose(.8,1.,0),STOP
        self.tick(1)
        self.assertEqual(self.tick(5,{'b'}),{'b'})
        self.assertIsNone(self.r.active)
        self.states.pop('parked')
        self.c['a'].alignment=True
        self.assertEqual(self.tick(6,{'b'}),{'b'})
        self.assertIsNone(self.r.active)

    def test_missing_proof_rejected(self):
        from evaluation.verify import check_retreats
        with self.assertRaisesRegex(ValueError,'missing retreat'):
            check_retreats([],dict(retreats=[{}]),{})


class Rounds(Files):
    def setUp(self):
        super().setUp()
        temp=TemporaryDirectory(dir='/tmp')
        self.addCleanup(temp.cleanup)
        self.root=Path(temp.name)/'m'
        self.config=self.work/'mission.json'
        self.data=read_json(ROOT/'configs/mission.example.json')
        self.data['course']=self.course.name
        for i,y in enumerate((-.55,.55)):
            self.data['robots'][i]['start_center_map']=[-.85,y,0.]
            self.data['tasks'][i]['goal_center_map']=[.85,y,0.]
            self.data['tasks'][i+2]['goal_center_map']=[-.85,y,0.]
        write_json(self.config,self.data)

    def test_transfer_measured_pose_and_enqueue(self):
        prepare_mission(self.config,self.root)
        first = self.root/'leg0001'
        cases = load_fleet(first)
        from vehicle_core.course import digest
        proof = dict(status='passed',robots={k:dict(status='passed',case_sha256=digest(first/k/'case.json'),
                                                   final_center_map=[.849,c.goal.y,0.])
                                             for k,c in cases.items()})
        write_json(first/'evaluation.json',proof)
        incoming = dict(self.data['tasks'][2],id='urgent',priority=99,goal_center_map=[-.5,-.55,0])
        write_json(self.root/'inbox/urgent.json',dict(tasks=[incoming]))
        state = read_json(self.root/'mission.json')
        finish(self.root,state,proof)
        cases = load_fleet(self.root/'leg0002')
        self.assertEqual(cases['robot01'].start.x,.849)
        self.assertEqual(cases['robot01'].settings['fleet']['task']['id'],'urgent')
        self.assertEqual(cases['robot02'].settings['fleet']['task']['id'],'deliver_b')
        with self.assertRaises(ValueError):
            finish(self.root,state,dict(status='failed'))
        self.assertFalse((self.root/'leg0003').exists())

    def test_idle_vehicle_remains_obstacle(self):
        self.data['tasks']=self.data['tasks'][:1]
        write_json(self.config,self.data)
        prepare_mission(self.config,self.root)
        case=verify_run(self.root/'leg0001')
        self.assertEqual(case.settings['parked'][0]['robot'],'robot02')
        session=HostedMission(Mock(),self.root)
        self.assertTrue(session.can_advance())

    def test_eligibility_reassignment_and_cycle(self):
        tasks = self.data['tasks'][:2]
        tasks[0]['eligible'].append('robot02')
        tasks[1]['eligible']=['robot01']
        robots={r['robot']:r for r in self.data['robots']}
        case=load_case(self.course)
        jobs=dispatch(robots,tasks,set(),case.grid,case.settings['clearance_m'])
        self.assertEqual(jobs['robot01']['id'],'load_b')
        for task in tasks:
            task['after']=[task['id']]
        with self.assertRaises(ValueError):
            dispatch(robots,tasks,set(),case.grid,case.settings['clearance_m'])
        with self.assertRaises(ValueError):
            validate_bays({'a':[[9.,9.,0.]]},{'a':case})

    def test_shared_first_round(self):
        self.data['shared_start']=dict(center_map=[-.85,-.55,0.],interval_s=4.,
                                        min_distance_m=1.,rule='all')
        for row in self.data['robots']:
            row['parking_center_map']=row.pop('start_center_map')
        write_json(self.config,self.data)
        prepare_mission(self.config,self.root)
        cases=load_fleet(self.root/'leg0001')
        self.assertEqual(cases['robot01'].start,cases['robot02'].start)
        self.assertNotEqual(cases['robot01'].staging,cases['robot02'].staging)

    def test_spin_vs_contact_speed(self):
        from math import sin,cos
        from isaac_runtime.dynamics import wheel_slip
        a=dict(rotation=[0.,0.,0.,1.],position=[0.,0.,0.])
        b=dict(rotation=[0.,sin(.05),0.,cos(.05)],position=[.0075,0.,0.])
        self.assertAlmostEqual(wheel_slip(a,b,MODEL.wheels[0],.01)['slip_m_s'],0.)
        b['position']=a['position']
        self.assertAlmostEqual(wheel_slip(a,b,MODEL.wheels[0],.01)['slip_m_s'],.75)

    def test_native_settings(self):
        validate(dict(rgb=True,lidar='local_profile'))
        for spec in ({},dict(rgb=True,resolution=[0,1]),dict(lidar='https://invalid')):
            with self.assertRaises(ValueError):
                validate(spec)
        p=read_json(ROOT/'configs/dynamics.example.json')['physics']
        parameters(MODEL,p)
        with self.assertRaises(ValueError):
            parameters(MODEL,dict(p,cargo_kg=2))

    def test_dynamics_requires_verified_trace(self):
        test_production.OfflineAcceptance.write_observations(self)
        data=read_json(ROOT/'configs/dynamics.example.json')
        data['run']=str(self.run_dir)
        write_json(self.config,data)
        prepare(self.config,self.root)
        trace=Trace(self.run_dir/'raw_gt.jsonl')
        self.assertEqual(trace.at(-1)['phase'],'nav')
        self.assertEqual(trace.at(1e6)['phase'],'settle')
        (self.run_dir/'raw_gt.jsonl').write_text('')
        with self.assertRaises(ValueError):
            prepare(self.config,self.root.parent/'bad')
