import math
from types import SimpleNamespace
import unittest

from vehicle_core.drive import Actuation, PrecisionApproach, motion_step
from vehicle_core.model import MODELS, Pose, STOP, Twist
from vehicle_core.nav_config import nav_parameters, travel_policy
from vehicle_core.travel import TravelSelector, path_preview
from vehicle_core.perception import SCAN_COUNT
from vehicle_core.protocol import NANO, Ownership, check_travel


OMNI = [MODELS[k] for k in ('mecanum', 'orthogonal_omni', 'dual_steer')]


CLEAR = [math.inf]*SCAN_COUNT


def scan(distance):
    ranges = CLEAR.copy()
    ranges[SCAN_COUNT//2] = distance
    return ranges


class TravelPolicy(unittest.TestCase):
    def test_planners_and_smoother(self):
        for model in OMNI:
            for mode in (None, 0, 1, 2):
                for planner in ('navfn','smac'):
                    for controller in ('dwb','mppi'):
                        with self.subTest(model=model.name,mode=mode,planner=planner,controller=controller):
                            options = {'vy_samples': 17}
                            if mode is not None:
                                options['travel_mode'] = mode
                            settings = dict(navigation=dict(planner=planner,controller=controller),nav_tuning=options)
                            params = nav_parameters(SimpleNamespace(model=model,settings=settings,frame=str))
                            follow = params['controller_server']['ros__parameters']['FollowPath']
                            smoother = params['velocity_smoother']['ros__parameters']
                            y = model.lateral if mode == 1 else 0.
                            x = -model.reverse if mode == 1 else 0.
                            self.assertEqual(smoother['min_velocity'][:2],
                                             [0.,0.] if mode==2 else [-model.reverse,-model.lateral])
                            self.assertEqual(smoother['max_velocity'][1],0. if mode==2 else model.lateral)
                            plugins = params['controller_server']['ros__parameters']
                            self.assertEqual('Maneuver' in plugins['controller_plugins'],mode in (None,0))
                            if mode in (None,0):
                                alternate = plugins['Maneuver']
                                if controller=='dwb':
                                    self.assertEqual(alternate['vy_samples'],17)
                                    self.assertEqual(alternate['min_vel_x'],-model.reverse)
                                    self.assertEqual(alternate['max_vel_y'],model.lateral)
                                else:
                                    self.assertEqual(alternate['motion_model'],'Omni')
                                    self.assertEqual(alternate['vx_min'],-model.reverse)
                                    self.assertEqual(alternate['vy_max'],model.lateral)
                            if controller == 'dwb':
                                self.assertEqual(follow['vy_samples'],17 if mode==1 else 1)
                                self.assertEqual((follow['min_vel_x'],follow['max_vel_y']),(x,y))
                            else:
                                self.assertEqual(follow['motion_model'],'Omni' if mode==1 else 'DiffDrive')
                                self.assertEqual((follow['vx_min'],follow['vy_max']),(x,y))

    def test_command_ownership(self):
        for model in OMNI:
            for cmd in (Twist(v=-.1),Twist(vy=.1),Twist(v=.1,vy=.1),Twist(v=.1,w=.3)):
                owner = Ownership('run',model,travel_policy=travel_policy(model,{'nav_tuning':{'travel_mode':2}}))
                owner.check_clock(NANO,1.)
                def send(kind, **fields):
                    owner.receive(dict(kind=kind,seq=owner.seq+1,ack_ns=NANO,**fields),1.,STOP)
                send('hello',case_sha256='run')
                send('reset')
                send('phase',phase='nav')
                send('drive',phase='nav',source_ns=NANO,twist=cmd.components())
                if cmd.v<0 or cmd.vy:
                    self.assertEqual(owner.phase,'fault')
                    self.assertEqual(owner.target(1.),STOP)
                else:
                    self.assertEqual(owner.target(1.),cmd)
            check_travel('omni','nav',Twist(vy=.2))
            self.assertEqual(travel_policy(model,{}),'adaptive')
            for cmd in (Twist(vy=.1),Twist(v=-.1),Twist(v=.2,vy=.1)):
                check_travel('adaptive','nav',cmd)
            with self.assertRaises(ValueError):
                check_travel('no_strafe','fine',Twist(vy=.02))

    def test_terminal_motion(self):
        for model in OMNI:
            for policy in ('adaptive','no_strafe'):
                for x in (0.,.06):
                    with self.subTest(model=model.name,policy=policy,x=x):
                        goal = Pose(x,.04,0.)
                        servo = PrecisionApproach(model,goal,gate=False,allow_side=policy=='adaptive')
                        pose, state = Pose(0,0,0),Actuation.stopped(model)
                        lateral = False
                        for _ in range(40*60):
                            cmd,done = servo.command(pose,state.twist)
                            check_travel(policy,'fine',cmd)
                            if done:
                                break
                            pose,state,_ = motion_step(model,pose,state,cmd,1/60)
                            lateral |= abs(state.twist.vy)>.001
                            self.assertLessEqual(state.twist.speed,.050001)
                        self.assertTrue(done)
                        self.assertEqual(lateral,policy=='adaptive')
                        self.assertLess(math.hypot(pose.x-x,pose.y-.04),.0001)

    def test_bend_and_return_to_straight(self):
        s = TravelSelector()
        s.plan(NANO,[(0,0),(3,0),(3,4)])
        self.assertEqual(s.update(NANO,Pose(0,0,0),.5,OMNI[0],CLEAR),'FollowPath')
        self.assertEqual(s.update(NANO+1,Pose(2.5,0,0),.5,OMNI[0],CLEAR),'Maneuver')
        self.assertEqual(s.reason,'bend')
        self.assertEqual(s.update(NANO+100_000_000,Pose(3,.1,1.),.4,OMNI[0],CLEAR),'Maneuver')
        self.assertEqual(s.update(2*NANO,Pose(3,.6,1.57),.5,OMNI[0],CLEAR),'FollowPath')

    def test_obstacle_and_hysteresis(self):
        p = Pose(0,0,0)
        s = TravelSelector()
        s.plan(0,[(0,0),(3,0)])
        self.assertEqual(s.update(0,p,.6,OMNI[0],scan(3.)),'FollowPath')
        self.assertEqual(s.update(NANO,p,.6,OMNI[0],scan(1.2)),'Maneuver')
        self.assertEqual(s.reason,'obstacle')
        self.assertEqual(s.update(NANO+300_000_000,p,.1,OMNI[0],CLEAR),'Maneuver')
        self.assertEqual(s.update(2*NANO,p,.2,OMNI[0],CLEAR),'FollowPath')

        self.assertEqual(s.reason,'clear')

    def test_straight_grid_path_and_stale_turn(self):
        p = Pose(0,0,1.57)
        steps = [(i*.05,(i//2)*.05) for i in range(40)]
        self.assertLess(path_preview(steps,p,1.5)[1],math.radians(25))
        s = TravelSelector()
        s.plan(0,[(0,0),(.5,0),(.5,2)])
        self.assertEqual(s.update(3*NANO,p,.3,OMNI[0],CLEAR),'FollowPath')
        s.plan(4*NANO,steps)
        s.plan(2*NANO,[(0,0),(.5,0),(.5,2)])
        self.assertEqual(s.update(4*NANO,p,.3,OMNI[0],CLEAR),'FollowPath')

    def test_sidewall_after_corner_does_not_hold_maneuver(self):
        s = TravelSelector()
        s.plan(0,[(0,0),(0,4)])
        pose = Pose(0,0,0)
        ranges = scan(.65)
        self.assertEqual(s.update(0,pose,.3,OMNI[0],ranges),'FollowPath')
        ranges[3*SCAN_COUNT//4] = .55
        self.assertEqual(s.update(NANO,pose,.3,OMNI[0],ranges),'Maneuver')
        self.assertEqual(s.update(2*NANO,pose,.3,OMNI[0],scan(.65)),'FollowPath')

    def test_invalid_mode(self):
        for mode in (-1,.5,3):
            with self.assertRaises(ValueError):
                travel_policy(OMNI[0],{'nav_tuning':{'travel_mode':mode}})
