import math
from types import SimpleNamespace
import unittest

from vehicle_core.drive import Actuation, PrecisionApproach, motion_step
from vehicle_core.model import MODELS, Pose, STOP, Twist
from vehicle_core.nav_config import nav_parameters, travel_policy
from vehicle_core.travel import TravelLimiter, path_preview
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
                            x, y = -model.reverse, 0. if mode == 2 else model.lateral
                            self.assertEqual(smoother['min_velocity'][:2], [x, -y])
                            self.assertEqual(smoother['max_velocity'][1], y)
                            plugins = params['controller_server']['ros__parameters']
                            self.assertEqual(plugins['controller_plugins'], ['FollowPath'])
                            axis = mode in (None, 0)
                            if controller == 'dwb':
                                self.assertEqual('MrpAxis' in follow['critics'], axis)
                                self.assertEqual(follow['vy_samples'], 1 if mode == 2 else 17)
                                self.assertEqual((follow['min_vel_x'],follow['max_vel_y']),(x,y))
                            else:
                                self.assertEqual('MrpAxisCritic' in follow['critics'], axis)
                                if axis:
                                    self.assertEqual(follow['PreferForwardCritic']['cost_weight'], 0.)
                                    self.assertEqual(follow['PathAngleCritic']['mode'], 1)
                                self.assertEqual(follow['motion_model'],'DiffDrive' if mode == 2 else 'Omni')
                                self.assertEqual((follow['vx_min'],follow['vy_max']),(x,y))

    def test_long_payload_and_nmpc_use_the_same_direction_as_cruise(self):
        from dataclasses import replace
        model = replace(MODELS['dual_steer'], payload=(1.6, .6, .2, 0., 0.))
        for mode in (0, 1):
            settings = dict(navigation=dict(planner='navfn', controller='nmpc'), nav_tuning=dict(travel_mode=mode))
            params = nav_parameters(SimpleNamespace(model=model,settings=settings,frame=str,
                                    planning_grid=SimpleNamespace(resolution=.025)))
            follow = params['controller_server']['ros__parameters']['FollowPath']
            if mode == 0:
                axis = follow['MrpAxisCritic']
                self.assertEqual(axis['straight_length'], 2.)
                self.assertEqual(axis['straight_tolerance'], .05)
                self.assertGreater(follow['prune_distance'], axis['straight_length'])
                for key in ('straight_length','straight_tolerance'):
                    self.assertEqual(follow['terminal_'+key], axis[key])
            else:
                self.assertNotIn('terminal_straight_length', follow)
                self.assertNotIn('MrpAxisCritic', follow)

    def test_command_ownership(self):
        for model in OMNI:
            for cmd in (Twist(v=-.1),Twist(vy=.1),Twist(v=.1,vy=.1),Twist(v=.1,w=.3)):
                owner = Ownership('run',model,travel_policy=travel_policy(model,{'nav_tuning':{'travel_mode':2}}))
                owner.check_clock(NANO,1.)
                def send(kind, *, owner=owner, **fields):
                    owner.receive(dict(kind=kind,seq=owner.seq+1,ack_ns=NANO,**fields),1.,STOP)
                send('hello',case_sha256='run')
                send('reset')
                send('phase',phase='nav')
                send('drive',phase='nav',source_ns=NANO,twist=cmd.components())
                if cmd.vy:
                    self.assertEqual(owner.phase,'fault')
                    self.assertEqual(owner.target(1.),STOP)
                else:
                    self.assertEqual(owner.target(1.),cmd)
            check_travel('omni','nav',Twist(vy=.2))
            self.assertEqual(travel_policy(model,{}),'axis')
            for cmd in (Twist(vy=.1),Twist(v=-.1),Twist(v=.2,vy=.1)):
                check_travel('axis','nav',cmd)
            with self.assertRaises(ValueError):
                check_travel('no_strafe','fine',Twist(vy=.02))
            for retired in ('forward', 'adaptive'):
                with self.assertRaisesRegex(ValueError, 'prepare'):
                    check_travel(retired, 'nav', STOP)

    def test_terminal_motion(self):
        for model in OMNI:
            for policy in ('axis', 'omni', 'no_strafe'):
                for x in (0.,.06):
                    with self.subTest(model=model.name,policy=policy,x=x):
                        goal = Pose(x,.04,0.)
                        servo = PrecisionApproach(model,goal,gate=False,allow_side=policy!='no_strafe')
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
                        self.assertEqual(lateral,policy!='no_strafe')
                        self.assertLess(math.hypot(pose.x-x,pose.y-.04),.0001)

    def test_legacy_frozen_runs_must_be_prepared_again(self):
        from vehicle_core.nav_config import effective_travel_policy
        for stored in ('adaptive', 'forward', 'omni'):
            with self.assertRaisesRegex(ValueError, '重新准备'):
                effective_travel_policy(OMNI[0], {'travel_policy': stored})
        for mode, policy in enumerate(('axis', 'omni', 'no_strafe')):
            self.assertEqual(effective_travel_policy(OMNI[0], dict(
                travel_policy=policy, nav_tuning=dict(travel_mode=mode))), policy)

    def test_obstacle_braking_and_recovery_are_acceleration_limited(self):
        p, m, s = Pose(0,0,0), OMNI[0], TravelLimiter()
        s.plan(0,[(0,0),(3,0)])
        s.update(0,p,.6,m,scan(3.))
        s.update(NANO,p,.6,m,scan(1.2))
        low = s.limit
        self.assertLess(low, m.forward)
        s.update(NANO+100_000_000,p,.1,m,CLEAR)
        self.assertAlmostEqual(s.limit, low + .1*m.linear_accel)
        s.update(NANO,p,.6,m,scan(.4))
        self.assertAlmostEqual(s.limit, low + .1*m.linear_accel)

    def test_straight_grid_path_and_stale_turn(self):
        p = Pose(0,0,1.57)
        steps = [(i*.05,(i//2)*.05) for i in range(40)]
        self.assertLess(path_preview(steps,p,1.5)[1],math.radians(25))
        s = TravelLimiter()
        s.plan(0,[(0,0),(.5,0),(.5,2)])
        s.update(3*NANO,p,.3,OMNI[0],CLEAR)
        self.assertEqual(s.turn_horizon, 0.)
        s.plan(4*NANO,steps)
        s.plan(2*NANO,[(0,0),(.5,0),(.5,2)])
        self.assertEqual(s.path, tuple(steps))

    def test_fixed_follow_path_keeps_preview_for_the_complete_action(self):
        s = TravelLimiter()
        path = [(0., 0.), (3., 0.), (3., 2.)]
        s.plan(0, path, fixed=True)
        s.update(9*NANO, Pose(2.5, 0., 0.), .4, OMNI[0], CLEAR)
        self.assertLess(s.limit, .5)
        s.plan(10*NANO, path)
        self.assertFalse(s.fixed_plan)

    def test_incomplete_scan_or_wheel_state_cannot_drive_the_preview(self):
        from dataclasses import replace
        from vehicle_core.travel import corridor_gap
        from vehicle_core.perception import face_ranges, mounted_hits
        model = MODELS['dual_steer']
        for ranges in (CLEAR[:-1], CLEAR + [float('inf')]):
            with self.assertRaises(ValueError):
                corridor_gap(model, ranges, 0.)
            with self.assertRaises(ValueError):
                face_ranges(model, ranges)
            with self.assertRaises(ValueError):
                mounted_hits(model, {'scan': dict(origin=(0., 0., 0.), yaw_deg=0.)}, {'scan': ranges})
        state = Actuation.stopped(model)
        for field in ('steers', 'rates'):
            incomplete = replace(state, **{field: getattr(state, field)[:-1]})
            with self.assertRaisesRegex(ValueError, 'wheel state count'):
                motion_step(model, Pose(0., 0., 0.), incomplete, Twist(.1, 0.), 1/60)

    def test_scan_origin_and_reverse_correction(self):
        from vehicle_core.travel import corridor_gap
        model = MODELS['differential']
        front = max(x for x, _ in model.footprint)
        self.assertAlmostEqual(corridor_gap(model, scan(1.), 0., scan_at_base=True), 1.-front)
        self.assertAlmostEqual(corridor_gap(model, scan(1.), 0.), 1.-front+model.center_x)
        s = TravelLimiter()
        s.plan(0, [(0., 0.), (3., 0.)], fixed=True)
        rear = [math.inf]*SCAN_COUNT
        rear[0] = .6
        s.update(10*NANO, Pose(0., 0., 0.), .4, OMNI[0], rear, direction=math.pi)
        self.assertLess(s.limit, .5)

    def test_single_controller_still_slows_without_changing_direction(self):
        s = TravelLimiter()
        pose = Pose(0, 0, 0)
        # Stale path, moving backwards: evaluate the rear corridor, not the nose.
        rear = CLEAR.copy()
        rear[0] = .54
        s.update(0, pose, .6, OMNI[0], rear, direction=math.pi)
        command = Twist(-.5, .4, .3)
        bounded = s.bound(command)
        self.assertLess(bounded.speed, command.speed)
        self.assertLess(bounded.v, 0)
        self.assertAlmostEqual(bounded.vy / bounded.v, command.vy / command.v)
        self.assertAlmostEqual(bounded.w / bounded.v, command.w / command.v)
        self.assertEqual(s.bound(Twist(w=.3)), Twist(w=.3))
        self.assertEqual(s.limited_commands, 1)
        s.plan(NANO, [(0., 0.), (-.35, 0.), (-.35, 2.)])
        s.update(NANO, pose, .5, OMNI[0], CLEAR)
        self.assertGreater(s.turn_horizon, 0)

    def test_path_behind_after_station_exit_and_sidewall_after_turn(self):
        for model in OMNI:
            limiter = TravelLimiter()
            limiter.plan(0, [(4.39, 3.065), (6.58, 3.065)])
            limiter.update(0, Pose(4.39, 3.065, math.pi), 0., model, CLEAR)
            self.assertEqual(limiter.bound(Twist(-.25)), Twist(-.25))
            limiter.plan(NANO,[(0,0),(0,4)])
            pose = Pose(0,0,0)
            ranges = scan(.65)
            limiter.update(NANO,pose,.3,model,ranges)
            clear = limiter.limit
            ranges[3*SCAN_COUNT//4] = .55
            limiter.update(2*NANO,pose,.3,model,ranges)
            self.assertLess(limiter.limit, clear)

    def test_invalid_mode(self):
        for mode in (-1,.5,3):
            with self.assertRaises(ValueError):
                travel_policy(OMNI[0],{'nav_tuning':{'travel_mode':mode}})
