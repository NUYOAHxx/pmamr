"""Fixed holonomic wheel constraints, without ROS or Isaac."""
import json
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

from vehicle_core.batch import metrics
from vehicle_core.drive import Actuation, PrecisionApproach, motion_step, saturated
from vehicle_core.model import MODELS, Pose, STOP, Twist, load_model
from vehicle_core.nav_config import nav_parameters


FIXED = ('mecanum', 'orthogonal_omni')


class FixedWheelControl(unittest.TestCase):
    def test_common_scale_preserves_translation_and_turn(self):
        for name in FIXED:
            model = MODELS[name]
            for request in (Twist(1.2, .4, .7), Twist(-.7, .4, -.5), Twist(.65, 2., -.4)):
                with self.subTest(name=name, request=request):
                    bounded = model.twist(request.components())
                    scale = bounded.v / request.v
                    self.assertTrue(0 < scale < 1)
                    self.assertAlmostEqual(bounded.vy, scale * request.vy)
                    self.assertAlmostEqual(bounded.w, scale * request.w)
                    self.assertLessEqual(bounded.speed, model.forward + 1e-12)
                    self.assertLessEqual(abs(bounded.vy), .5 + 1e-12)
                    self.assertLessEqual(abs(bounded.w), model.yaw_rate + 1e-12)
                    self.assertGreaterEqual(bounded.v, -model.reverse - 1e-12)

    def test_loaded_diagonal_fine_stays_on_line_in_both_directions(self):
        for name in FIXED:
            model = load_model({'model':name, 'load':{'size_mm':[400,300,100], 'limits':{'lateral':.02}}})
            for side in (-1, 1):
                with self.subTest(name=name, side=side):
                    pose = Pose(0,0,0)
                    state = Actuation.stopped(model)
                    servo = PrecisionApproach(model, Pose(.08, side*.08, 0), gate=True)
                    for tick in range(60*12):
                        if tick % 3 == 0:
                            command, done = servo.command(pose, state.twist)
                            if done:
                                break
                            self.assertLessEqual(abs(command.vy), model.lateral+1e-12)
                        pose, state, _ = motion_step(model, pose, state, command, 1/60)
                        self.assertAlmostEqual(pose.x, side*pose.y, places=9)
                    self.assertTrue(done)
                    self.assertEqual(state.twist, STOP)
                    self.assertLess(abs(pose.x-.08), .00005)

    def test_nav2_caps_follow_the_weakest_wheel_not_a_shared_magic_speed(self):
        for name in FIXED:
            wheel = {'motor_sign':-1, 'radius':.06, 'max_rad_s':3.}
            if name == 'mecanum':
                wheel['roller_angle'] = math.radians(55)
            m = load_model({'model':name, 'overrides':{'wheels':{'FrontLeft':wheel}}})
            expected = [saturated(m,t).vector[i] for i,t in enumerate(
                (Twist(m.forward),Twist(vy=m.lateral),Twist(w=m.yaw_rate)))]
            for controller in ('mppi','dwb'):
                with self.subTest(name=name, controller=controller):
                    case = SimpleNamespace(model=m, frame=lambda frame: 'one/'+frame,
                                           settings={'nav_tuning':{'travel_mode':1},
                                                     'navigation':{'controller':controller,'planner':'navfn'}})
                    params = nav_parameters(case)
                    follow = params['controller_server']['ros__parameters']['FollowPath']
                    smoother = params['velocity_smoother']['ros__parameters']
                    keys = ('vx_max','vy_max','wz_max') if controller=='mppi' else ('max_vel_x','max_vel_y','max_vel_theta')
                    for i,key in enumerate(keys):
                        self.assertAlmostEqual(follow[key], expected[i])
                        self.assertAlmostEqual(smoother['max_velocity'][i], expected[i])
                        self.assertAlmostEqual(smoother['min_velocity'][i], -expected[i])
                    self.assertAlmostEqual(params['behavior_server']['ros__parameters']['max_rotational_vel'], expected[2])

    def test_precision_spin_respects_loaded_yaw_and_wheel_cap(self):
        for name in FIXED:
            model = load_model({'model':name, 'overrides':{'yaw_rate':.2, 'wheels':{'FrontRight':{'max_rad_s':.3}}}})
            servo = PrecisionApproach(model, Pose(0,0,1.), gate=False)
            command, done = servo.command(Pose(0,0,0), STOP)
            self.assertFalse(done)
            self.assertTrue(0 < command.w <= .2)
            self.assertAlmostEqual(model.wheel_rates(command)[1], .3)

    def test_requested_wheel_load_diagnostics_ignore_yields_and_fine(self):
        for name in FIXED:
            model = MODELS[name]
            case = dict(vehicle={'model':name}, vehicle_model=model.snapshot(), map_from_world=[0,0,0])
            rows = [dict(phase='fine' if ms==100 else 'nav', stamp_ns=ms*1000000, xyz=[0,0,0],
                         xyzw=[0,0,0,1], drive_vxyw=[0,0,0], actuation='tracking', yielding=ms==80,
                         demand_vxyw=[.6,.5,1.] if ms in (0,30) else [.62,.5,1.04]) for ms in (0,30,80,100)]
            with tempfile.TemporaryDirectory() as tmp:
                folder = Path(tmp)
                (folder/'ros_trial.json').write_text('{}')
                (folder/'raw_gt.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows))
                result = metrics(folder,case)
            self.assertAlmostEqual(result['nav_wheel_limited_s'], .03 if name=='mecanum' else 0.)
            expected = 21. if name=='mecanum' else 1.535 / math.sqrt(2) / .075
            self.assertAlmostEqual(result['nav_peak_wheel_request_pct'], 100*expected/18.)

    def test_mixed_wheel_saturation_differs_by_geometry(self):
        request = Twist.from_vector((.6,.5,1.))
        for name, scale in [('mecanum',18/21),('orthogonal_omni',1.)]:
            model = MODELS[name]
            applied = saturated(model, model.twist(request.components()))
            for got,wanted in zip(applied.vector,request.scale(scale).vector, strict=True):
                self.assertAlmostEqual(got,wanted)
            self.assertLessEqual(max(map(abs, model.wheel_rates(applied))),18.+1e-10)
