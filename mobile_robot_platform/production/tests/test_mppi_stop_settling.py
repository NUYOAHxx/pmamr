"""site31 停稳越界回归。使用真实执行器模型和合成需求，不启动 ROS。"""
import unittest
from types import SimpleNamespace

from tools.planar_stop_settling import station_brake_enabled, station_demand
from vehicle_core.drive import Actuation, motion_step
from vehicle_core.model import MODELS, Pose, STOP, Twist


class MppiStopSettling(unittest.TestCase):
    checker = dict(xy_goal_tolerance=.05, yaw_goal_tolerance=.08)

    def test_only_continuous_free_gate(self):
        nav = dict(planner='navfn', controller='mppi')
        case = SimpleNamespace(project=dict(continuous=True), precision=True,
                               settings=dict(navigation=nav, nav_tuning={}), model=MODELS['mecanum'])
        field = SimpleNamespace(station=False, entry=dict(strategy='normal'))
        self.assertTrue(station_brake_enabled(case, field))
        for obj, key, value in ((vars(field), 'station', True), (field.entry, 'strategy', 'point_axis'),
                                (nav, 'controller', 'dwb'), (nav, 'planner', 'lattice'),
                                (vars(case), 'precision', False), (case.project, 'continuous', False),
                                (vars(case), 'model', MODELS['differential'])):
            original = obj[key]
            obj[key] = value
            self.assertFalse(station_brake_enabled(case, field))
            obj[key] = original

    def test_preserve_cruise_inward_turn_and_translation(self):
        d = Twist(.01, .04, -.01)
        model = MODELS['orthogonal_omni']
        for errors in ((.2, .0799), (.04, -.0799), (.04, .03)):
            self.assertEqual(station_demand('follow_path', d, d, model, errors, self.checker), d)
        self.assertEqual(station_demand('follow_path', d, d, model, (.04, .0799), self.checker),
                         Twist(.01, 0., -.01))
        self.assertEqual(station_demand('settling', d, d, model, (.04, .03), self.checker), STOP)

    def test_outward_commands_before_and_after_success(self):
        # site31 两次返回的航向误差幅值。速度、符号和时间步是合成压力样本。
        for name, yaw in [('mecanum', .079907), ('orthogonal_omni', -.077066)]:
            model = MODELS[name]
            cmd = Twist(w=.049 if yaw > 0 else -.049)
            for protected in (False, True):
                pose, state = Pose(0., 0., yaw), Actuation.stopped(model)
                for tick in range(45):
                    phase = 'follow_path' if tick < 2 else 'settling'
                    demand = cmd if tick < 7 else STOP
                    if protected:
                        demand = station_demand(phase, demand, state.twist, model,
                                                (.04, pose.yaw), self.checker)
                    pose, state, _ = motion_step(model, pose, state, demand, 1/60)
                self.assertEqual(state.twist, STOP)
                self.assertEqual(abs(pose.yaw) <= .08, protected)

    def test_no_instantaneous_stop(self):
        model = MODELS['mecanum']
        initial = Pose(0., 0., .077)
        _, state, _ = motion_step(model, initial, Actuation.stopped(model), Twist(w=.049), .05)
        demand = station_demand('settling', state.twist, state.twist, model, (.04, .077), self.checker)
        pose, after, _ = motion_step(model, initial, state, demand, 1/60)
        self.assertGreater(pose.yaw, initial.yaw)
        self.assertTrue(0 < after.twist.w < state.twist.w)
