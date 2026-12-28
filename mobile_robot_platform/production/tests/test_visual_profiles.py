from math import cos, pi, sin
from unittest import TestCase
from unittest.mock import patch
from types import SimpleNamespace

from test_carter import selection
from test_nav_selection import render
from test_production import ROOT
from vehicle_core.model import MODELS, Pose, load_model
from vehicle_core.nav_config import dwb_rotation_samples, vehicle_profile
from vehicle_core.visual import base_parts, multiply, goal_errors, map_parts, observer_profile, vehicle_color


def parts(model, angle=0., steer=0.):
    count = len(model.wheels)
    return {part.name: part for part in base_parts(model, [angle]*count, [steer]*count)}


def axis(part):
    quat = part.rotation
    conjugate = tuple(-value for value in quat[:3]) + (quat[3],)
    return multiply(multiply(quat, (0., 0., 1., 0.)), conjugate)[:3]


class VehicleProfiles(TestCase):
    def test_five_models_share_map_frame_with_correct_wheel_transforms(self):
        for model in (*MODELS.values(), load_model(selection())):
            pose = Pose(3., -2., pi/2)
            count = len(model.wheels)
            local = parts(model, angle=1., steer=.12)
            world = list(map_parts(model, [1.]*count, [.12]*count, pose, (255, 51, 0)))
            self.assertEqual(world[0].color, (1., .2, 0.))
            self.assertEqual(len(world), len(local))
            for part in world:
                original = local[part.name]
                x, y, z = original.position
                self.assertAlmostEqual(part.position[0], 3-y)
                self.assertAlmostEqual(part.position[1], -2+x)
                self.assertAlmostEqual(part.position[2], z)
                self.assertAlmostEqual(axis(part)[0], -axis(original)[1])
                self.assertAlmostEqual(axis(part)[1], axis(original)[0])

    def test_error_label_uses_geometric_center_and_shortest_angle(self):
        model = MODELS['differential']
        pose = model.base(Pose(1., 2., pi-.01))
        mm, angle = goal_errors(model, pose, Pose(1.002, 2., -pi+.01))
        self.assertAlmostEqual(mm, 2.)
        self.assertAlmostEqual(angle, .02*180/pi)

    def test_one_view_has_switchable_per_robot_topics(self):
        template = (ROOT/'ros2_ws/src/mrp_bringup/rviz/single_course.rviz').read_text()
        names = [f'agv_{i}' for i in range(9)]
        settings = dict(robot=names[2], fleet=dict(roster=names))
        case = SimpleNamespace(settings=settings, frame=lambda name: names[2]+'/'+name)
        profile = observer_profile(template, case)
        self.assertEqual(len(set(vehicle_color(dict(settings, robot=n)) for n in names)), 9)
        for name in names:
            for topic in ('vehicle_model', 'plan', 'gt_path', 'prediction'):
                self.assertEqual(profile.count(f'Value: /{name}/{topic}\n'), 1)
        self.assertNotIn('Value: vehicle_model\n', profile)
        self.assertIn('Target Frame: agv_2/base_link', profile)
        self.assertIn('Value: /map\n', profile)
        self.assertIn('Value: scene_scan\n', profile)
        case.settings = {}
        self.assertIn('Value: vehicle_model\n', observer_profile(template, case))

    def test_profiles_reach_costmaps_and_controllers(self):
        for model in (*MODELS.values(), load_model(selection())):
            with self.subTest(model=model.name):
                profile = vehicle_profile(model)
                params, _, dwb = render(model)
                for scope in ('local', 'global'):
                    key = scope + '_costmap'
                    layer = params[key][key]['ros__parameters']['inflation_layer']
                    self.assertEqual(layer['inflation_radius'], profile[scope + '_inflation_m'])
                samples = list(profile['dwb_samples'])
                stop = params['controller_server']['ros__parameters']['goal_checker']['rot_stopped_velocity']
                samples[2] = dwb_rotation_samples(samples[2], dwb['max_vel_theta'], stop)
                self.assertEqual([dwb[key] for key in ('vx_samples', 'vy_samples', 'vtheta_samples')], samples)
                self.assertEqual(dwb['sim_time'], profile['dwb_sim_time_s'])
                self.assertEqual(render(model, {'controller': 'mppi'})[2]['time_steps'], profile['mppi_time_steps'])
                if not model.holonomic:
                    self.assertEqual(render(model, {'controller': 'rpp'})[2]['lookahead_dist'], profile['rpp_lookahead_m'])

    def test_invalid_sampling_is_rejected(self):
        model = MODELS['differential']
        profile = vehicle_profile(model)
        profile['dwb_samples'][1] = 5
        with patch('vehicle_core.nav_config.json.loads', return_value=profile), self.assertRaises(ValueError):
            render(model)

    def test_body_and_wheel_locations(self):
        for model in (*MODELS.values(), load_model(selection())):
            geometry = parts(model)
            self.assertEqual(geometry['Chassis'].position[:2], (model.center_x, model.center_y))
            self.assertEqual(geometry['Chassis'].size[:2], (model.length, model.width))
            top = geometry['Deck' if model.name=='carter' else 'Grip0']
            self.assertAlmostEqual(top.position[2] + top.size[2]/2,
                                   model.height + model.bottom_z)
            for wheel in model.wheels:
                tire = geometry[wheel.name + '/Tire']
                self.assertEqual(tire.position, (wheel.x, wheel.y, wheel.radius))
                self.assertAlmostEqual(axis(tire)[0], -sin(wheel.yaw))
                self.assertAlmostEqual(axis(tire)[1], cos(wheel.yaw))

    def test_signed_rollers_and_steering_follow_feedback(self):
        for name in ('mecanum', 'orthogonal_omni'):
            model = MODELS[name]
            geometry = parts(model)
            rows = 2 if name=='orthogonal_omni' else 1
            self.assertEqual(sum('/Roller' in key for key in geometry), 4*rows*model.design.roller_count)
            for wheel in model.wheels:
                key = wheel.name + '/Roller0'
                self.assertAlmostEqual(axis(geometry[key])[2], sin(wheel.roller_hand * wheel.roller_angle)
                                       if wheel.roller_hand else 1.)
                self.assertLess(parts(model, pi/2)[key].position[2], wheel.radius)
        steered = parts(MODELS['dual_steer'], steer=pi/2)
        self.assertAlmostEqual(axis(steered['FrontLeft/Tire'])[0], -1.)
        self.assertIn('RearRight/Housing', steered)
        for name in ('differential', 'dual_steer'):
            model = MODELS[name]
            key = model.wheels[0].name + '/IndexLeft'
            self.assertNotEqual(parts(model)[key].position, parts(model, pi/2)[key].position)

    def test_rviz_wiring(self):
        package = ROOT / 'ros2_ws/src/mrp_bringup'
        profile = (package / 'rviz/single_course.rviz').read_text()
        self.assertIn('rviz_default_plugins/MarkerArray', profile)
        self.assertIn('Value: vehicle_model', profile)
        self.assertIn('Target Frame: __VEHICLE_BASE__', profile)
        self.assertIn('visualization_msgs', (package / 'package.xml').read_text())
