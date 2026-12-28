from unittest import TestCase
from unittest.mock import patch

from evaluation.verify import center_in_map
from test_production import Files, ROOT
from vehicle_core.carter import BOUNDS, DRIVE_MAP, REQUIRED_LAYERS, ROOT_SHA256, VARIANTS, verify_asset_evidence
from vehicle_core.course import load_case, read_json, write_json
from vehicle_core.drive import Actuation, motion_step
from vehicle_core.model import Pose, Twist, load_model
from vehicle_core.nav_config import nav_parameters


def selection(path='/local/NovaCarter/nova_carter.usd'):
    config = read_json(ROOT / 'configs/carter.vehicle.example.json')
    config['official_asset']['usd'] = str(path)
    return config


class CarterProfile(TestCase):
    def test_requires_local_asset_calibration_and_joint_mapping(self):
        for key in ('usd', 'drive_map', 'control_calibration', 'variants'):
            value = selection()
            value['official_asset'].pop(key)
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, 'requires a local USD'):
                load_model(value)
        value = selection('https://example.invalid/carter.usd')
        with self.assertRaisesRegex(ValueError, 'pinned local official'):
            load_model(value)
        value = selection()
        value['official_asset']['drive_map']['Left']['sign'] = -1
        with self.assertRaisesRegex(ValueError, 'wheel drive mapping differs'):
            load_model(value)
        value = selection()
        value['official_asset']['control_calibration']['base_origin_in_usd'] = [.05, 0, 0]
        with self.assertRaisesRegex(ValueError, 'control origin'):
            load_model(value)

    def test_calibrated_footprint_uses_drive_base_not_geometric_center(self):
        model = load_model(selection())
        self.assertAlmostEqual(model.footprint[0][0], BOUNDS[0][0])
        self.assertAlmostEqual(model.footprint[2][0], BOUNDS[1][0])
        self.assertAlmostEqual(model.track, .4132)
        self.assertAlmostEqual(model.center_x, -.223792572)
        case = {'floor_z_m': 0., 'map_from_world': [1., 2., 0.], 'vehicle_model': model.snapshot()}
        raw = {'xyz': [3., 4., 0.], 'xyzw': [0., 0., 0., 1.]}
        self.assertAlmostEqual(center_in_map(raw, case)[0], 4. + model.center_x)
        self.assertAlmostEqual(model.base(model.center(Pose(5, 1, 1.2))).x, 5.)

    def test_carter_remains_differential_and_executes_official_track(self):
        model = load_model(selection())
        with self.assertRaisesRegex(ValueError, 'unsupported lateral'):
            model.twist([0, .3, 0, 0, 0, 0])
        pose, state, _ = motion_step(model, Pose(0., 0., 0.), Actuation.stopped(model), Twist(0., .5), .01)
        self.assertAlmostEqual(pose.x, 0.)
        self.assertLess(state.rates[0], 0.)
        self.assertGreater(state.rates[1], 0.)
        self.assertAlmostEqual(model.forward_map(state.rates, state.steers).w, state.twist.w)


class CarterCourse(Files):
    def test_missing_or_unofficial_asset_and_missing_dependency(self):
        path = self.work / 'nova_carter.usd'
        self.settings['vehicle'] = selection(path)
        write_json(self.course, self.settings)
        with self.assertRaises(FileNotFoundError):
            load_case(self.course)
        path.write_text('not an official USD')
        with self.assertRaisesRegex(ValueError, 'USD hash differs'):
            load_case(self.course)
        with patch('vehicle_core.course.digest', return_value=ROOT_SHA256):
            with self.assertRaisesRegex(ValueError, 'selected variant dependency missing'):
                load_case(self.course)

    def test_nav_config_uses_official_extents_and_differential_constraints(self):
        path = self.work / 'nova_carter.usd'
        self.settings['vehicle'] = selection(path)
        write_json(self.course, self.settings)
        with patch('vehicle_core.carter.asset_files', return_value=path):
            case = load_case(self.course)
        nav = nav_parameters(case)
        params = nav['controller_server']['ros__parameters']['FollowPath']
        self.assertEqual((params['min_vel_y'], params['max_vel_y'], params['vy_samples']), (0., 0., 1))
        self.assertIn(str(BOUNDS[0][0]), nav['global_costmap']['global_costmap']['ros__parameters']['footprint'])

    def test_evidence_requires_official_hash_dependencies_and_wheel_geometry(self):
        root = self.work / 'nova_carter.usd'
        spec = selection(root)['official_asset']
        files = {str(root): ROOT_SHA256, **{str(root.parent / p): h for p, h in REQUIRED_LAYERS.items()}}
        wheels = {name: dict(mapping, position_m=[0., y, .14],
                            tire_bounds_m=[[-.14, y - .03485, 0.], [.14, y + .03485, .28]])
                  for (name, mapping), y in zip(DRIVE_MAP.items(), (.2066, -.2066), strict=True)}
        report = dict(kind='official_usd_kinematic_comparison', root_sha256=ROOT_SHA256, variants=VARIANTS,
                      drive_map=DRIVE_MAP, dependencies_sha256=files, official_physics='isolated',
                      official_sensors='not_run', body_bounds_m=BOUNDS, wheels=wheels)
        hashes = {'carter_usd': ROOT_SHA256}
        verify_asset_evidence(report, spec, hashes)
        wheels['Left']['position_m'][1] = .210
        with self.assertRaisesRegex(ValueError, 'wheel calibration differs'):
            verify_asset_evidence(report, spec, hashes)
        files.pop(str(root.parent / next(iter(REQUIRED_LAYERS))))
        with self.assertRaisesRegex(ValueError, 'missing selected asset dependencies'):
            verify_asset_evidence(report, spec, hashes)
