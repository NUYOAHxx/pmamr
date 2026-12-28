import math
from struct import iter_unpack
from unittest import TestCase
from types import SimpleNamespace
import xml.etree.ElementTree as ET

from test_production import Files, ROOT
from vehicle_core.carter import navigation_model
from vehicle_core.course import TREE_NAME, prepare, verify_run, write_json
from vehicle_core.model import MODEL, MODELS, Pose
from vehicle_core.nav_config import nav_parameters
from vehicle_core.perception import SCAN_COUNT, project_rings, sample_rings, scan_heights
from vehicle_core.traffic import vehicle_ranges, check_sweeps


class RingProjection(TestCase):
    def test_vehicle_only_projection_and_departure(self):
        case = SimpleNamespace(model=MODEL, robot='self', map_from_world=Pose(1., 2., math.pi/2),
                               settings={'clearance_m': {'static': .02, 'vehicle': .12}})
        sample = dict(xyz=[-MODEL.center_x, 0, 0], xyzw=[0, 0, 0, 1], peer_turns=[],
                      fleet_view=[['self', 'nav', 1., 2., 0., .8, .5, .65],
                                  ['peer', 'done', 1., 4., 0., .8, .5, .65]])
        self.assertAlmostEqual(vehicle_ranges(case, sample)[180], 1.65)
        sample['fleet_view'].pop()
        self.assertTrue(all(math.isinf(r) for r in vehicle_ranges(case, sample)))
        sample['peer_turns'] = [[2., 0., 0., .5, .3]]
        self.assertAlmostEqual(vehicle_ranges(case, sample)[180], 1.4)

    def test_independent_vehicle_clearance(self):
        moves = {name: (MODEL.envelope_pose(Pose(x, 0., 0.)), 0.)
                 for name, x in [('a', 0.), ('b', .86)]}
        check_sweeps(moves, .01)
        with self.assertRaisesRegex(ValueError, 'blocked relative sweep'):
            check_sweeps(moves, .06)

    def test_nearest_return_wins_and_cloud_preserves_height(self):
        rings = [[None] * SCAN_COUNT for _ in range(3)]
        rings[0][180], rings[1][180], rings[2][180] = 1., 2., 3.
        rings[2][270] = 0.6
        ranges, cloud = project_rings(rings, MODEL)
        self.assertEqual((ranges[180], ranges[270]), (1., 0.6))
        self.assertEqual(ranges.count(math.inf), SCAN_COUNT - 2)
        points = list(iter_unpack('<fff', cloud))
        self.assertEqual(len(points), 4)
        for index, height in enumerate(scan_heights(MODEL)):
            self.assertAlmostEqual(points[index][2] + MODEL.scan_height, height)
            self.assertAlmostEqual(points[index][0], index + 1)
        self.assertAlmostEqual(points[-1][1], 0.6)
        rings[0][180] = None
        self.assertEqual(project_rings(rings, MODEL)[0][180], 2.)

    def test_world_rays_start_at_vehicle_center(self):
        for model in (*MODELS.values(), navigation_model()):
            calls = []

            def ray(*args, calls=calls):
                calls.append(args)
                return None, None

            pose = Pose(1., 2., math.pi / 2)
            rings = sample_rings(model, pose, ray)
            self.assertEqual(len(calls), 3 * SCAN_COUNT)
            self.assertEqual(project_rings(rings, model), ([math.inf] * SCAN_COUNT, b''))
            for index, height in enumerate(scan_heights(model)):
                self.assertTrue(0 < height < model.height)
                center = model.center(pose)
                self.assertEqual(calls[index * SCAN_COUNT + 180], (center.x, center.y, pose.yaw, height))

    def test_rejects_incomplete_or_invalid_scans(self):
        for value in (-1, True, math.inf, math.nan, 13., 'hit'):
            with self.assertRaises(ValueError):
                project_rings([[value] * SCAN_COUNT] * 3, MODEL)
        for rings in ([], [[None] * SCAN_COUNT] * 2, [[None] * 359] * 3):
            with self.assertRaises(ValueError):
                project_rings(rings, MODEL)


class Replanning(Files):
    def test_site_static_map_and_parked_vehicle_layers(self):
        self.settings.update(map_source='site', clearance_m={'static': .02, 'vehicle': .06},
                             parked=[dict(robot='p', vehicle={'model': 'differential'}, center_map=[0., .9, 0.])])
        write_json(self.course, self.settings)
        prepare(self.course, self.run_dir)
        params = nav_parameters(verify_run(self.run_dir))
        for key in ('local_costmap', 'global_costmap'):
            cost = params[key][key]['ros__parameters']
            self.assertEqual(cost['plugins'], ['static_layer','obstacle_layer','vehicle_layer','inflation_layer'])
            # A cell size is not a lower bound on physical clearance.
            self.assertEqual(cost['footprint_padding'], .02)
            self.assertEqual(cost['static_layer']['map_topic'], '/map')
            self.assertEqual(cost['obstacle_layer']['scan']['topic'], '/robot01/scene_scan')
            self.assertEqual(cost['vehicle_layer']['scan']['topic'], '/robot01/planning_scan')
            self.assertEqual(cost['vehicle_layer']['combination_method'], 1)
            self.assertTrue(cost['vehicle_layer']['scan']['clearing'])
        self.assertEqual(params['collision_monitor']['ros__parameters']['scan']['topic'], 'scan')

    def test_tree_is_frozen_and_passes_planner_output_to_controller(self):
        prepare(self.course, self.run_dir)
        tree = self.run_dir / TREE_NAME
        sequence = ET.parse(tree).find('.//PipelineSequence')
        rate, follow = sequence
        compute = rate.find('ComputePathToPose')
        self.assertEqual(rate.get('hz'), '1.0')
        self.assertEqual(compute.get('path'), follow.get('path'))
        params = nav_parameters(verify_run(self.run_dir))
        self.assertIn(compute.get('planner_id'), params['planner_server']['ros__parameters']['planner_plugins'])
        self.assertIn(follow.get('controller_id'), params['controller_server']['ros__parameters']['controller_plugins'])
        tree.write_text('<root/>')
        with self.assertRaisesRegex(ValueError, 'tree snapshot changed'):
            verify_run(self.run_dir, verify_assets=False)

    def test_two_instances_share_only_map_in_costmaps(self):
        for robot in ('robot01', 'robot02'):
            self.settings['robot'] = robot
            write_json(self.course, self.settings)
            run = self.work / robot
            prepare(self.course, run)
            params = nav_parameters(verify_run(run))
            for key in ('global_costmap', 'local_costmap'):
                costmap = params[key][key]['ros__parameters']
                self.assertEqual(costmap['plugins'], ['static_layer', 'obstacle_layer', 'inflation_layer'])
                self.assertEqual(costmap['static_layer']['map_topic'], '/map')
                self.assertEqual(costmap['robot_base_frame'], robot + '/base_link')
                source = costmap['obstacle_layer']['scan']
                self.assertTrue(source['marking'] and source['clearing'] and source['inf_is_valid'])
                self.assertEqual(source['topic'], f'/{robot}/scan')
            self.assertEqual(params['collision_monitor']['ros__parameters']['scan']['topic'], 'scan')

    def test_telemetry_is_relative(self):
        package = ROOT / 'ros2_ws/src/mrp_bringup'
        profile = (package / 'rviz/single_course.rviz').read_text()
        source = (package / 'mrp_bringup/bridge.py').read_text()
        for topic in ('obstacle_points', 'gt_path', 'plan'):
            self.assertIn('Value: ' + topic + '\n', profile)
            self.assertIn("'" + topic + "'", source)
