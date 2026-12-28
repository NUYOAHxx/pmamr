import os
import unittest
from unittest.mock import patch

from test_production import Files, FIXTURES, ROOT
from vehicle_core.course import (CARTER_MAP_DIR, CARTER_MAP_NAME, digest, load_grid, map_assets, prepare,
                                 read_json, read_pgm, verify_run, write_json)

try:
    from PIL import Image
except ImportError:
    Image = None


class DefaultWarehouseMap(Files):
    def test_uses_pinned_checkout_and_never_falls_back(self):
        local = {'map_source': 'carter_test'}
        with patch.dict(os.environ, {'ISAAC_ROS_WORKSPACES': str(self.work)}):
            with self.assertRaisesRegex(ValueError, 'official Small Warehouse map missing'):
                map_assets(local, self.work)
            folder = self.work / CARTER_MAP_DIR
            folder.mkdir(parents=True)
            yaml = folder / (CARTER_MAP_NAME + '.yaml')
            image = folder / (CARTER_MAP_NAME + '.png')
            yaml.write_text('test YAML')
            image.write_bytes(b'test PNG')
            with self.assertRaisesRegex(ValueError, 'map differs'):
                map_assets(local, self.work)
            with patch.dict('vehicle_core.course.CARTER_MAP_HASHES', {'map_yaml': digest(yaml), 'map_image': digest(image)}):
                self.assertEqual(map_assets(local, self.work), {'map_yaml': yaml, 'map_image': image})
                with self.assertRaisesRegex(ValueError, 'site requires'):
                    map_assets({}, self.work)

    def test_partial_override_does_not_use_official_defaults(self):
        for partial in ({'map_yaml': 'map.yaml'}, {'map_image': 'map.png'}):
            with self.subTest(partial=partial), self.assertRaisesRegex(ValueError, 'site requires'):
                map_assets(partial, self.work)


@unittest.skipIf(Image is None, 'PNG suite requires Pillow (optional for PGM)')
class PngOccupancyMap(Files):
    def test_all_grayscale_values_in_both_directions_at_inclusive_thresholds(self):
        pixels = bytes(range(256))
        png = self.work / 'ramp.png'
        yaml = self.work / 'ramp.yaml'
        Image.frombytes('L', (256, 2), pixels + pixels[::-1]).save(png)
        for negate in (0, 1):
            yaml.write_text('image: ramp.png\nresolution: 0.025\norigin: [0, 0, 0]\n'
                            f'negate: {negate}\nfree_thresh: 0.2\noccupied_thresh: 0.8\n')
            expected = bytes(1 if v <= 51 else 101 if v >= 204 else 0 for v in pixels)
            if not negate:
                expected = expected[::-1]
            self.assertEqual(load_grid(yaml, png).data, expected[::-1] + expected)

    def test_opaque_grayscale_rgba_matches_pgm_and_is_frozen(self):
        width, height, pixels = read_pgm(FIXTURES / 'map.pgm')
        png = self.work / 'map.png'
        Image.frombytes('L', (width, height), pixels).convert('RGBA').save(png)
        yaml = self.work / 'map.yaml'
        yaml.write_text((FIXTURES / 'map.yaml').read_text().replace('map.pgm', 'map.png'))
        self.assertEqual(load_grid(yaml, png), load_grid(FIXTURES / 'map.yaml', FIXTURES / 'map.pgm'))
        self.settings.pop('map_pgm')
        self.settings.update(map_yaml='map.yaml', map_image='map.png')
        write_json(self.course, self.settings)
        prepare(self.course, self.run_dir)
        self.assertEqual(verify_run(self.run_dir).assets['map_image'], png)
        hashes = read_json(self.run_dir / 'manifest.json')['inputs_sha256']
        self.assertIn('map_image', hashes)
        self.assertNotIn('map_pgm', hashes)

    def test_yaml_image_mismatch_and_non_opaque_or_colored_png_are_rejected(self):
        png = self.work / 'map.png'
        yaml = self.work / 'map.yaml'
        yaml.write_text((FIXTURES / 'map.yaml').read_text().replace('map.pgm', 'map.png'))
        for pixel in ((127, 127, 127, 200), (127, 128, 127, 255)):
            with self.subTest(pixel=pixel):
                Image.new('RGBA', (1, 1), pixel).save(png)
                with self.assertRaisesRegex(ValueError, 'opaque and grayscale'):
                    load_grid(yaml, png)
        with self.assertRaisesRegex(ValueError, 'configured image differ'):
            load_grid(yaml, FIXTURES / 'map.pgm')


class RvizProfile(unittest.TestCase):
    def test_observation_profile_uses_shared_map_and_namespaced_topics(self):
        package = ROOT / 'ros2_ws/src/mrp_bringup'
        profile = (package / 'rviz/single_course.rviz').read_text()
        self.assertIn('Fixed Frame: map', profile)
        for topic in ('/map', 'scan', 'planning_scan', 'plan', 'local_costmap/costmap', 'local_costmap/published_footprint'):
            self.assertIn(f'Value: {topic}\n', profile)
        for unimplemented in ('SetInitialPose', 'GoalTool', 'SetGoal', 'RobotModel', 'particlecloud'):
            self.assertNotIn(unimplemented, profile)
        self.assertIn('rviz/single_course.rviz', (package / 'setup.py').read_text())
        launch = (package / 'launch/single_course.launch.py').read_text()
        self.assertIn("DeclareLaunchArgument('rviz', default_value='true'", launch)
        self.assertIn("namespace=case.robot", launch)
        self.assertIn("('/tf_static', 'tf_static')", launch)
