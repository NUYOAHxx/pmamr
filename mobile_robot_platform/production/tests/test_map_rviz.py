import unittest

from test_production import Files, FIXTURES, ROOT
from vehicle_core.course import load_grid, prepare, read_json, read_pgm, verify_run, write_json

try:
    from PIL import Image
except ImportError:
    Image = None


@unittest.skipIf(Image is None, 'PNG suite requires Pillow (optional for PGM)')
class PngOccupancyMap(Files):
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
        for topic in ('/map', 'scan', 'plan', 'local_costmap/costmap', 'local_costmap/published_footprint'):
            self.assertIn(f'Value: {topic}\n', profile)
        for unimplemented in ('SetInitialPose', 'GoalTool', 'SetGoal', 'RobotModel', 'particlecloud'):
            self.assertNotIn(unimplemented, profile)
        self.assertIn('rviz/single_course.rviz', (package / 'setup.py').read_text())
        launch = (package / 'launch/single_course.launch.py').read_text()
        self.assertIn("DeclareLaunchArgument('rviz', default_value='false'", launch)
        self.assertIn("namespace=case.robot", launch)
        self.assertIn("('/tf_static', 'tf_static')", launch)
