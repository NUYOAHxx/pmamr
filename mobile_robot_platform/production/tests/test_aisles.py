"""P2 regression: corridor discovery, rotated traffic and bounded retreats."""
from copy import deepcopy
from hashlib import sha256
from importlib.util import find_spec
from math import cos, pi, radians, sin
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase, skipUnless

from test_production import Files, ROOT
from vehicle_core.aisles import analyze, detect, preview
from vehicle_core.course import Grid, digest, load_case, read_json, write_json
from vehicle_core.fleet import load_fleet, prepare_fleet
from vehicle_core.heights import binding
from vehicle_core.mission import advance, prepare_mission, verify_leg
from vehicle_core.model import MODEL, STOP, Pose, Twist
from vehicle_core.protocol import NANO
from vehicle_core.recovery import Retreat, validate_bays
from vehicle_core.traffic import overlap, validate_zones, yield_set, zone_box, zone_holds


RES = .05
GAPS = {'static': .01, 'vehicle': .05}


def band(width_px=16):
    width, height = 100, 100
    cells = bytearray([101]) * (width * height)
    for y in range(30, 30 + width_px):
        for x in range(10, 90):
            cells[y * width + x] = 1
    return Grid(width, height, RES, [0, 0, 0], bytes(cells))


def slanted():
    width = height = 90
    cells = bytearray([101]) * (width * height)
    angle, cx, cy = radians(20), 2.25, 2.25
    c, s = cos(angle), sin(angle)
    for y in range(height):
        for x in range(width):
            dx = (x + .5) * RES - cx
            dy = (y + .5) * RES - cy
            if abs(dx * c + dy * s) < 1.2 and abs(-dx * s + dy * c) < .35:
                cells[y * width + x] = 1
    return Grid(width, height, RES, [0, 0, 0], bytes(cells))


def junction():
    width = height = 100
    cells = bytearray([101]) * (width * height)
    def free(x0, y0, x1, y1):
        for y in range(y0, y1):
            for x in range(x0, x1):
                cells[y * width + x] = 1
    free(40, 40, 70, 70)
    free(10, 47, 40, 62)
    free(47, 10, 62, 40)
    return Grid(width, height, RES, [0, 0, 0], bytes(cells))


def corridor_cells(hall=False):
    width, height = 140, 100
    cells = bytearray([101]) * (width * height)
    for y in range(40, 56):
        for x in range(10, 105 if hall else 130):
            cells[y * width + x] = 1
    if hall:
        for y in range(10, 90):
            for x in range(104, 135):
                cells[y * width + x] = 1
    return width, height, cells


class Detection(TestCase):
    def test_horizontal_vertical_slanted_and_junction(self):
        horizontal = detect(band(), [MODEL], GAPS)
        self.assertEqual(list(horizontal), ['auto_lane_1'])
        lane = horizontal['auto_lane_1']
        center, half_x, half_y = zone_box(lane)
        self.assertAlmostEqual(center.yaw, 0.)
        self.assertAlmostEqual(center.y, 1.9, places=3)
        self.assertAlmostEqual(2 * half_y, .8, places=3)
        self.assertGreater(half_x, 1.5)

        width, height = 100, 100
        cells = bytearray([101]) * (width * height)
        for y in range(10, 90):
            for x in range(30, 46):
                cells[y * width + x] = 1
        vertical = detect(Grid(width, height, RES, [0, 0, 0], bytes(cells)), [MODEL], GAPS)
        center, half_x, half_y = zone_box(vertical['auto_lane_1'])
        self.assertAlmostEqual(abs(center.yaw), pi / 2, places=4)
        self.assertAlmostEqual(2 * half_y, .8, places=3)
        self.assertGreater(half_x, 1.5)

        slant = detect(slanted(), [MODEL], GAPS)['auto_lane_1']
        delta = (slant['heading_rad'] - radians(20) + pi) % (2 * pi) - pi
        self.assertLess(abs(delta), .03)
        self.assertAlmostEqual(2 * zone_box(slant)[2], .7, delta=.05)

        crossing = detect(junction(), [MODEL], GAPS)
        kinds = sorted(zone['kind'] for zone in crossing.values())
        self.assertEqual(kinds, ['junction', 'lane_x', 'lane_x'])
        pivots = [zone for zone in crossing.values() if zone['kind'] == 'junction']
        self.assertEqual(len(pivots), 1)
        point = zone_box(pivots[0])[0]
        self.assertTrue(2. < point.x < 3.5 and 2. < point.y < 3.5)

    def test_passability_gaps_and_unknown_cells(self):
        self.assertFalse(detect(band(9), [MODEL], GAPS))
        self.assertFalse(detect(band(28), [MODEL], GAPS))
        self.assertIn('auto_lane_1', detect(band(16), [MODEL], GAPS))
        self.assertFalse(detect(band(16), [MODEL], {'static': .20, 'vehicle': .05}))
        grid = band(16)
        cells = bytearray(grid.data)
        for y in range(30):
            for x in range(grid.width):
                cells[y * grid.width + x] = 0
        unknown = Grid(grid.width, grid.height, grid.resolution, grid.origin, bytes(cells))
        self.assertFalse(detect(unknown, [MODEL], GAPS))

    @skipUnless(find_spec('PIL'), 'FAB map is PNG')
    def test_bundled_fab_finds_three_service_lanes(self):
        case = load_case(ROOT / 'scenes/FAB/course.json')
        result = analyze(case.grid, {'robot01': case.model}, case.settings['clearance_m'], {})
        lanes = [zone for zone in result['zones'].values() if zone['kind'] == 'lane_x']
        self.assertEqual(len(lanes), 3)
        self.assertGreaterEqual(len(result['suggested_pullouts']['robot01']), 6)

    def test_manual_zones_keep_names_and_precedence(self):
        width, height, cells = corridor_cells(hall=True)
        grid = Grid(width, height, RES, [0, 0, 0], bytes(cells))
        manual = {'auto_lane_1': {'kind': 'lane_x', 'bounds': [.5, 2.0, 5.2, 2.8]}}
        result = analyze(grid, {'robot01': MODEL}, GAPS, manual)
        self.assertEqual(result['zones'], manual)
        disjoint = {'auto_lane_1': {'kind': 'lane_x', 'bounds': [100., 100., 101., 101.]}}
        renamed = analyze(grid, {'robot01': MODEL}, GAPS, disjoint)['zones']
        self.assertEqual(renamed['auto_lane_1'], disjoint['auto_lane_1'])
        self.assertIn('auto_lane_1_2', renamed)
        with self.assertRaisesRegex(ValueError, 'zone angle'):
            analyze(grid, {'robot01': MODEL}, GAPS,
                    {'bad': {'kind': 'lane_x', 'bounds': [0., 0., 1., 1.], 'heading_rad': pi + .01}})

    def test_candidates_are_outside_zones_and_free(self):
        width, height, cells = corridor_cells(hall=True)
        grid = Grid(width, height, RES, [0, 0, 0], bytes(cells))
        result = analyze(grid, {'robot01': MODEL}, GAPS, {})
        poses = result['suggested_pullouts']['robot01']
        self.assertGreaterEqual(len(poses), 2)
        for x, y, yaw in poses:
            goal = Pose(x, y, yaw)
            self.assertTrue(grid.footprint_free(goal, MODEL, GAPS['static'] + .02))
            box = MODEL.envelope_pose(MODEL.base(goal))
            self.assertFalse(any(overlap(box, zone_box(zone), GAPS['vehicle'])
                                 for zone in result['zones'].values()))


class PreviewFiles(Files):
    def setUp(self):
        super().setUp()
        self.settings = self.corridor_course(hall=True)

    def corridor_course(self, hall):
        width, height, cells = corridor_cells(hall)
        raster = bytes(255 if value == 1 else 0
                       for row in reversed(range(height))
                       for value in cells[row * width:(row + 1) * width])
        (self.work / 'corridor.pgm').write_bytes(b'P5\n%d %d\n255\n' % (width, height) + raster)
        (self.work / 'corridor.yaml').write_text(
            'image: corridor.pgm\nmode: trinary\nresolution: 0.05\norigin: [0, 0, 0]\n'
            'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
        settings = deepcopy(self.settings)
        settings.pop('map_image', None)
        settings.update(
            map_yaml='corridor.yaml', map_pgm='corridor.pgm',
            clearance_m={'static': .01, 'vehicle': .05},
            start_center_map=[1., 2.4, 0.], goal_center_map=[4., 2.4, 0.],
            registration_anchors=[
                {'prim': '/Calibration/A', 'map_xy': [1., 2.4]},
                {'prim': '/Calibration/B', 'map_xy': [4., 2.4]},
                {'prim': '/Calibration/C', 'map_xy': [1., .5]},
            ])
        settings['coverage']['overlap_probes'] = [
            {'map_xyz': [1., 2.4, .35], 'half_extents_m': [.05, .05, .05],
             'expected_obstacle_root': None},
            {'map_xyz': [.1, .1, .35], 'half_extents_m': [.05, .05, .05],
             'expected_obstacle_root': '/World/Wall'},
        ]
        settings['coverage']['ray_probe'] = dict(
            map_xy=[1., 2.4], map_yaw=0., hit_distance_m=[.1, 5.],
            expected_obstacle_root='/World/Wall')
        write_json(self.course, settings)
        return settings

    def test_preview_fleet_and_prepared_mission_shapes(self):
        map_before = digest(self.work / 'corridor.pgm')
        yaml_before = digest(self.work / 'corridor.yaml')
        robots = [
            {'robot': 'robot01', 'vehicle': {'model': 'differential'}},
            {'robot': 'robot02', 'vehicle': {'model': 'mecanum'}},
        ]
        fleet = dict(course=self.course.name, robots=robots, zones={})
        write_json(self.work / 'fleet.json', fleet)
        out = self.work / 'traffic'
        result = preview(self.work / 'fleet.json', out)
        self.assertIn('auto_lane_1', result['zones'])
        self.assertEqual(read_json(out / 'traffic.json'), result)
        self.assertIn('<svg', (out / 'traffic.svg').read_text())
        self.assertEqual((digest(self.work / 'corridor.pgm'),
                          digest(self.work / 'corridor.yaml')), (map_before, yaml_before))
        prepared = dict(course=self.course.name,
                        robots={row['robot']: row for row in robots}, zones={})
        write_json(self.work / 'mission-state.json', prepared)
        second = self.work / 'traffic-mission'
        self.assertIn('auto_lane_1', preview(self.work / 'mission-state.json', second)['zones'])
        duplicate = dict(fleet, robots=[robots[0], robots[0]])
        write_json(self.work / 'duplicate.json', duplicate)
        untouched = self.work / 'duplicate-out'
        with self.assertRaisesRegex(ValueError, 'duplicate robot'):
            preview(self.work / 'duplicate.json', untouched)
        self.assertFalse(untouched.exists())
        with self.assertRaises(FileExistsError):
            preview(self.work / 'fleet.json', out)

    def test_fleet_and_mission_propagate_auto_zones_and_height_digest(self):
        settings = self.settings
        profile = dict(schema=1, binding=binding(settings),
                       dependencies={str(Path(settings['usd'])): digest(Path(settings['usd']))},
                       boxes={'/World/Wall': [10., 10., 10., 11., 11., 11.]})
        write_json(self.work / 'height.json', profile)
        settings['height_profile'] = 'height.json'
        write_json(self.course, settings)
        map_before = digest(self.work / 'corridor.pgm')
        fleet = {
            'auto_zones': True, 'course': self.course.name, 'zones': {},
            'robots': [
                {'robot': 'robot01', 'vehicle': {'model': 'differential'},
                 'start_center_map': [1., 2.4, 0.]},
                {'robot': 'robot02', 'vehicle': {'model': 'differential'},
                 'start_center_map': [2.5, 2.4, 0.]},
            ],
            'tasks': [
                {'id': 'a', 'goal_center_map': [4., 2.4, 0.], 'priority': 2,
                 'eligible': ['robot01'], 'resources': []},
                {'id': 'b', 'goal_center_map': [5.5, 2.4, 0.], 'priority': 1,
                 'eligible': ['robot02'], 'resources': []},
            ],
        }
        config = self.work / 'fleet-run.json'
        write_json(config, fleet)
        prepare_fleet(config, self.run_dir)
        traffic = read_json(self.run_dir / 'traffic.json')
        self.assertIn('auto_lane_1', traffic['zones'])
        self.assertTrue((self.run_dir / 'traffic.svg').is_file())
        cases = load_fleet(self.run_dir)
        for case in cases.values():
            self.assertEqual(case.settings['fleet']['zones'], traffic['zones'])
            self.assertIn('height_profile', read_json(self.run_dir / case.robot / 'manifest.json')['inputs_sha256'])
        self.assertEqual(digest(self.work / 'corridor.pgm'), map_before)
        bad = dict(fleet, auto_zones='yes')
        write_json(config, bad)
        rejected = self.work / 'rejected'
        with self.assertRaisesRegex(ValueError, 'auto_zones'):
            prepare_fleet(config, rejected)
        self.assertFalse(rejected.exists())

        mission = dict(fleet, pullouts={})
        mission['robots'] = deepcopy(fleet['robots'])
        mission_config = self.work / 'mission-run.json'
        write_json(mission_config, mission)
        scratch = TemporaryDirectory(dir='/tmp')
        self.addCleanup(scratch.cleanup)
        root = Path(scratch.name) / 'm'
        prepare_mission(mission_config, root)
        leg = root / 'leg0001'
        self.assertTrue(read_json(root / 'mission.json')['auto_zones'])
        self.assertTrue(read_json(root / 'leg0001.json')['auto_zones'])
        analysis = read_json(leg / 'traffic.json')
        cases = load_fleet(leg)
        self.assertEqual(cases['robot01'].settings['fleet']['zones'], analysis['zones'])
        state = read_json(root / 'mission.json')
        self.assertEqual(state['assets'][str((self.work / 'height.json').resolve())],
                         digest(self.work / 'height.json'))
        verify_leg(root, state)
        damaged = dict(analysis, zones={})
        write_json(leg / 'traffic.json', damaged)
        with self.assertRaisesRegex(ValueError, 'traffic analysis'):
            verify_leg(root, state)
        write_json(leg / 'traffic.json', analysis)
        changed = deepcopy(profile)
        changed['boxes']['/World/Wall'][0] = 10.5
        write_json(self.work / 'height.json', changed)
        with self.assertRaisesRegex(ValueError, 'mission scene or map changed'):
            advance(root, state)

    def test_fleet_analysis_uses_planning_overlay(self):
        settings = self.settings
        settings['map_from_world'] = [0., 0., 0.]
        profile = dict(schema=1, binding=binding(settings),
                       dependencies={str(Path(settings['usd'])): digest(Path(settings['usd']))},
                       boxes={'/World/Wall': [3.2, 2.0, .2, 3.3, 2.8, .6]})
        write_json(self.work / 'height.json', profile)
        settings['height_profile'] = 'height.json'
        write_json(self.course, settings)
        fleet = {
            'auto_zones': True, 'course': self.course.name, 'zones': {},
            'robots': [
                {'robot': 'robot01', 'vehicle': {'model': 'differential'},
                 'start_center_map': [1., 2.4, 0.]},
                {'robot': 'robot02', 'vehicle': {'model': 'differential'},
                 'start_center_map': [2.5, 2.4, 0.]},
            ],
            'tasks': [
                {'id': 'a', 'goal_center_map': [4., 2.4, 0.], 'priority': 2,
                 'eligible': ['robot01'], 'resources': []},
                {'id': 'b', 'goal_center_map': [5.5, 2.4, 0.], 'priority': 1,
                 'eligible': ['robot02'], 'resources': []},
            ],
        }
        config = self.work / 'overlay.json'
        write_json(config, fleet)
        prepare_fleet(config, self.run_dir)
        case = load_fleet(self.run_dir)['robot01']
        analysis = read_json(self.run_dir / 'traffic.json')
        self.assertEqual(analysis['grid_sha256'], sha256(case.planning_grid.data).hexdigest())
        self.assertNotEqual(analysis['grid_sha256'], sha256(case.grid.data).hexdigest())


class TrafficZones(TestCase):
    def test_rotated_zone_direction_and_junction_lock(self):
        zone = {'tilted': {'kind': 'lane_x', 'heading_rad': pi / 2,
                           'bounds': [-3., -.4, 3., .4]}}
        inside = ('a', (MODEL, Pose(0., 0., pi / 2), Twist(.4, 0.)))
        same = ('b', (MODEL, Pose(0., -3.5, pi / 2), Twist(.4, 0.)))
        opposite = ('b', (MODEL, Pose(0., 3.5, -pi / 2), Twist(.4, 0.)))
        self.assertFalse(zone_holds(zone, dict([inside, same]), ['a', 'b']))
        self.assertEqual(yield_set(dict([inside, opposite]), ['a', 'b'], zone), {'b'})
        crossing = {'junction': {'kind': 'junction', 'bounds': [-2., -.5, 2., .5]}}
        follower = ('b', (MODEL, Pose(-2.7, 0., 0.), Twist(.4, 0.)))
        self.assertEqual(zone_holds(crossing, dict([inside, follower]), ['a', 'b']), {'b'})

    def test_zone_angle_validation(self):
        for angle in (pi + .01, -pi - .01, float('nan'), float('inf'), True, '0'):
            with self.subTest(angle=angle):
                with self.assertRaises(ValueError):
                    validate_zones({'bad': {'kind': 'lane_x', 'bounds': [0., 0., 1., 1.],
                                            'heading_rad': angle}}, {})


class Retreats(TestCase):
    def channel(self, goal):
        return SimpleNamespace(
            control=SimpleNamespace(phase='nav', refuge=None, resumed=None),
            model=MODEL, alignment=None, actual=SimpleNamespace(twist=STOP),
            scene=SimpleNamespace(case=SimpleNamespace(goal=Pose(*goal))))

    def setUp(self):
        self.zone = {'lane': {'kind': 'lane_x', 'bounds': [-2., -.6, 2., .6]}}
        self.channels = {'a': self.channel((3., 0., 0.)), 'b': self.channel((-3., 0., 0.))}
        self.states = {'a': (MODEL, Pose(-.8, 0., 0.), STOP),
                       'b': (MODEL, Pose(.8, 0., 0.), STOP)}

    def run_retreat(self, bays, zones, seconds=(0., 4.), waiting=None):
        recovery = Retreat(bays, zones)
        waiting = set() if waiting is None else waiting
        for stamp in seconds:
            recovery.update(int(stamp * NANO), self.channels, self.states, ['a', 'b'], waiting, .05)
        return recovery, waiting

    def test_opposing_zero_speed_vehicles_in_lane_use_reviewed_bay(self):
        recovery, waiting = self.run_retreat({'b': [[.8, 1., 0.]]}, self.zone)
        self.assertEqual(recovery.active['owner'], 'b')
        self.assertEqual(recovery.active['winner'], 'a')
        self.assertEqual(recovery.active['state'], 'retreat')
        self.assertIn('a', waiting)

    def test_requires_shared_lane_opposing_goals_and_free_approved_bay(self):
        empty, _ = self.run_retreat({'b': [[.8, 1., 0.]]}, {})
        self.assertIsNone(empty.active)
        same = {'a': self.channel((3., 0., 0.)), 'b': self.channel((3., 0., 0.))}
        self.channels = same
        recovery, _ = self.run_retreat({'b': [[.8, 1., 0.]]}, self.zone)
        self.assertIsNone(recovery.active)
        self.channels = {'a': self.channel((3., 0., 0.)), 'b': self.channel((.8, 0., 0.))}
        recovery, _ = self.run_retreat({'b': [[.8, 1., 0.]]}, self.zone)
        self.assertIsNone(recovery.active)
        self.channels = {'a': self.channel((3., 0., 0.)), 'b': self.channel((-3., 0., 0.))}
        recovery, _ = self.run_retreat({'b': []}, self.zone)
        self.assertIsNone(recovery.active)
        self.states['parked'] = MODEL, Pose(.8, 1., 0.), STOP
        recovery, _ = self.run_retreat({'b': [[.8, 1., 0.]]}, self.zone)
        self.assertIsNone(recovery.active)

    def test_validate_bays_uses_height_overlay(self):
        zone = {'robot01': [[1., 2.4, 0.]]}
        blocked = Grid(140, 100, RES, [0, 0, 0], bytes([101]) * (140 * 100))
        free = Grid(140, 100, RES, [0, 0, 0], bytes([1]) * (140 * 100))
        settings = {'clearance_m': dict(GAPS)}
        case = SimpleNamespace(model=MODEL, grid=free, planning_grid=blocked, settings=settings)
        with self.assertRaisesRegex(ValueError, 'pullout footprint'):
            validate_bays(zone, {'robot01': case})
        validate_bays(zone, {'robot01': SimpleNamespace(
            model=MODEL, grid=free, planning_grid=free, settings=settings)})
