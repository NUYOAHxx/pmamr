"""Formal inputs, static occupancy map and case preparation."""
import argparse
from dataclasses import dataclass
from hashlib import sha256
from itertools import combinations
import json
from math import cos, hypot, isfinite, pi, sin
import os
from pathlib import Path
import re
import shlex

from vehicle_core.model import MODEL, Pose, Vehicle, load_model


REFERENCE = 'Isaac Sim 5.1.0 / ROS 2 Jazzy'
CASE_NAME = 'case.json'
PARAMS_NAME = 'nav2.yaml'
TREE_NAME = 'replan.xml'
EVIDENCE_SCHEMA = 3
DT = 1 / 60
FEEDBACK_TIMEOUT = 0.75
COMMAND_TIMEOUT = 0.5
SETTLED_SECONDS = 0.5
FINE_CAPTURE_M = 0.20


def require(condition, message):
    if not condition:
        raise ValueError(message)


def digest(path):
    with path.open('rb') as stream:
        result = sha256()
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            result.update(block)
        return result.hexdigest()


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def write_json(path, value):
    write_text(path, json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + '\n')


def write_text(path, contents):
    draft = path.with_suffix(path.suffix + '.tmp')
    draft.write_text(contents, encoding='utf-8')
    draft.replace(path)


def finite(value, name):
    require(type(value) in (float, int) and isfinite(value), f'{name} must be a finite number')
    return float(value)


def vector(value, size, name):
    require(isinstance(value, list) and len(value) == size, f'{name} needs {size} coordinates')
    return [finite(item, name) for item in value]


def names(value, name):
    require(isinstance(value, list) and value, f'{name} must have paths')
    result = [prim_path(path) for path in value]
    require(len(set(result)) == len(result), f'{name} paths must be unique')
    return result


def prim_path(value):
    require(isinstance(value, str) and re.fullmatch(r'(?:/[A-Za-z_][A-Za-z_0-9]*)+', value),
            f'invalid absolute USD prim path: {value!r}')
    return value


def asset(base, value, extensions):
    require(isinstance(value, str) and value.strip(), f'provide a local {extensions} file')
    path = (base / value).resolve(strict=True)
    require(path.is_file() and path.suffix.lower() in extensions, f'invalid asset: {path}')
    return path


def under(path, root):
    return path == root or path.startswith(root + '/')


def map_yaml(path):
    """ROS map_io's flat trinary YAML schema. Quoted relative filenames are supported."""
    text = path.read_text(encoding='utf-8-sig')
    if text.lstrip().startswith('{'):
        return json.loads(text)
    values = {}
    for line in text.splitlines():
        if line.strip() in ('---', '...'):
            continue
        lexer = shlex.shlex(line, posix=True)
        lexer.whitespace_split = True
        tokens = list(lexer)
        if not tokens:
            continue
        key, sep, _ = line.partition(':')
        key = key.strip()
        require(sep and key not in values, f'invalid or duplicate map YAML field: {line}')
        item = line.partition(':')[2]
        lexer = shlex.shlex(item, posix=True)
        lexer.whitespace_split = True
        scalar = ' '.join(lexer)
        values[key] = scalar if key in ('image', 'mode') else json.loads(scalar)
    return values


def read_pgm(path):
    data = path.read_bytes()
    tokens = re.compile(rb'(?:\s+|#[^\r\n]*)*([^\s#]+)')
    offset = 0

    def token():
        nonlocal offset
        match = tokens.match(data, offset)
        require(match is not None, 'truncated PGM')
        offset = match.end()
        return match[1]

    magic = token()
    require(magic in (b'P2', b'P5'), 'map image needs an 8-bit P2 or P5 PGM')
    width, height, maximum = int(token()), int(token()), int(token())
    require(width > 0 and height > 0 and maximum == 255, 'invalid PGM dimensions or maximum (need 255)')
    if magic == b'P5':
        delimiter = data[offset:offset + 1]
        require(delimiter and delimiter.isspace(), 'PGM header needs a raster delimiter')
        pixels = data[offset + (2 if data[offset:offset + 2] == b'\r\n' else 1):]
    else:
        pixels = bytes(int(token()) for _ in range(width * height))
        require(tokens.match(data, offset) is None, 'extra PGM samples')
    require(len(pixels) == width * height, 'wrong number of PGM samples')
    return width, height, pixels


@dataclass(frozen=True)
class Grid:
    width: int
    height: int
    resolution: float
    origin: list
    data: bytes  # ROS -1/0/100, plus one to fit bytes.

    def at(self, x, y):
        if not (0 <= x < self.width and 0 <= y < self.height):
            return -1
        return self.data[y * self.width + x] - 1

    def coordinates(self, x, y):
        from math import floor
        return (floor((x - self.origin[0]) / self.resolution),
                floor((y - self.origin[1]) / self.resolution))

    def footprint_free(self, center, model=MODEL, margin=0.):
        # Separating axis test against occupied and unknown cells, with wheel/steer travel.
        center, a, b = model.envelope_pose(model.base(center))
        a, b = a + margin, b + margin
        r = self.resolution / 2
        c, s = cos(center.yaw), sin(center.yaw)
        extent_x, extent_y = a * abs(c) + b * abs(s), a * abs(s) + b * abs(c)
        lo = self.coordinates(center.x - extent_x, center.y - extent_y)
        hi = self.coordinates(center.x + extent_x, center.y + extent_y)
        for y in range(lo[1] - 1, hi[1] + 1):
            for x in range(lo[0] - 1, hi[0] + 1):
                if self.at(x, y) == 0:
                    continue
                dx = self.origin[0] + (x + 0.5) * self.resolution - center.x
                dy = self.origin[1] + (y + 0.5) * self.resolution - center.y
                projection = r * (abs(c) + abs(s))
                if (abs(dx) <= extent_x + r and abs(dy) <= extent_y + r
                        and abs(c * dx + s * dy) <= a + projection
                        and abs(-s * dx + c * dy) <= b + projection):
                    return False
        return True


def read_map_image(path):
    if path.suffix.lower() == '.pgm':
        return read_pgm(path)
    try:
        from PIL import Image, ImageChops
    except ImportError as exc:
        raise ValueError('PNG maps require Pillow in the Python environment; PGM needs no extra package') from exc
    with Image.open(path) as source:
        require(source.format == 'PNG' and not getattr(source, 'is_animated', False)
                and source.mode in ('L', 'LA', 'RGB', 'RGBA'), 'expected a static 8-bit grayscale PNG map')
        red, green, blue, alpha = source.convert('RGBA').split()
        require(alpha.getextrema() == (255, 255) and not ImageChops.difference(red, green).getbbox()
                and not ImageChops.difference(red, blue).getbbox(), 'PNG map must be opaque and grayscale')
        return source.width, source.height, red.tobytes()


def load_grid(yaml_file, image_file):
    params = map_yaml(yaml_file)
    require(asset(yaml_file.parent, params['image'], ('.png', '.pgm')) == image_file, 'map YAML and configured image differ')
    require(params.get('mode', 'trinary') == 'trinary', 'only trinary occupancy maps are supported')
    r = finite(params['resolution'], 'map resolution')
    origin = vector(params['origin'], 3, 'map origin')
    occupied = finite(params['occupied_thresh'], 'occupied threshold')
    free = finite(params['free_thresh'], 'free threshold')
    negate = params['negate']
    require(0 < r and origin[2] == 0 and 0 <= free < occupied <= 1 and negate in (0, 1),
            'invalid map resolution, thresholds, negate, or rotated ROS grid origin')
    width, height, pixels = read_map_image(image_file)
    # Nav2 map_io classifies trinary pixels with inclusive thresholds.
    def occupancy(pixel):
        p = (pixel if negate else 255 - pixel) / 255
        return 101 if p >= occupied else 1 if p <= free else 0

    cells = bytes(occupancy(pixel) for y in reversed(range(height)) for pixel in pixels[y * width:(y + 1) * width])
    return Grid(width, height, r, origin, cells)


@dataclass(frozen=True)
class Case:
    settings: dict
    assets: dict
    grid: Grid
    model: Vehicle

    @property
    def robot(self):
        return self.settings['robot']

    def frame(self, name):
        return f'{self.robot}/{name}'

    @property
    def map_from_world(self):
        return Pose(*self.settings['map_from_world'])

    @property
    def start(self):
        return Pose(*self.settings['start_center_map'])

    @property
    def staging(self):
        return Pose(*self.settings.get('fleet', {}).get('parking_center_map', self.settings['start_center_map']))

    @property
    def goal(self):
        return Pose(*self.settings['goal_center_map'])


CARTER_MAP_DIR = Path('jazzy_ws/src/navigation/carter_navigation/maps')
CARTER_MAP_NAME = 'carter_warehouse_navigation'
CARTER_MAP_HASHES = {
    'map_yaml': '6898496a872b7831a91e867eb08b67eda07bd91c6f2313053268d7a591e6fd70',
    'map_image': 'dd2f5e382a5f331866becaeaffb391a7e46b595873bf25c9cbb4e280ec261b8e',
}


def map_assets(settings, base):
    source = settings.get('map_source', 'site')
    require(source in ('site', 'carter_test'), 'expected site or carter_test map_source')
    image_keys = settings.keys() & {'map_image', 'map_pgm'}
    if source == 'carter_test':
        if settings.get('map_yaml') and settings.get('map_image') and not settings.get('map_pgm'):
            files = {key: asset(base, settings[key], (suffix,))
                     for key, suffix in (('map_yaml', '.yaml'), ('map_image', '.png'))}
            require(all(digest(files[key]) == expected for key, expected in CARTER_MAP_HASHES.items()),
                    'official Small Warehouse map differs from Isaac Sim 5.1.0')
            return files
        require(not settings.get('map_yaml') and not any(settings[key] for key in image_keys),
                'carter_test requires both paths or neither')
        checkout = Path(os.environ.get('ISAAC_ROS_WORKSPACES') or
                        Path(__file__).resolve().parents[2] / 'IsaacSim-ros_workspaces')
        folder = checkout / CARTER_MAP_DIR
        try:
            files = {key: asset(folder, CARTER_MAP_NAME + suffix, (suffix,))
                     for key, suffix in (('map_yaml', '.yaml'), ('map_image', '.png'))}
        except FileNotFoundError as exc:
            raise ValueError(f'official Small Warehouse map missing under {folder}; set ISAAC_ROS_WORKSPACES') from exc
        require(all(digest(files[key]) == expected for key, expected in CARTER_MAP_HASHES.items()),
                'official Small Warehouse map differs from Isaac Sim 5.1.0')
        return files
    require('map_yaml' in settings and len(image_keys) == 1,
            'site requires map_yaml and exactly one map_image (or legacy map_pgm)')
    image_key = next(iter(image_keys))
    return {'map_yaml': asset(base, settings['map_yaml'], ('.yaml', '.yml')),
            image_key: asset(base, settings[image_key], ('.pgm', '.png') if image_key == 'map_image' else ('.pgm',))}


def load_case(path, settings=None, *, grids=None):
    if settings is None:
        settings = read_json(path)
    require(settings['mode'] == 'production', 'formal inputs must explicitly set mode=production')
    robot = settings['robot']
    require(type(settings.setdefault('low_rtf', False)) is bool, 'low_rtf must be boolean')
    hold = finite(settings.get('reversal_confirm_s', 0.1), 'reversal_confirm_s')
    require(0 <= hold <= 0.2, 'reversal confirmation must be in [0, 0.2] seconds')
    settings['reversal_confirm_s'] = hold
    require(isinstance(robot, str) and re.fullmatch('[a-z][a-z0-9_]*', robot), 'invalid robot namespace')
    assets = {'usd': asset(path.parent, settings['usd'], ('.usd', '.usda', '.usdc'))}
    assets.update(map_assets(settings, path.parent))
    pair = (assets['map_yaml'], assets.get('map_image', assets.get('map_pgm')))
    if grids is None:
        grid = load_grid(*pair)
    else:
        if pair not in grids:
            grids[pair] = load_grid(*pair)
        grid = grids[pair]
    model = load_model(settings.get('vehicle'))
    if 'native_sensors' in settings:
        from isaac_runtime.sensors import validate
        validate(settings['native_sensors'])
    if model.name == 'carter':
        from vehicle_core.carter import asset_files
        spec = settings['vehicle']['official_asset']
        assets['carter_usd'] = asset_files(spec, path.parent, digest)
        spec['usd'] = str(assets['carter_usd'])
    for key in ('start_center_map', 'goal_center_map', 'map_from_world'):
        settings[key] = vector(settings[key], 3, key)
        require(abs(settings[key][2]) <= pi, f'{key} yaw must be in radians, within ±pi')
    start, goal = (Pose(*settings[key]) for key in ('start_center_map', 'goal_center_map'))
    if 'comparison' in settings:
        from vehicle_core.workbench import target_center
        target = settings['comparison']['target']
        require(max(abs(a-b) for a,b in zip(target_center(model, target),settings['goal_center_map'])) < 1e-9,
                'comparison target differs from frozen goal')
        if 'station_map' in target:
            require(target['machine_root'] in settings['coverage'].get('machine_roots', []),
                    'station machine is not audited')
    require(hypot(start.x - goal.x, start.y - goal.y) > FINE_CAPTURE_M, 'formal trial needs a navigation leg')
    gaps = settings.setdefault('clearance_m', {'static': .01, 'vehicle': .01})
    require(isinstance(gaps, dict) and set(gaps) == {'static', 'vehicle'}, 'expected static and vehicle clearance')
    for key in gaps:
        gaps[key] = finite(gaps[key], key)
    require(gaps['static'] >= 0 and gaps['vehicle'] >= .01, 'invalid obstacle clearance')
    require(all(grid.footprint_free(pose, model, gaps['static']) for pose in (start, goal)),
            'start/goal vehicle footprint is not map-free')
    group = settings.get('fleet', {})
    if 'shared_start' in group:
        slot = Pose(*vector(group['parking_center_map'], 3, 'parking position'))
        require(abs(slot.yaw) <= pi and group['shared_start']['center_map'] == settings['start_center_map']
                and grid.footprint_free(slot, model, gaps['static']), 'invalid shared start or parking footprint')
    else:
        require('parking_center_map' not in group, 'parking requires shared start')
    finite(settings['floor_z_m'], 'floor_z_m')
    trim = finite(settings.setdefault('floor_clearance_m', .01), 'floor_clearance_m')
    require(0 <= trim <= .02 and trim < min(model.height, model.scan_height),
            'floor_clearance_m must be 0–20 mm and below chassis top and laser')
    prim_path(settings['physics_scene_prim'])
    anchors = settings['registration_anchors']
    require(isinstance(anchors, list) and len(anchors) >= 3, 'provide at least three surveyed registration anchors')
    require(len({prim_path(a['prim']) for a in anchors}) == len(anchors), 'registration prims must be distinct')
    targets = [vector(anchor['map_xy'], 2, 'registration map point') for anchor in anchors]
    require(any(abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])) > 0.01
                for a, b, c in combinations(targets, 3)), 'registration anchors must span a non-collinear area')
    coverage = settings['coverage']
    require(isinstance(coverage['review'], str) and coverage['review'].strip(), 'static collision coverage review is required')
    floors = names(coverage['floor_colliders'], 'floor_colliders')
    obstacles = names(coverage['obstacle_roots'], 'obstacle_roots')
    distance = finite(settings.setdefault('measurement_range_m', 3.), 'measurement_range_m')
    require(.01 <= distance <= 100., 'measurement_range_m must be in [0.01, 100] m')
    if 'comparison' in settings and 'station_map' in settings['comparison']['target']:
        gap = settings['comparison']['target']['gap_mm']/1000.
        require(gaps['static'] < gap <= distance, 'station gap must exceed static clearance and fit measurement range')
    machines = coverage.get('machine_roots', [])
    require(isinstance(machines, list), 'machine_roots must be a list')
    if machines:
        machines = names(machines, 'machine_roots')
        require(all(any(under(root, group) for group in obstacles) for root in machines),
                'each machine must be in an audited obstacle group')
        require(not any(under(a, b) or under(b, a) for a, b in combinations(machines, 2)),
                'nested machine_roots are ambiguous')
    decorative = coverage['nonblocking_visual_roots']
    require(isinstance(decorative, list), 'nonblocking_visual_roots must be a list')
    if decorative:
        decorative = names(decorative, 'nonblocking_visual_roots')
    for a, b in combinations(floors + obstacles + decorative, 2):
        require(not under(a, b) and not under(b, a), f'overlapping coverage classifications: {a}, {b}')
    witnessed = set()
    clear = False
    for probe in coverage['overlap_probes']:
        xyz = vector(probe['map_xyz'], 3, 'overlap probe map x,y and absolute USD z')
        extents = vector(probe['half_extents_m'], 3, 'overlap probe half extents')
        require(min(extents) > 0 and xyz[2] - extents[2] > settings['floor_z_m'], 'invalid overlap probe geometry')
        expected = probe['expected_obstacle_root']
        if expected is None:
            require(grid.at(*grid.coordinates(*xyz[:2])) == 0, 'clear probe must lie in a free cell')
            clear = True
        else:
            require(expected in obstacles, 'overlap probe references an unknown obstacle root')
            require(grid.at(*grid.coordinates(*xyz[:2])) == 100, 'blocked probe must lie in an occupied cell')
            witnessed.add(expected)
    require(clear and witnessed == set(obstacles), 'need a clear overlap probe and a blocked probe per obstacle root')
    ray = coverage['ray_probe']
    vector(ray['map_xy'], 2, 'ray probe map x,y')
    yaw = finite(ray['map_yaw'], 'ray probe map yaw')
    limit = vector(ray['hit_distance_m'], 2, 'ray probe hit-distance interval')
    require(abs(yaw) <= pi and 0 < limit[0] <= limit[1] <= 12, 'invalid ray probe yaw or distance interval')
    require(ray['expected_obstacle_root'] in obstacles, 'ray probe references an unknown obstacle root')
    case = Case(settings, assets, grid, model)
    if 'parked' in settings:
        from vehicle_core.traffic import validate_parking
        require(isinstance(settings['parked'], list), 'parked must be a list')
        validate_parking(case)
    return case


def prepare(case_path, run_dir, settings=None):
    freeze(load_case(case_path, settings), run_dir)


def freeze(case, run_dir, hashes=None):
    from vehicle_core.nav_config import nav_parameters, navigation_selection, parameter_yaml
    case.settings['navigation'] = navigation_selection(case.settings, case.model)
    params = parameter_yaml(nav_parameters(case))
    tree = (Path(__file__).resolve().parents[1] / 'configs' / 'nav2' / TREE_NAME).read_text()
    require(len(str(run_dir / 'io.sock').encode()) < 100, 'choose a shorter absolute run path for the Unix socket')
    if hashes is None:
        hashes = {}
    for path in case.assets.values():
        if path not in hashes:
            hashes[path] = digest(path)
    assets = {name: hashes[path] for name,path in case.assets.items()}
    case.settings.update({name: str(path) for name, path in case.assets.items()})
    case.settings['vehicle_model'] = case.model.snapshot()
    run_dir.mkdir(mode=0o700)
    write_json(run_dir / CASE_NAME, case.settings)
    write_text(run_dir / PARAMS_NAME, params)
    write_text(run_dir / TREE_NAME, tree)
    write_json(run_dir / 'manifest.json', {
        'reference': REFERENCE, 'evidence_schema': EVIDENCE_SCHEMA,
        'inputs_sha256': assets, 'case_sha256': digest(run_dir / CASE_NAME),
        'tree_sha256': digest(run_dir / TREE_NAME),
        'nav2_sha256': digest(run_dir / PARAMS_NAME), 'map_data_sha256': sha256(case.grid.data).hexdigest(),
    })


def verify_run(run_dir, verify_assets=True):
    manifest = read_json(run_dir / 'manifest.json')
    require(manifest['reference'] == REFERENCE, 'run is for the wrong runtime versions')
    schema = manifest.get('evidence_schema')
    require(schema == EVIDENCE_SCHEMA or (not verify_assets and schema == 2 and 'tree_sha256' not in manifest),
            'unsupported evidence schema; prepare a new run')
    if schema == EVIDENCE_SCHEMA:
        require(manifest['tree_sha256'] == digest(run_dir / TREE_NAME), 'replanning tree snapshot changed')
    require(manifest['case_sha256'] == digest(run_dir / CASE_NAME), 'case snapshot changed')
    require(manifest['nav2_sha256'] == digest(run_dir / PARAMS_NAME), 'Nav2 parameter snapshot changed')
    if not verify_assets:
        return manifest
    case = load_case(run_dir / CASE_NAME)
    require(manifest['map_data_sha256'] == sha256(case.grid.data).hexdigest(), 'prepared map grid changed')
    require(case.settings['vehicle_model'] == case.model.snapshot(), 'executable vehicle model differs from the prepared snapshot')
    require(manifest['inputs_sha256'] == {name: digest(path) for name, path in case.assets.items()}, 'input files changed')
    return case


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case', type=Path, required=True)
    parser.add_argument('--run', type=Path, required=True)
    args = parser.parse_args()
    try:
        prepare(args.case.resolve(), args.run.resolve())
    except (OSError, KeyError, TypeError, ValueError) as exc:
        parser.exit(2, f'Formal inputs rejected: {exc}\n')


if __name__ == '__main__':
    main()
