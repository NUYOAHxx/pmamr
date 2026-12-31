"""Formal inputs, static occupancy map and case preparation."""
import argparse
from dataclasses import dataclass
from hashlib import sha256
from itertools import combinations
import json
from math import cos, hypot, isfinite, pi, sin, sqrt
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
SITE_HEARTBEAT_S = .250
COMMAND_TIMEOUT = 0.5
SETTLED_SECONDS = 0.5
from vehicle_core.nav_config import CAPTURE_M as FINE_CAPTURE_M
SITE = Path(__file__).resolve().parents[1] / 'configs/fab-site.course.json'
SITE_MIN_STATIC_M = .100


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


def turn_space(grid, base, radius):
    """Require the full swept disk about base_link, including closed cell edges."""
    from math import floor
    r = grid.resolution
    x, y = base.x - grid.origin[0], base.y - grid.origin[1]
    radius += 1e-9
    if min(x, y, grid.width*r-x, grid.height*r-y) <= radius:
        return False
    for j in range(floor((y-radius)/r), floor((y+radius)/r)+1):
        dy = max(j*r-y, y-(j+1)*r, 0.)
        half = sqrt(max(0., radius*radius-dy*dy))
        lo, hi = floor((x-half)/r), floor((x+half)/r)
        if grid.data[j*grid.width+lo:j*grid.width+hi+1].count(1) != hi-lo+1:
            return False
    return True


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

    def available_margin(self, center, model, limit):
        """Lower bound capped at limit. None means even the bare footprint conflicts."""
        if not self.footprint_free(center, model):
            return None
        if self.footprint_free(center, model, limit):
            return limit
        lo, hi = 0., limit
        for _ in range(16):
            mid = (lo+hi)/2
            if self.footprint_free(center, model, mid):
                lo = mid
            else:
                hi = mid
        return lo

    def footprint_free(self, center, model=MODEL, margin=0., *, longitudinal=0., lateral=0.):
        # Separating axis test against occupied and unknown cells, with wheel/steer travel.
        center, a, b = model.envelope_pose(model.base(center))
        # Closed safety boundary. Guard against rounding on cell edges.
        if margin > 0:
            margin += 1e-9
        a, b = a + margin, b + margin
        r = self.resolution / 2
        c, s = cos(center.yaw), sin(center.yaw)
        # Minkowski sum of the vehicle box and a signed half-segment.
        tx, ty = c*longitudinal-s*lateral, s*longitudinal+c*lateral
        extent_x = a*abs(c) + b*abs(s) + abs(tx)
        extent_y = a*abs(s) + b*abs(c) + abs(ty)
        normal_limit = a*abs(lateral) + b*abs(longitudinal) + r*(abs(tx)+abs(ty))
        lo = self.coordinates(center.x - extent_x, center.y - extent_y)
        hi = self.coordinates(center.x + extent_x, center.y + extent_y)
        for y in range(lo[1] - 1, hi[1] + 1):
            if 0 <= y < self.height and 0 < lo[0] and hi[0] < self.width:
                row = self.data[y*self.width+lo[0]-1:y*self.width+hi[0]+1]
                if row.count(1) == len(row):
                    continue
            for x in range(lo[0] - 1, hi[0] + 1):
                if self.at(x, y) == 0:
                    continue
                dx = self.origin[0] + (x + 0.5) * self.resolution - center.x
                dy = self.origin[1] + (y + 0.5) * self.resolution - center.y
                projection = r * (abs(c) + abs(s))
                if (abs(dx) <= extent_x + r and abs(dy) <= extent_y + r
                        and abs(c * dx + s * dy) <= a + abs(longitudinal) + projection
                        and abs(-s * dx + c * dy) <= b + abs(lateral) + projection
                        and (not lateral or abs(tx*dy-ty*dx) <= normal_limit)):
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

    # Classify each possible grayscale value once. Reverse image rows, not pixels within a row.
    table = bytes(map(occupancy, range(256)))
    cells = b''.join(pixels[y*width:(y+1)*width].translate(table) for y in reversed(range(height)))
    return Grid(width, height, r, origin, cells)


@dataclass(frozen=True)
class Case:
    settings: dict
    assets: dict
    grid: Grid
    model: Vehicle
    overlay: Grid = None

    @property
    def planning_grid(self):
        return self.overlay or self.grid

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
    def entry_distance(self):
        comp = self.settings.get('comparison',{})
        return comp.get('entry_plan',{}).get('back_m',comp.get('entry_distance_m',0.))

    @property
    def entry_lateral(self):
        return self.settings.get('comparison',{}).get('entry_plan',{}).get('lateral_m',0.)

    @property
    def entry_slope(self):
        return -self.entry_lateral/self.entry_distance if self.entry_distance else 0.

    @property
    def turn(self):
        return self.settings.get('comparison',{}).get('entry_plan',{}).get('turn_rad',0.)

    @property
    def nav_goal(self):
        from vehicle_core.slot import entry
        return entry(self.goal,self.entry_distance,self.entry_lateral) if self.entry_distance else self.goal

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


def supplier_file(spec):
    require(isinstance(spec, dict) and set(spec) in ({"path","sha256","rotation"},{"path","sha256","rotation","joints","body"})
            and isinstance(spec["path"], str) and type(spec["rotation"]) is int
            and spec["rotation"] in (0, 90, 180, 270), "厂商模型配置无效")
    path = Path(spec["path"])
    require(path.is_absolute() and path.suffix.lower() in {".usd", ".usda", ".usdc", ".usdz", ".urdf"}
            and not path.is_symlink() and path.is_file() and digest(path) == spec["sha256"],
            f"厂商模型已变更或缺失，请重新准备试验 · {path.name}")
    return path


def load_case(path, settings=None, *, grids=None, planar=False):
    """Check a formal course. Only the bundled site's 2D preview may lack its USD."""
    if settings is None:
        settings = read_json(path)
    require(settings['mode'] == 'production', 'formal inputs must explicitly set mode=production')
    robot = settings['robot']
    require(type(settings.get('adaptive_control',False)) is bool,'adaptive_control must be boolean')
    require(type(settings.setdefault('low_rtf', False)) is bool, 'low_rtf must be boolean')
    hold = finite(settings.get('reversal_confirm_s', 0.1), 'reversal_confirm_s')
    require(0 <= hold <= 0.2, 'reversal confirmation must be in [0, 0.2] seconds')
    settings['reversal_confirm_s'] = hold
    require(isinstance(robot, str) and re.fullmatch('[a-z][a-z0-9_]*', robot), 'invalid robot namespace')
    if planar and path.resolve() == SITE and not (path.parent / settings['usd']).is_file():
        require('height_profile' not in settings, '高度分层需要现场 USD')
        assets = {}
    else:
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
    if model.design.mounted_navigation:
        from vehicle_core.mounted_navigation import sources
        sources(model,settings)
    for row in [settings, *settings.get('parked', [])]:
        if 'physics' in row['vehicle']:
            from vehicle_core.physics import parameters
            require('supplier_asset' not in row['vehicle'],'不能同时指定两种物理机构')
            require('shared_start' not in settings.get('fleet',{}),'物理车辆需要独立起点')
            parameters(load_model(row['vehicle']),row['vehicle']['physics'])
        if 'supplier_asset' in row['vehicle']:
            spec = row['vehicle']['supplier_asset']
            supplier_file(spec)
            if 'joints' in spec:
                from vehicle_core.joint_drive import validate_mapping
                validate_mapping(spec['joints'],load_model(row['vehicle']))
                require(isinstance(spec['body'],str) and spec['body'].isidentifier(), '需要底盘刚体名称')
                require('shared_start' not in settings.get('fleet',{}),'原车需要独立起点，不能在运行时瞬移')
    require(settings.get('visual_detail','full') in ('full','compact'),'invalid visual_detail')
    if model.design.record_rgb or model.design.record_depth:
        native = settings.get('native_sensors', {})
        require(isinstance(native, dict), 'native_sensors must be an object')
        native = dict(native, rgb=True)
        if model.design.record_depth:
            native['depth'] = True
        settings['native_sensors'] = native
    if 'native_sensors' in settings:
        from isaac_runtime.sensors import validate
        validate(settings['native_sensors'])
        if model.design.front_camera and settings['native_sensors'].get('rgb'):
            w,h = settings['native_sensors'].get('resolution',[640,360])
            require(w*9 == h*16, '外置相机遮挡检查要求 16:9 画幅')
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
        require(max(abs(a-b) for a,b in zip(target_center(model, target),settings['goal_center_map'], strict=True)) < 1e-9,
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
    original_grid = grid
    if 'height_profile' in settings:
        from vehicle_core.heights import projection
        profile = assets['height_profile'] = asset(path.parent,settings['height_profile'],('.json',))
        grid = projection(profile,assets['usd'],settings,model,grid,grids if grids is not None else {})
    audit_grid = grid
    if settings.get('keepouts'):
        from vehicle_core.workspace_plan import masked_cells
        assets['site_yaml'] = asset(path.parent,settings['site_yaml'],('.yaml','.yml'))
        assets['site_image'] = asset(path.parent,settings['site_image'],('.pgm','.png'))
        pair = (assets['site_yaml'],assets['site_image'])
        source = grids.get(pair) if grids is not None else None
        if source is None:
            source = load_grid(*pair)
            if grids is not None:
                grids[pair] = source
        require((source.width,source.height,source.resolution,source.origin)==
                (original_grid.width,original_grid.height,original_grid.resolution,original_grid.origin)
                and masked_cells(source,settings['keepouts'])==original_grid.data,
                '禁行地图与项目原图或区域不一致')
        audit_grid = source
        if 'height_profile' in settings:
            audit_grid = projection(profile,assets['usd'],settings,model,source,grids if grids is not None else {})
    # Preview compilation does not call freeze(). Include the source of a
    # masked grid. Leave historical verify_run/replay on its frozen inputs.
    if planar and _site_assets(assets):
        require(gaps['static'] >= SITE_MIN_STATIC_M, 'fab_map_true 二维预演静态净距不得低于 100 mm')
    for label,pose in (('start',start),('goal',goal)):
        if not grid.footprint_free(pose, model, gaps['static']):
            message = label+' vehicle footprint is not map-free'
            lo = grid.available_margin(pose, model, gaps['static'])
            if lo is not None:
                message += (f'（{grid.resolution*1000:g} mm 栅格，要求外扩 {gaps["static"]*1000:g} mm，'
                            f'该位姿可外扩约 {lo*1000:.2f} mm，请检查工位位姿与机台间距）')
            else:
                message += '（未外扩时车体包络已与占用格、未知区或地图边界相交，请复核车身尺寸和位置）'
            require(False, message)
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
    if 'patrol' in group:
        from vehicle_core.patrol import validate
        validate(settings, model, grid)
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
            require(audit_grid.at(*audit_grid.coordinates(*xyz[:2])) == 0, 'clear probe must lie in a free cell')
            clear = True
        else:
            require(expected in obstacles, 'overlap probe references an unknown obstacle root')
            require(audit_grid.at(*audit_grid.coordinates(*xyz[:2])) == 100, 'blocked probe must lie in an occupied cell')
            witnessed.add(expected)
    require(clear and witnessed == set(obstacles), 'need a clear overlap probe and a blocked probe per obstacle root')
    ray = coverage['ray_probe']
    vector(ray['map_xy'], 2, 'ray probe map x,y')
    yaw = finite(ray['map_yaw'], 'ray probe map yaw')
    limit = vector(ray['hit_distance_m'], 2, 'ray probe hit-distance interval')
    require(abs(yaw) <= pi and 0 < limit[0] <= limit[1] <= 12, 'invalid ray probe yaw or distance interval')
    require(ray['expected_obstacle_root'] in obstacles, 'ray probe references an unknown obstacle root')
    case = Case(settings, assets, original_grid, model, grid)
    comp = settings.get('comparison',{})
    adaptive = comp.get('adaptive_entry',False)
    require(type(adaptive) is bool and (not adaptive or 'entry_distance_m' in comp)
            and (adaptive or 'entry_plan' not in comp), 'invalid entry policy')
    if 'entry_distance_m' in comp:
        distance = finite(comp['entry_distance_m'],'entry_distance_m')
        # A centre target already defines the axis. Only an explicitly requested
        # adaptive insertion may use it, with the same sweep as a front station.
        require('fleet' not in settings and (target.get('side') == 'front'
                or (adaptive and 'goal_center_map' in target)),
                'entry requires an independent front station or adaptive centre goal')
        if adaptive:
            from vehicle_core.slot import search
            from vehicle_core.nav_config import travel_policy
            require(.08 <= distance <= .6 and abs(distance*100-round(distance*100))<1e-8,
                    'adaptive entry requires 80–600 mm in 10 mm increments')
            from vehicle_core.traffic import parked_vehicles
            parked = [m.envelope_pose(base) for m,base in parked_vehicles(settings).values()]
            direction = target.get('turn_direction','auto')
            plan = search(grid,model,goal,distance,gaps['static'],start,FINE_CAPTURE_M,
                          parked,gaps['vehicle'],direction,
                          allow_side=travel_policy(model, settings) != 'no_strafe')
            require(comp.setdefault('entry_plan',plan)==plan,'frozen entry plan differs from map search')
        else:
            from vehicle_core.slot import entry
            require(.25 <= distance <= 6,'fixed entry requires 0.25–6 m')
            require(hypot(start.x-case.nav_goal.x,start.y-case.nav_goal.y)>FINE_CAPTURE_M,
                    'formal trial needs a navigation leg before alignment')
            require(grid.footprint_free(entry(goal,distance/2),model,gaps['static'],longitudinal=distance/2),
                    'entry footprint is not map-free')
    if 'parked' in settings:
        from vehicle_core.traffic import validate_parking
        require(isinstance(settings['parked'], list), 'parked must be a list')
        validate_parking(case)
    if 'entry_options' in comp:
        from vehicle_core.live_bay import options
        require(adaptive and comp['entry_options']==options(case),'changed alternate approaches')
    return case


def prepare(case_path, run_dir, settings=None):
    freeze(load_case(case_path, settings), run_dir)


ARRIVAL_CRITERION = 'center-10um-0.01deg-v1'


def navigation_tree(settings):
    options = settings.get('nav_tuning', {})
    if settings.get('navigation', {}).get('controller') == 'graceful':
        return 'graceful.xml'
    if (settings.get('navigation', {}).get('controller') == 'rpp'
            and options.get('terminal_range_m') and options.get('rpp_center_budget')):
        return 'continuous.xml'
    return TREE_NAME


def formal_tree(settings):
    path = Path(__file__).resolve().parents[1] / 'configs' / 'nav2' / navigation_tree(settings)
    tree = path.read_text()
    if path.name == 'graceful.xml':
        radius = float(settings.get('nav_tuning', {}).get('goal_xy_m', .001))
        require(radius > 0, 'Graceful 重采样半径必须为正')
        tree = tree.replace('__GOAL_RADIUS__', format(radius, '.12g'))
    return tree


def direct_arrival(settings, entry_distance):
    """Hold-only goals cannot be corrected after action success."""
    target = settings.get('comparison', {}).get('target', {})
    return (settings.get('arrival_criterion') == ARRIVAL_CRITERION and not entry_distance
            and not settings.get('precision_stop') and 'station_map' not in target)


def check_capture(settings, entry_distance, xy, yaw):
    """Check the body centre after action success and confirmed stop."""
    from vehicle_core.nav_config import within_target
    require(0 <= xy <= FINE_CAPTURE_M and isfinite(yaw), '车身中心超出 200 mm 捕获区')
    if direct_arrival(dict(settings, arrival_criterion=ARRIVAL_CRITERION), entry_distance):
        require(within_target(xy, yaw, settings.get('arrival_profile')), '车身中心或航向未达到到位标准')


def _site_assets(assets):
    """Keep the site contract when Studio compiles a restricted map for keepouts."""
    return any(path.stem == 'fab_map_true' for key, path in assets.items()
               if key in ('map_yaml', 'map_pgm', 'map_image', 'site_yaml', 'site_image'))


def site_map(case):
    return _site_assets(case.assets)


def feedback_timeout(case):
    """Use the same map identity for live cases and frozen settings in raw replay."""
    if isinstance(case, dict):
        assets = {k: Path(case[k]) for k in ('map_yaml', 'map_pgm', 'map_image', 'site_yaml', 'site_image')
                  if case.get(k)}
    else:
        assets = getattr(case, 'assets', {})
    return SITE_HEARTBEAT_S if _site_assets(assets) else FEEDBACK_TIMEOUT


def formal_navigation(settings, model):
    from vehicle_core.nav_config import navigation_selection
    choice = navigation_selection(settings, model)
    return choice


def check_site_costmaps(case, params):
    """Check effective padding and split scans independently of the YAML digest."""
    from vehicle_core.nav_config import PLANNING_SCAN, SCENE_SCAN
    margin = case.settings['clearance_m']['static']
    split = 'fleet' in case.settings or bool(case.settings.get('parked'))
    for scope in ('global_costmap', 'local_costmap'):
        config = params[scope][scope]['ros__parameters']
        require(config.get('footprint_padding') == margin >= SITE_MIN_STATIC_M,
                f'{scope} 静态外扩与现场净距不一致')
        if not split:
            continue
        layers = config['plugins']
        for name, topic in (('obstacle_layer', SCENE_SCAN), ('vehicle_layer', PLANNING_SCAN)):
            layer = config.get(name, {})
            scan = layer.get('scan', {})
            require(layers.count(name) == 1 and layer.get('enabled') is True
                    and layer.get('plugin') == 'nav2_costmap_2d::ObstacleLayer'
                    and layer.get('observation_sources') == 'scan'
                    and scan.get('topic') == f'/{case.robot}/{topic}'
                    and scan.get('data_type') == 'LaserScan'
                    and scan.get('marking') is True and scan.get('clearing') is True,
                    f'{scope} 车队 {name} 扫描源或障碍标记不符合正式分层要求')


def formal_parameters(case):
    """Shared by freeze, launch preflight and map-only projection. Never change a preview."""
    from vehicle_core.nav_config import NATIVE_TARGET, nav_parameters
    settings = case.settings
    choice = formal_navigation(settings, case.model)
    site = site_map(case)
    if site:
        require(settings['clearance_m']['static'] >= SITE_MIN_STATIC_M, 'fab_map_true 正式运行静态净距不得低于 100 mm')
        from vehicle_core.nav_config import POINT_ARRIVAL
        profile = settings.get('arrival_profile')
        require(type(settings.get('precision_stop', False)) is bool, '精停开关无效')
        require(profile is None or (profile == POINT_ARRIVAL and not settings.get('precision_stop')
                and not case.entry_distance and 'station_map' not in settings.get('comparison', {}).get('target', {})),
                '普通点到位标准与精停或工位不兼容')
        require(0 <= settings.get('nav_tuning', {}).get('terminal_range_m', 0.) <= FINE_CAPTURE_M,
                '末段接管距离不能超过 200 mm')
        for section in (settings, settings.get('comparison', {}), settings.get('fleet', {})):
            require(section.get('arrival_criterion', ARRIVAL_CRITERION) == ARRIVAL_CRITERION
                    and (section is settings or not section.get('arrival_profile')), '到位标准必须由任务统一指定')
            require(not {'auto_channel', 'fleet_protocol', 'reservations'}.intersection(section),
                    '二维自动通道与预约不能作为正式冻结输入，请独立生成正式车队交通区')
            require(section is settings or not section.get('precision_stop'), '精停必须由任务统一指定')
            require(not any(section.get(k) for k in ('entry', 'entries', 'entry_mm', 'depart', 'near_handoff_mm',
                                                      'planar_profile', 'strict_handoff', 'controller_turn',
                                                      'point_alignment', 'align_before_goal', 'hybrid_approach',
                                                      'straighten_pivot', 'link_grid_goal', 'direction_checks',
                                                      'direction_detour', 'drive_rise_ms')),
                    '二维切入、退站、交接或试验动作不能直接用作正式冻结输入')
    params = nav_parameters(case)
    if site:
        check_site_costmaps(case, params)
        if choice['controller'] == 'nmpc':
            server = params['controller_server']['ros__parameters']
            follow, checker = server['FollowPath'], server['goal_checker']
            options = settings.get('nav_tuning', {})
            if direct_arrival(dict(settings, arrival_criterion=ARRIVAL_CRITERION), case.entry_distance):
                from vehicle_core.nav_config import arrival_limits
                xy, yaw = arrival_limits(profile)
                require(checker['xy_goal_tolerance'] <= xy
                        and checker['yaw_goal_tolerance'] <= yaw,
                        'NMPC 正式直达检查器超出任务到位标准')
            # The base checker may use a smaller path budget. A planar handoff
            # default must never silently replace a stricter formal request.
            require(follow.get('plugin') == 'mrp_terminal::NmpcController'
                    and follow.get('terminal_band') == checker['xy_goal_tolerance']
                    and 0 < checker['xy_goal_tolerance'] <= options.get('goal_xy_m', NATIVE_TARGET['goal_xy_m'])
                    and 0 < checker['yaw_goal_tolerance'] <= options.get('goal_yaw_rad', NATIVE_TARGET['goal_yaw_rad']),
                    'NMPC 末段范围、位置或航向检查器与正式请求不一致')
    return params


def freeze(case, run_dir, hashes=None):
    require('usd' in case.assets, '二维预演不能作为正式试验，请安装并核对现场 USD')
    from vehicle_core.nav_config import parameter_yaml, travel_policy
    case.settings['navigation'] = formal_navigation(case.settings, case.model)
    case.settings['travel_policy'] = travel_policy(case.model, case.settings)
    if case.settings.get('comparison',{}).get('adaptive_entry'):
        from vehicle_core.live_bay import options
        case.settings['comparison']['entry_options'] = options(case)
    params = parameter_yaml(formal_parameters(case))
    tree = formal_tree(case.settings)
    require(len(str(run_dir / 'io.sock').encode()) < 100, 'choose a shorter absolute run path for the Unix socket')
    if hashes is None:
        hashes = {}
    for path in case.assets.values():
        if path not in hashes:
            hashes[path] = digest(path)
    assets = {name: hashes[path] for name,path in case.assets.items()}
    case.settings.update({name: str(path) for name, path in case.assets.items()})
    # Version the evidence contract, not the planner's internal goal checker.
    case.settings['arrival_criterion'] = ARRIVAL_CRITERION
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


def verify_run(run_dir, verify_assets=True, *, grids=None):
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
    case = load_case(run_dir / CASE_NAME, grids=grids)
    from vehicle_core.nav_config import effective_travel_policy
    effective_travel_policy(case.model, case.settings)
    require(manifest['map_data_sha256'] == sha256(case.grid.data).hexdigest(), 'prepared map grid changed')
    require(manifest['map_data_sha256'] == sha256(case.grid.data).hexdigest(), 'prepared map grid changed')
    require(not case.turn or 'entry_plan' in read_json(run_dir / CASE_NAME)['comparison'],
            'adaptive case has no frozen entry plan')
    require(case.settings['vehicle_model'] == case.model.snapshot(), 'executable vehicle model differs from the prepared snapshot')
    actual = {name: digest(path) for name,path in case.assets.items()}
    expected = manifest['inputs_sha256']
    changes = [f"{name} ({case.assets.get(name)}): {expected.get(name)} -> {actual.get(name)}"
               for name in sorted(set(expected)|set(actual)) if expected.get(name)!=actual.get(name)]
    require(not changes, 'input files changed: '+', '.join(changes)+'. Revalidate into a new run.')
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
