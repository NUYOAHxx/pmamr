"""Pinned local official Nova Carter profile (Isaac 5.1.0), kinematic comparison only."""
from math import isfinite
from pathlib import Path


ROOT_SHA256 = '03f25402bd9877c899f60c23cb3b578027219841463947d3ebdbe788a0c80d01'
VARIANTS = {'Configuration': 'No_Internals', 'Physics': 'Physics_Base', 'Sensors': 'All_Sensors'}
ROOT_PRIM = '/nova_carter'
CHASSIS = 'chassis_link'
BOUNDS = ((-.587710591, -.249498708, -.000122034), (.140125447, .249498708, .554299998))
RADIUS = .140
WIDTH = .069693526
AXLE_Y = .2066
CALIBRATION_TOLERANCE = .002
DRIVE_MAP = {
    'Left': {'joint': 'joint_wheel_left', 'link': 'wheel_left', 'axis': 'Z', 'sign': 1},
    'Right': {'joint': 'joint_wheel_right', 'link': 'wheel_right', 'axis': 'Z', 'sign': 1},
}
# Direct arcs of the selected variants and the drive wheel linked by their layers.
REQUIRED_LAYERS = {
    'Variants/Configuration/nova_carter_merged_no_internals.usd': 'f0791ddc0e679f82fc1c29b436ecd679880b3ebc21305a934bf47d85d06c3d71',
    'Variants/Physics/nova_carter_physics.usd': 'df64dd6e1ec96530b8c35e7b3f9f43a35967828b0d050ef8389e45266c5a53b2',
    'Variants/Sensors/nova_carter_sensors.usd': '7564bb038e16bc4ea9f7380ee444ad132cfe41443c8cadd79f2a726a92bc1a9c',
    'Parts/carter_v2_wheel_left.usd': '15309a1a79ea5958dfdcd53d70768a44efd8de6f829a56b0d3094e741574d9b3',
    'Materials/Materials.usd': '2fb522c3844c0838a88e9efc6f2e3f7339e03e889bae05ed9fd6b5e1a6fa5df4',
}

REQUIRED_MATERIALS = (
    'Gold.mdl', 'Iron.mdl', 'Textures/Iron/Iron_BaseColor.png', 'Textures/Iron/Iron_N.png',
    'Textures/Iron/Iron_ORM.png', 'Textures/backtire_m/backtire_m_basecolor.png',
    'Textures/backtire_m/backtire_m_normal.png', 'Textures/backtire_m/backtire_m_roughness.png',
    'Textures/logo_NVIDIA/nvlogo_opacity.png', 'Textures/logo_NVIDIA/nvlogo_white.png',
)


def calibrated_model(selection):
    if selection.keys() != {'model', 'official_asset'} or not isinstance(selection['official_asset'], dict):
        raise ValueError('Carter requires an explicit official_asset and does not accept generic overrides')
    spec = selection['official_asset']
    if spec.keys() != {'usd', 'sha256', 'variants', 'root_prim', 'control_calibration', 'drive_map'}:
        raise ValueError('Carter requires a local USD, pinned hash, variants, control calibration and wheel drive mapping')
    if (not isinstance(spec['usd'], str) or not spec['usd'].strip() or '://' in spec['usd']
            or spec['sha256'] != ROOT_SHA256 or spec['root_prim'] != ROOT_PRIM or spec['variants'] != VARIANTS):
        raise ValueError('Carter requires the pinned local official 5.1.0 USD and audited variant selections')
    if spec['drive_map'] != DRIVE_MAP:
        raise ValueError('Carter wheel drive mapping differs from the audited official joint/link/axis mapping')
    calibration = spec['control_calibration']
    if (not isinstance(calibration, dict) or calibration.keys() != {'base_origin_in_usd', 'bounds_in_usd', 'radius_m', 'tire_width_m', 'axle_y_m'}
            or calibration['base_origin_in_usd'] != [0., 0., 0.] or calibration['bounds_in_usd'] != [list(v) for v in BOUNDS]
            or calibration['radius_m'] != RADIUS or calibration['tire_width_m'] != WIDTH or calibration['axle_y_m'] != AXLE_Y):
        raise ValueError('Carter control origin, chassis bounds and drive wheel calibration must match the audited asset')
    return navigation_model()


def navigation_model():
    """Audited dimensions for offline Nav2 export, without loading a USD."""
    from vehicle_core.model import Vehicle, Wheel

    lo, hi = BOUNDS
    wheels = tuple(Wheel(name, 0., direction * AXLE_Y, radius=RADIUS, width=WIDTH)
                   for name, direction in (('Left', 1), ('Right', -1)))
    # Scan is a virtual scene query from the calibrated comparison vehicle, not official sensor data.
    return Vehicle('carter', wheels, forward=0.8, length=hi[0] - lo[0], width=hi[1] - lo[1], height=hi[2] - lo[2],
                   center_x=(hi[0] + lo[0]) / 2, center_y=(hi[1] + lo[1]) / 2,
                   lateral=0., scan_height=.350, bottom_z=lo[2])


def verify_asset_evidence(evidence, spec, input_hashes):
    from vehicle_core.course import require

    files = evidence['dependencies_sha256']
    root = spec['usd']
    require(evidence['kind'] == 'official_usd_kinematic_comparison' and evidence['root_sha256'] == ROOT_SHA256
            and files.get(root) == input_hashes.get('carter_usd') == ROOT_SHA256
            and evidence['variants'] == VARIANTS and evidence['drive_map'] == DRIVE_MAP
            and evidence['official_physics'] == 'isolated' and evidence['official_sensors'] == 'not_run',
            'Carter evidence does not match the pinned official kinematic comparison')
    require(all(files.get(str(Path(root).parent / name)) == checksum for name, checksum in REQUIRED_LAYERS.items()),
            'Carter evidence is missing selected asset dependencies')

    def check(values, expected, tolerance):
        return len(values) == len(expected) and all(type(v) in (int, float) and isfinite(v)
                and abs(v - ref) <= tolerance for v, ref in zip(values, expected, strict=True))

    bounds = evidence['body_bounds_m']
    require(len(bounds) == 2 and all(check(got, ref, CALIBRATION_TOLERANCE) for got, ref in zip(bounds, BOUNDS, strict=True)),
            'Carter body bounds are not calibrated')
    for key, sign in (('Left', 1), ('Right', -1)):
        wheel = evidence['wheels'][key]
        require(all(wheel[name] == value for name, value in DRIVE_MAP[key].items())
                and check(wheel['position_m'], (0., sign * AXLE_Y, RADIUS), 1e-5),
                f'Carter {key} wheel calibration differs from the official joint')
        lo, hi = wheel['tire_bounds_m']
        require(check(((hi[2] - lo[2]) / 2, hi[1] - lo[1]), (RADIUS, WIDTH), CALIBRATION_TOLERANCE),
                f'Carter {key} tire dimensions differ from the official asset')


def asset_files(spec, base, digest):
    from vehicle_core.course import asset, require

    path = asset(base, spec['usd'], ('.usd', '.usdc'))
    require(digest(path) == ROOT_SHA256, 'Carter USD hash differs from the pinned official 5.1.0 asset')
    for name, checksum in REQUIRED_LAYERS.items():
        dependency = path.parent / name
        require(dependency.is_file(), f'Carter selected variant dependency missing: {name}')
        require(digest(dependency) == checksum, f'Carter selected variant dependency hash differs: {name}')
    missing = [name for name in REQUIRED_MATERIALS if not (path.parent / 'Materials' / name).is_file()]
    require(not missing, 'Carter selected variant material dependencies missing: ' + ', '.join(missing))
    return path
