"""Offline viewer for paired open/near trials. Keep one copy of repeated parameter rows."""
import argparse
import csv
from functools import lru_cache
import json
from pathlib import Path
import re

from vehicle_core.nav_config import POINT_ARRIVAL, POINT_PROFILES
from .precision_report import encode, point_poses


MODELS = {'differential': '差速', 'mecanum': '麦克纳姆', 'orthogonal_omni': '正交全向', 'dual_steer': '双舵轮'}
METRICS = ('navigation_center_mm', 'navigation_yaw_deg', 'final_center_mm', 'final_yaw_deg',
           'elapsed_s', 'precision_s', 'checker_mm', 'checker_deg', 'plan_center_mm', 'plan_yaw_deg')
# Frozen paired-report coordinates (metres, degrees). Old CSVs contain no poses.
# Keep this reader usable without importing Studio's simulator dependencies.
PAIRS = {
    'fab': ((7.485, 1.6, 90.), {'open': (5., 2.5, 120.), 'near': (6.6, 3.6, 120.)}),
    'site': ((1.5, 6., 0.), {'site-open': (5., 6., 0.), 'site-near': (7.5, 7.05, 90.)}),
}


def read(folder, suffix=''):
    # A historical measurements CSV may share the same verified parameter tables.
    if folder.is_file():
        file = folder.parent/f'precision{suffix}-gt25.csv' if suffix else folder
    else:
        file = folder/f'precision{suffix}-gt25.csv'
    with file.open(encoding='utf-8-sig', newline='') as stream:
        yield from csv.DictReader(stream)


def outcome(r):
    if r['passed'] == 'True':
        if r.get('scene') == 'site' and r.get('arrival_profile') == POINT_ARRIVAL:
            if (r.get('mode') != 'off' or r.get('precision_started') == 'True'
                    or r.get('point_passed') not in ('True', 'False')):
                return '未复核'
            return '普通点通过' if r['point_passed'] == 'True' else '普通点未通过'
        if r.get('scene') == 'site' and r.get('platform_passed') != 'True':
            if r.get('platform_passed') != 'False':
                return '未复核'
            return '仅对照达标' if r.get('point_comparison_passed') == 'True' else '平台未通过'
        if r['corrected'] == 'True':
            return '修正'
        return '停稳' if r['precision_started'] == 'True' else '通过'
    failure = r['failures']
    for reason, label in [('Static clearance', '净距'), ('heartbeat', '心跳'), ('105 status', '无进展'),
                          ('104 status', '104'), ('207 status', '207'), ('timeout', '超时'),
                          ('outside', '超差'), ('precision no clear', '无净空')]:
        if reason in failure:
            return label
    return '失败'


def combination(row):
    return '/'.join(row[k] for k in ('model', 'planner', 'controller'))


@lru_cache(maxsize=32)
def map_identity(scene, layout, hashes):
    """Validate exported evidence without requiring the original map on the viewing host."""
    if scene == 'site':
        files = json.loads(hashes) if hashes else {}
        if (layout or not isinstance(files, dict) or set(files) != {'fab_map_true.yaml', 'fab_map_true.pgm'}
                or not all(isinstance(v, str) and re.fullmatch('[0-9a-f]{64}', v) for v in files.values())):
            raise ValueError('Missing or invalid site map hashes or unexpected synthetic layout')
        return scene, encode(files)
    if scene != 'fab' or hashes:
        raise ValueError('Invalid scene or map hashes for synthetic FAB')
    if not layout:
        return scene, None
    geometry = json.loads(layout)
    if not isinstance(geometry, dict) or geometry.get('grid_mm') != 25:
        raise ValueError('Invalid FAB layout for 25 mm measurements')
    return scene, encode(geometry)


def identity(row):
    # Only the pre-migration FAB tables have no scene column.
    return map_identity(row.get('scene', 'fab'), row.get('layout'), row.get('map_hashes'))


def paired_rows(folder, suffix, updated_off):
    """Combine separately measured switch positions, never re-score a historical trial."""
    if updated_off is None:
        yield from read(folder, suffix)
        return
    for row in read(folder, suffix):
        if row['mode'] == 'on':
            yield row
    for row in read(updated_off, suffix):
        if row['mode'] != 'off' or (not suffix and row.get('arrival_profile') not in POINT_PROFILES):
            raise ValueError('Expected a separately measured point-3mm-v1 or point-1mm-v2 off batch')
        yield row


def dataset(name, folder, catalog, updated_off=None):
    groups, params, profiles = {}, {}, {}
    presets = {}
    source = None
    for r in paired_rows(folder, '', updated_off):
        current = identity(r)
        if ((source is not None and source != current) or (updated_off is not None and current[1] is None)):
            raise ValueError('Missing or inconsistent scene, layout or map hashes in '+name)
        source = current
        start, goals = PAIRS[source[0]]
        if r['site'].startswith('site-') != (source[0] == 'site'):
            raise ValueError('Point does not match scene in '+name)
        if r['site'] in goals:
            goal = goals[r['site']]
        else:
            start, goal = point_poses(source[0], r['site'])
        for field, pose in [('start', start), ('goal', goal)]:
            if (source[0] == 'site' or field in r) and json.loads(r.get(field) or 'null') != list(pose):
                raise ValueError('Inconsistent '+field+' for '+r['site'])
        key = combination(r)
        config = tuple(r[k] for k in ('preset', 'planner_plugin', 'controller_plugin', 'cruise_plugin'))
        if presets.setdefault(key, config) != config:
            raise ValueError('Conflicting presets or plugins for '+key)
        profile = r.get('arrival_profile') or 'strict'
        if (r['mode'] not in ('on', 'off') or profile not in ('strict', *POINT_PROFILES)
                or (r['mode'] == 'on' and profile != 'strict')
                or profiles.setdefault(r['mode'], profile) != profile):
            raise ValueError('Conflicting arrival profiles in '+name)
        combo = groups.setdefault(key, dict(model=MODELS[r['model']], name=r['name'], controller=r['controller'],
                                             plugins=[r[k] for k in ('planner_plugin', 'controller_plugin', 'cruise_plugin') if r[k]],
                                             runs={}, params=[]))
        ident = r['site']+r['mode']+r['batch']
        if ident in combo['runs']:
            raise ValueError(f'Duplicate {key} {ident}')
        combo['runs'][ident] = [outcome(r), *[round(float(r[k]), 7) if r[k] else None for k in METRICS],
                                json.loads(r['failures']), r.get('platform_passed')]
    if source is None:
        raise ValueError('No paired evidence in '+name)
    scene, fingerprint = source
    start, goals = PAIRS[scene]
    for suffix in ('-parameters', '-inherited'):
        for r in paired_rows(folder, suffix, updated_off):
            # Historical FAB CSVs shared untagged parameter tables across layouts.
            if identity(r) != source and not (scene == 'fab' and 'scene' not in r and not r.get('layout')):
                raise ValueError('Readback scene, layout or map hashes differ in '+name)
            if combination(r) not in groups or r['mode'] not in profiles:
                raise ValueError('Unexpected readback in '+name)
            expected = profiles[r['mode']]
            if (r.get('arrival_profile') or expected == POINT_ARRIVAL) and r.get('arrival_profile') != expected:
                raise ValueError('Readback arrival profile mismatch in '+name)
            pair = params.setdefault((combination(r), r['path']), {})
            if r['mode'] in pair:
                raise ValueError('Duplicate readback '+r['path'])
            pair[r['mode']] = [r[k] for k in ('observed', 'origin', 'comparison', 'jazzy_omitted', 'labels', 'keys') if k in r]
    for (combo, path), pair in sorted(params.items()):
        # A missing declaration is different from a value of zero.
        entry = encode([path, pair.get('off'), pair.get('on')])
        groups[combo]['params'].append(catalog.setdefault(entry, len(catalog)))
    for key, group in groups.items():
        if not group['params'] or any(site+mode+'first' not in group['runs']
                                      for site in goals for mode in ('on', 'off')):
            raise ValueError('Incomplete paired evidence '+key)
    return dict(name=name, scene=scene, sites=list(goals), start=start, goals=list(goals.values()),
                map_hashes=json.loads(fingerprint) if scene == 'site' else None,
                label='FAB 现场 · fab_map_true' if scene == 'site' else '历史 FAB · 三机台合成场',
                groups=list(groups.values()), off_profile=profiles['off'], updated_off=updated_off is not None)


def render(runs, dest, updated_off=None):
    if updated_off and len(runs) != 1:
        raise ValueError('Choose one matching layout for the updated off batch')
    catalog = {}
    batches = [dataset(name, Path(folder), catalog, updated_off) for name, folder in runs]
    if len({(b['scene'], encode(b['map_hashes'])) for b in batches}) != 1:
        raise ValueError('Use separate reports for different scenes or site map hashes')
    payload = encode(dict(batches=batches, catalog=[json.loads(row) for row in catalog])).replace('<', r'\u003c')
    page = Path(__file__).with_suffix('.html').read_text().replace('/*EVIDENCE*/', payload)
    dest.write_text(page, encoding='utf-8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--batch', nargs=2, action='append', required=True, metavar=('NAME', 'MEASUREMENTS_OR_FOLDER'))
    parser.add_argument('--updated-off', type=Path, help='Re-measured versioned off results and both readback tables')
    opts = parser.parse_args()
    render(opts.batch, opts.out, opts.updated_off)
