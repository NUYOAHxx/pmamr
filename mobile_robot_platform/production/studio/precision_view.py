"""Offline viewer for paired open/near trials. Keep one copy of repeated parameter rows."""
import argparse
import csv
import json
from pathlib import Path

from .precision_report import encode


MODELS = {'differential': '差速', 'mecanum': '麦克纳姆', 'orthogonal_omni': '正交全向', 'dual_steer': '双舵轮'}
METRICS = ('navigation_center_mm', 'navigation_yaw_deg', 'final_center_mm', 'final_yaw_deg',
           'elapsed_s', 'precision_s', 'checker_mm', 'checker_deg', 'plan_center_mm', 'plan_yaw_deg')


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


def paired_rows(folder, suffix, updated_off):
    """Combine separately measured switch positions, never re-score a historical trial."""
    if updated_off is None:
        yield from read(folder, suffix)
        return
    for row in read(folder, suffix):
        if row['mode'] == 'on':
            yield row
    for row in read(updated_off, suffix):
        if row['mode'] != 'off' or (not suffix and row.get('arrival_profile') != 'point-3mm-v1'):
            raise ValueError('Expected a separately measured point-3mm-v1 off batch')
        yield row


def dataset(name, folder, catalog, updated_off=None):
    groups, params, profiles = {}, {}, {}
    presets = {}
    layout = None
    for r in paired_rows(folder, '', updated_off):
        if updated_off is not None:
            if not r.get('layout') or (layout is not None and layout != r['layout']):
                raise ValueError('Missing or inconsistent layout in '+name)
            layout = r['layout']
            key = combination(r)
            config = tuple(r[k] for k in ('preset', 'planner_plugin', 'controller_plugin', 'cruise_plugin'))
            if presets.setdefault(key, config) != config:
                raise ValueError('Conflicting presets or plugins for '+key)
        profile = r.get('arrival_profile') or 'strict'
        if (profile not in ('strict', 'point-3mm-v1') or (r['mode'] == 'on' and profile != 'strict')
                or profiles.setdefault(r['mode'], profile) != profile):
            raise ValueError('Conflicting arrival profiles in '+name)
        key = combination(r)
        combo = groups.setdefault(key, dict(model=MODELS[r['model']], name=r['name'], controller=r['controller'],
                                             plugins=[r[k] for k in ('planner_plugin', 'controller_plugin', 'cruise_plugin') if r[k]],
                                             runs={}, params=[]))
        ident = r['site']+r['mode']+r['batch']
        if ident in combo['runs']:
            raise ValueError(f'Duplicate {key} {ident}')
        combo['runs'][ident] = [outcome(r), *[round(float(r[k]), 7) if r[k] else None for k in METRICS],
                                json.loads(r['failures'])]
    for suffix in ('-parameters', '-inherited'):
        for r in paired_rows(folder, suffix, updated_off):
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
                                      for site in ('open', 'near') for mode in ('on', 'off')):
            raise ValueError('Incomplete paired evidence '+key)
    return dict(name=name, groups=list(groups.values()), off_profile=profiles['off'])


def render(runs, dest, updated_off=None):
    if updated_off and len(runs) != 1:
        raise ValueError('Choose one matching layout for the updated off batch')
    catalog = {}
    batches = [dataset(name, Path(folder), catalog, updated_off) for name, folder in runs]
    payload = encode(dict(batches=batches, catalog=[json.loads(row) for row in catalog])).replace('<', r'\u003c')
    page = Path(__file__).with_suffix('.html').read_text().replace('/*EVIDENCE*/', payload)
    dest.write_text(page, encoding='utf-8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--batch', nargs=2, action='append', required=True, metavar=('NAME', 'MEASUREMENTS_OR_FOLDER'))
    parser.add_argument('--updated-off', type=Path, help='Re-measured 3 mm off results and both readback tables')
    opts = parser.parse_args()
    render(opts.batch, opts.out, opts.updated_off)
