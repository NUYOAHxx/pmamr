"""Historical comparisons for Studio display, separate from navigation settings."""
import csv
from functools import lru_cache
import json
from pathlib import Path

from vehicle_core.nav_config import POINT_ARRIVAL


def records(filename):
    path = Path(__file__).resolve().parents[1] / 'docs' / 'studio' / filename
    if path.is_file():
        with path.open(encoding='utf-8-sig', newline='') as stream:
            yield from csv.DictReader(stream)


def key(row):
    return row['model'], row['planner'], row['controller']


@lru_cache(maxsize=1)
def point_samples():
    comparisons = {}
    for filename, mode in [('point-off-gt25.csv', 'off'), ('precision-gt25.csv', 'on')]:
        for row in records(filename):
            if row['batch'] == 'first' and row['mode'] == mode:
                sample = comparisons.setdefault(key(row), {})
                profile = row.get('arrival_profile') or 'strict'
                if sample.setdefault((mode, 'profile'), profile) != profile:
                    sample[mode, 'mismatch'] = True
                sample[mode, row['site']] = row['passed'] == 'True'
                preset = json.loads(row['preset'])
                tuning = json.loads(row['tuning'])
                if (sample.setdefault((mode, 'preset'), preset) != preset
                        or sample.setdefault((mode, 'tuning'), tuning) != tuning
                        or row['readback_status'] != 'matched'):
                    sample[mode, 'mismatch'] = True
    for row in records('slice-points-gt25.csv'):
        if row['batch'] in ('pm32-all', 'pm32-continuous') and not row['candidate']:
            sample = comparisons.setdefault(key(row), {})
            mode = row['mode']
            if (sample.get((mode, 'profile')) != (row.get('arrival_profile') or 'strict')
                    or sample.get((mode, 'tuning')) != json.loads(row['tuning'])
                    or row['readback'] != 'matched' or row['evidence'] != 'rechecked'):
                sample[mode, 'mismatch'] = True
            sample[mode, row['batch']] = row['passed'] == 'True'
    return comparisons


@lru_cache(maxsize=1)
def tours():
    return {key(row): dict(row, version=version)
            for version, filename in [('历史巡回', 'preset-tours-gt25.csv'), ('退站前规划', 'preplanned-tours-gt25.csv')]
            for row in records(filename)}


def matches_point(sample, model, item, mode):
    from math import radians
    from vehicle_core.model import MODELS
    from .projects import Draft

    if (sample.get((mode, 'mismatch')) or sample.get((mode, 'preset')) != item['nav_tuning']
            or sample.get((mode, 'profile')) != (POINT_ARRIVAL if mode == 'off' else 'strict')):
        return False
    if 'precision_stop' not in item:
        # A bare controller selection has no preset switch or inherited
        # handoff. Only its exact, unmodified strict settings can match.
        return mode == 'on' and item['nav_tuning'] == sample.get((mode, 'tuning'))
    # Both historical fixed points face 120°. Rebuild the checker inputs,
    # including the controller handoff, independently of final acceptance.
    draft = Draft.model_construct(model=model, planner=item['planner'], controller=item['controller'],
                                  goal=[5., 2.5, radians(120)], single_goal=True, precision_stop=mode == 'on',
                                  nav_tuning=dict(item['nav_tuning'], local_resolution_m=.025))
    return draft.planar_options(MODELS[model], resolution=.025) == sample.get((mode, 'tuning'))


def with_samples(model, options, *, station=False):
    for item in options:
        item.pop('evidence', None)
        identity = model, item['planner'], item['controller']
        if station:
            tour = tours().get(identity)
            if tour and json.loads(tour['preset']) == item['nav_tuning']:
                item['evidence'] = dict(basis='六工位连续巡回', passed=int(tour['passed']), total=6,
                    detail=f"历史合成 FAB {tour['version']} · 通过 {tour['passed']} 站，失败 {tour['failed']} 站，未执行 {tour['skipped']} 站"
                           + (' · 另有心跳超时记录' if tour['interrupted'] else ''))
            continue
        sample = point_samples().get(identity, {})
        evidence = dict(basis='单点实测')
        for mode in ('on', 'off'):
            sites = ['open', 'near', 'pm32-all', 'pm32-continuous']
            if (matches_point(sample, model, item, mode)
                    and all((mode, site) in sample for site in sites)):
                fixed = sum(sample[mode, site] for site in sites[:2])
                sliced = sum(sample[mode, site] for site in sites[2:])
                evidence[mode] = dict(passed=fixed+sliced, total=4,
                    detail=f'历史首轮 · 合成 FAB 固定目标 {fixed}/2，USD 切片 {sliced}/2')
        item['evidence'] = evidence
    return options
