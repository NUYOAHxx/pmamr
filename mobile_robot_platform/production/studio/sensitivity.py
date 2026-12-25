"""Read-only comparisons of single Nav2 overrides from completed batch members."""
import io
import json
import math
from collections import defaultdict
from hashlib import sha256
from pathlib import Path
from statistics import fmean, pstdev

from vehicle_core.model import Pose, raw_pose
from vehicle_core.nav_config import tuning
from vehicle_core.telemetry import ACTIVE
from .history import _Run, _directory, _integer, _number, _object, _text

_MAX_RUNS = 512
_MAX_BYTES = 128 << 20
_MAX_TRACE = 24 << 20


def _check(condition):
    if not condition:
        raise ValueError('冻结记录不完整或不一致')


def _json(text):
    return json.loads(text, parse_int=_integer, parse_float=_number, parse_constant=_number)


def _digest(text):
    return sha256(text.encode()).hexdigest()


def _motion(text, model):
    # Map transforms preserve distance. Use the frozen base-to-center offset,
    # not the current vehicle defaults or the goal line as a reference path.
    offset = Pose(model['center_x'], model['center_y'], 0)
    speeds = []
    start = previous = pose = acceleration = prior_dt = None
    peak_a = peak_j = None
    distance = 0.
    changes = direction = 0
    for index, line in enumerate(io.StringIO(text)):
        _check(index < 100000 and len(line) <= 262144)
        sample = _object(_json(line))
        if sample['phase'] not in ACTIVE:
            continue
        stamp = sample['stamp_ns']
        _check(type(stamp) is int and not sample.get('reset'))
        center = raw_pose(sample).compose(offset)
        velocity = sample.get('measured_vxyw')
        if velocity is not None:
            vx, vy, _ = velocity
            speed = math.hypot(vx, vy)
            if abs(vx) > .005:
                sign = 1 if vx > 0 else -1
                changes += int(direction * sign < 0)
                direction = sign
        else:
            speed = None
        if previous is None:
            start = stamp
        else:
            dt = (stamp - previous) / 1e9
            _check(dt > 0)
            distance += math.hypot(center.x - pose.x, center.y - pose.y)
            if speed is not None and speeds[-1] is not None:
                a = (speed - speeds[-1]) / dt
                peak_a = max(peak_a or 0., abs(a))
                if acceleration is not None:
                    # Successive interval midpoints need not be evenly spaced.
                    peak_j = max(peak_j or 0., abs(a - acceleration) * 2 / (dt + prior_dt))
                acceleration, prior_dt = a, dt
        speeds.append(speed)
        previous, pose = stamp, center
    if len(speeds) < 2:
        return {}
    metrics = dict(time_s=(previous - start) / 1e9, path_length_m=distance)
    if None not in speeds:
        metrics.update(speed_std_mps=pstdev(speeds), max_acceleration_mps2=peak_a,
                       max_jerk_mps3=peak_j, reversals=changes)
    _check(all(v is None or math.isfinite(v) for v in metrics.values()))
    return metrics


class _BudgetExceeded(Exception):
    pass


def _trial(record, row, budget):
    def read(name, expected, limit=2 << 20):
        text = record.read(name, limit)
        budget[0] -= len(text.encode())
        if budget[0] < 0:
            # Never rank only the first few variants of an oversized sweep.
            raise _BudgetExceeded
        _check(_digest(text) == expected)
        return text

    manifest = _object(_json(read('manifest.json', row['manifest'])))
    case = _object(_json(read('case.json', manifest['case_sha256'])))
    comparison = case['comparison']
    options = tuning(case)
    _check(options == row.get('nav_tuning', {}) and comparison.pop('variant') == row['variant']
           and comparison['target']['id'] == row['target'] and comparison['repeat'] == row['repeat']
           and case['vehicle']['model'] == row['model']
           and comparison['load_profile'] == row['load_profile']
           and all(case['navigation'][k] == row[k] for k in ('planner', 'controller')))
    case.pop('nav_tuning', None)
    # Pair by target/repeat AND the entire remaining frozen case (including
    # start, goal, payload, chassis, algorithm, safety thresholds and map).
    fixed = [case, manifest['inputs_sha256'], manifest['map_data_sha256'], manifest['tree_sha256']]
    fingerprint = _digest(json.dumps(fixed, sort_keys=True, allow_nan=False))
    marker = _object(_json(record.read('evaluated.json', 16384)))
    result = _object(_json(read('evaluation.json', marker['evaluation'])))
    _check(marker['manifest'] == row['manifest'] and result['case_sha256'] == manifest['case_sha256']
           and marker['status'] == result['status'] in ('passed', 'failed')
           and (result.get('arrival') or (result['status'] == 'failed' and result.get('isolated_failure'))))
    trace = read('raw_gt.jsonl', result['raw_sha256'], _MAX_TRACE)
    metrics = _motion(trace, case['vehicle_model'])
    _check(metrics or result['status'] == 'failed')
    diagnostics = _object(result.get('diagnostics', {}))
    reference = _object(diagnostics.get('reference_path') or {})
    error = _number(reference.get('max_lateral_error_m'))
    if error != '':
        _check(error >= 0)
        metrics['max_lateral_error_m'] = error
    replans = reference.get('replans')
    if replans is not None:
        _check(type(replans) is int and replans >= 0)
        metrics['replans'] = replans
    clearance = _number(diagnostics.get('min_clearance_mm'))
    if clearance != '':
        _check(clearance >= 0)
        metrics['min_clearance_m'] = clearance / 1000
    return fingerprint, result['status'] == 'passed', metrics


def _aggregate(variant, trials):
    passed = [m for _, ok, m in trials if ok]
    all_runs = [m for _, _, m in trials]

    def reduce(key, fn, runs=all_runs):
        values = [m.get(key) for m in runs]
        return fn(values) if values and None not in values else None

    metrics = dict(success_rate=len(passed) / len(trials), mean_time_s=reduce('time_s', fmean, passed),
                   worst_time_s=reduce('time_s', max, passed), path_length_m=reduce('path_length_m', fmean, passed),
                   min_clearance_m=reduce('min_clearance_m', min), speed_std_mps=reduce('speed_std_mps', fmean),
                   max_acceleration_mps2=reduce('max_acceleration_mps2', max), max_jerk_mps3=reduce('max_jerk_mps3', max),
                   reversals=reduce('reversals', sum), max_lateral_error_m=reduce('max_lateral_error_m', max),
                   replans=reduce('replans', sum))
    return dict(variant=variant, runs=len(trials), successes=len(passed), metrics=metrics)


def _compare(key, cohort, variants, same_successes):
    variants.sort(key=lambda v: v['value'])
    sensitivity = {}
    for metric in variants[0]['metrics']:
        values = [v['metrics'][metric] for v in variants]
        comparable = same_successes or metric not in ('mean_time_s', 'worst_time_s', 'path_length_m')
        sensitivity[metric] = max(values) - min(values) if comparable and None not in values else None
    candidates = [v for v in variants if v['runs'] == v['successes']]
    winner = None
    reason = '没有全部通过的方案，建议先复核失败记录。'
    if candidates:
        reason = '缺少完整的净空或耗时证据，暂不推荐。'
        if all(v['metrics']['min_clearance_m'] is not None and v['metrics']['mean_time_s'] is not None
               for v in candidates):
            def rank(v):
                return (-v['metrics']['min_clearance_m'], v['metrics']['mean_time_s'])
            candidates.sort(key=rank)
            best = candidates[0]
            if len(candidates) > 1 and rank(best) == rank(candidates[1]):
                reason = '全部通过的候选中，最佳净空与平均耗时并列，建议增加重复试验。'
            else:
                winner = best['variant']
                reason = (f"优先复测 {winner}（{key}={best['value']:g}）：{best['runs']} 次全部通过，"
                          f"最小净空下界 {best['metrics']['min_clearance_m']:.4g} m，"
                          f"平均耗时 {best['metrics']['mean_time_s']:.4g} s。全通过方案先比净空，再比耗时。")
    return dict(parameter=key, cohort=cohort, variants=variants, sensitivity=sensitivity,
                recommended_variant=winner, recommendation=reason)


def _groups(fd, rows):
    by_variant = defaultdict(list)
    for i, row in enumerate(rows, 1):
        _check(row['run'] == f'r{i:05d}' and row['variant'] and _text(row['variant']) == row['variant'])
        by_variant[row['variant']].append(row)
    buckets = defaultdict(list)
    cohorts = defaultdict(list)
    budget = [_MAX_BYTES]
    excluded = 0
    for variant, members in by_variant.items():
        try:
            options = tuning(members[0])
            _check(options and all(tuning(r) == options and 'rejected' not in r and not r.get('screened') for r in members))
            fields = ('model', 'load_profile', 'planner', 'controller')
            _check(all(r[k] == members[0][k] for r in members for k in fields))
            members.sort(key=lambda r: (r['target'], r['repeat']))
            _check(len({(r['target'], r['repeat']) for r in members}) == len(members))
            trials = []
            for row in members:
                with _directory(Path(row['run']), fd) as child:
                    trials.append(_trial(_Run(child, row['run'], True), row, budget))
            summary = _aggregate(variant, trials)
            signature = tuple(f for f, _, _ in trials)
            successes = tuple(ok for _, ok, _ in trials)
            label = ' · '.join(_text(members[0][k]) for k in fields)
            cohorts[signature,label].append((options, summary))
            for key, value in options.items():
                others = tuple(sorted((k, v) for k, v in options.items() if k != key))
                buckets[key, signature, others, label].append((dict(summary, value=value), successes))
        except (ValueError, TypeError, KeyError, ArithmeticError):
            excluded += 1
    groups = []
    axes = {b[0] for b, e in buckets.items() if len({v['value'] for v, _ in e}) >= 2}  # 有 ≥2 取值的才是扫动轴；草稿常量（如闸门）不算
    for (key, _, fixed, label), entries in buckets.items():
        variants = [v for v, _ in entries]
        if len({v['value'] for v in variants}) >= 2:
            group = _compare(key, label, variants, len({s for _, s in entries}) == 1)
            group['fixed'] = dict(kv for kv in fixed if kv[0] in axes)
            groups.append(group)
    joint = []
    for (_,label), records in cohorts.items():
        first = records[0][0]
        if not all(opts.keys() == first.keys() for opts,_ in records):
            continue
        axes = sorted(k for k in first if len({opts[k] for opts,_ in records}) > 1)
        if len(axes) != 2:
            continue
        rows = [dict(summary, settings={k:opts[k] for k in axes}) for opts,summary in records]
        def score(row):
            metrics = row['metrics']
            return metrics['min_clearance_m'], metrics['mean_time_s']
        candidates = [r for r in rows if r['successes']==r['runs'] and None not in score(r)]
        for row in rows:
            row['frontier'] = False
        for row in candidates:
            gap, elapsed = score(row)
            row['frontier'] = not any(g >= gap and t <= elapsed and (g > gap or t < elapsed)
                                      for g,t in map(score,candidates))
        joint.append(dict(cohort=label, axes=axes, rows=rows))
    return groups, excluded, joint


def analyze(folder):
    def unavailable(note):
        return dict(available=False, groups=[], notes=[note])

    with _directory(folder) as fd:
        root = _Run(fd, folder.name, True)
        if not root.has('batch.json') or root.has('screen.json'):
            return unavailable('仅支持闭环批次的单参数对照。')
        rows = root.data('batch.json', list)
        if not 2 <= len(rows) <= _MAX_RUNS:
            return unavailable(f'需要 2–{_MAX_RUNS} 条批次记录。')
        if any('previous_run' in _object(row) for row in rows):
            return unavailable('复测子集不参与参数推荐，请查看原始完整批次。')
        try:
            groups, excluded, joint = _groups(fd, rows)
        except _BudgetExceeded:
            return unavailable('批次证据超过读取上限，请使用更小的独立对照批次。')
    notes = []
    if excluded:
        notes.append(f'已排除 {excluded} 个未完成、无参数、超限或证据不一致的方案。')
    if not groups and not joint:
        notes.append('未找到仅一个导航参数不同，且车型、工况、目标与重复试次一致的已完成方案。')
    else:
        notes.extend(['敏感度为同组实测极差，不代表因果或统计显著性。耗时和平均路程只统计通过试次，通过试次不一致时不比较这三项。',
                      '其余指标覆盖全部试次：净空取保守下界，速度波动取各次实测速率标准差的均值，加速度和加加速度取速率差分绝对峰值，换向累计纵向正负切换（死区 0.005 m/s）。',
                      '横向误差取参考路径最大偏差，重规划累计同目标首条路径之后的不同全局路径更新，不等于规划器调用次数。缺少证据时留空。'])
    return dict(available=bool(groups or joint), groups=groups, joint=joint, notes=notes)
