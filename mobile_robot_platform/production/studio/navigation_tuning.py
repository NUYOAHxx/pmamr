"""Screen single-factor or paired candidates and challenge on unseen goals on the same map.

The catalog strategy, vehicle, safety limits and arrival criteria are held fixed.
Only the experiment directory is written. A recommendation is never applied to a project.
"""
import argparse
import json
import math
from itertools import pairwise
from pathlib import Path
import tempfile

from tools.planar_field import HEARTBEAT_S, PROJECT_HOLD_S
from vehicle_core.nav_config import POINT_ARRIVAL, arrival_limits
from vehicle_core.model import MODELS
from vehicle_core.nav_config import NAV_FIELDS, point_strategies, uses_smac_hybrid
from .point_matrix import SCENES, add_scene_argument, point_id, point_source, trial, vehicle_options
from .projects import Projects


# Direct scalar bindings only. Never search safety, goal tolerances, stop time,
# progress checkers, velocity limits, collision critics or vehicle geometry.
FIELDS = {
    'mppi': ('mppi_goal_weight', 'mppi_goal_angle_weight', 'mppi_goal_angle_distance',
             'mppi_path_follow_weight', 'mppi_path_align_weight', 'mppi_temperature'),
    'dwb': ('dwb_goal_dist_scale', 'dwb_path_dist_scale', 'dwb_path_forward_m',
            'dwb_goal_forward_m', 'dwb_slowing', 'dwb_sim_time_s'),
    'rpp': ('rpp_lookahead_m', 'rpp_approach_dist_m', 'rpp_curve_radius_m'),
    'graceful': ('graceful_slowdown_m', 'graceful_max_m', 'graceful_rotation_scale', 'graceful_initial_yaw'),
    'nmpc': ('terminal_nmpc_lookahead', 'terminal_fine_switch'),
}
HEADING = ('mppi_axis_weight', 'dwb_axis_scale')
HEADING_SITES = {point_id(scene, site) for scene in SCENES for site in ('aisle', 'return')}


def fields_for(base, model):
    controller = base['controller']
    fields = FIELDS[controller]
    if controller == 'mppi' and model.name == 'differential' and model.reverse > 0:
        fields += ('mppi_path_angle_weight', 'mppi_prefer_forward_weight')
    if model.holonomic and controller in ('mppi', 'dwb') and not base['nav_tuning'].get('travel_mode'):
        fields += (controller + ('_axis_weight' if controller == 'mppi' else '_axis_scale'),)
    if uses_smac_hybrid(model, base):
        fields += ('minimum_turning_radius',)
    return fields


def sites(model, heading, faces_forward, scene='site'):
    if heading:
        screen, challenge = ('aisle',), ('return', 'side', 'reverse', 'near')
    else:
        screen, challenge = ('open', 'turn'), ('near', 'diagonal')
        if model.holonomic and faces_forward:
            challenge += ('return', 'side', 'reverse')
    return tuple(point_id(scene, s) for s in screen), tuple(point_id(scene, s) for s in challenge)


def candidates(base, model, field, baseline, values=None):
    if field not in fields_for(base, model):
        raise ValueError(f'{field} is not active or tunable in this strategy')
    meta = NAV_FIELDS[field]
    lo, hi = meta['bounds']
    if not math.isfinite(baseline) or not lo <= baseline <= hi:
        raise ValueError(f'invalid baseline for {field}')
    if values is None:
        delta = max(meta['step'], abs(baseline)*.2)
        values = [max(lo, round(baseline-delta, 8)), min(hi, round(baseline+delta, 8))]
    if not values or any(not math.isfinite(v) or not lo <= v <= hi for v in values):
        raise ValueError(f'{field} must be in [{lo}, {hi}]')
    for value in dict.fromkeys(values):
        if not math.isclose(value, baseline):
            yield value, dict(base, nav_tuning=dict(base['nav_tuning'], **{field: value}))


def variations(base, model, fields, defaults, values=None, *, joint=False):
    """For two fields, add the four bounded corners to the single-factor probes."""
    if joint and (len(set(fields)) != 2 or len(fields) != 2 or values is not None or set(fields).intersection(HEADING)):
        raise ValueError('联合对照需要两个不同的非直道参数，使用自动邻域')
    neighbors = {}
    for k in fields:
        neighbors[k] = []
        for value, strategy in candidates(base, model, k, defaults[k], values):
            neighbors[k].append(value)
            yield strategy, {k: value}
    if joint:
        x, y = fields
        for a in neighbors[x]:
            for b in neighbors[y]:
                changes = {x: a, y: b}
                yield dict(base, nav_tuning=base['nav_tuning'] | changes), changes


def audit_trial(row, trace, fields, changes, defaults=None):
    audit = trace.get('navigation_readback') or {}
    observed = audit.get('observed', {})
    actual = {k: observed.get(NAV_FIELDS[k]['binding']) for k in fields}
    # The baseline may legitimately use a plugin default. All overrides must be
    # present in the generated configuration as well as the live parameters.
    verified = (audit.get('status') == 'matched' and not audit.get('errors') and
                not audit.get('missing') and not audit.get('differences')) and all(
        type(v) in (float, int) and math.isfinite(v) and
        (k not in changes or (NAV_FIELDS[k]['binding'] in audit.get('generated_keys', [])
                              and math.isclose(v, changes[k], rel_tol=1e-7, abs_tol=1e-10)))
        for k, v in actual.items())
    if defaults is not None:
        verified = verified and all(actual[k] == defaults[k] for k in fields if k not in changes)
    fixed = trace.get('static_clearance_m') == .1 and all(
        observed.get(f'{name}_costmap/{name}_costmap.{key}') == value
        for name in ('local', 'global') for key, value in (('resolution', .025), ('footprint_padding', .1)))
    # A state topic can legitimately be silent until the first intervention.
    # Require positive evidence of scan publication and the full command chain.
    commands = trace.get('commands') or {}
    monitor = (observed.get('collision_monitor.FootprintApproach.enabled') is True and
               observed.get('collision_monitor.scan.enabled') is True and
               'FootprintApproach' in (observed.get('collision_monitor.polygons') or []) and
               'scan' in (observed.get('collision_monitor.observation_sources') or []) and
               observed.get('collision_monitor.cmd_vel_in_topic') == 'cmd_vel_smoothed' and
               observed.get('collision_monitor.cmd_vel_out_topic') == 'cmd_vel' and
               (trace.get('scan_stats') or {}).get('published', 0) > 0 and
               all(commands.get(topic, 0) > 0 for topic in ('cmd_vel_nav', 'cmd_vel_smoothed', 'cmd_vel')) and
               isinstance(trace.get('monitor_events'), list))
    if row.get('stress'):
        response = trace.get('drive_response') or {}
        verified = (verified and response.get('model') == 'projected_rise_v1' and response.get('tau_ms') == 80 and response.get('affected', 0) > 0
                    and trace.get('disturbance') == dict(sigma_mm=10, delay_ms=100, loss_pct=5, seed=42))
    elif trace.get('drive_response') or trace.get('disturbance'):
        verified = False
    hold = (trace.get('precision') or trace).get('hold_s', 0.)
    events = trace.get('monitor_events') or []
    end = trace.get('elapsed_s', 0.)
    intervention = sum(max(0., min(end, b['seconds']) - max(0., a['seconds']))
                       for a, b in pairwise([*events, {'seconds': end}]) if a['action'])
    row.update(observed=actual, verified=verified and fixed and monitor and hold >= PROJECT_HOLD_S,
               intervention_s=intervention)


def admissible(row):
    from .point_matrix import trial_passed
    if row.get('scene') == 'site' and not trial_passed(row):
        return False
    if not (row.get('passed') and row.get('requested_precision') is not None and row.get('plugins_matched') and row.get('verified') and
            row.get('nav2_action_succeeded') and row.get('readback_status') == 'matched' and
            isinstance(row.get('max_sample_gap_ms'), (int, float)) and
            0. < row['max_sample_gap_ms'] <= HEARTBEAT_S*1000 and
            (row.get('longest_step') or {}).get('gap_ms', 0) <= HEARTBEAT_S*1000 and
            row.get('precision_started') == row.get('requested_precision')):
        return False
    for value in (row.get('elapsed_s'), row.get('intervention_s'),
                  (row.get('translation') or {}).get('reverse_m'),
                  row.get('precision_s') if row['requested_precision'] else 0.):
        if type(value) not in (float, int) or not math.isfinite(value) or value < 0.:
            return False
    for stage in ('navigation', 'final'):
        if not all(isinstance(v, (float, int)) and math.isfinite(v) and v >= 0.
                   for v in ((row.get(stage) or {}).get(k) for k in ('center_mm', 'yaw_deg'))):
            return False
    strict = row.get('precision_started') or (row.get('scene') == 'site' and row.get('arrival_profile') != POINT_ARRIVAL)
    xy, yaw = arrival_limits(None if strict else row.get('arrival_profile'))
    if row['final']['center_mm'] > xy*1000 or row['final']['yaw_deg'] > math.degrees(yaw):
        return False
    if row['site'] in HEADING_SITES:
        a = row.get('aisle') or {}
        if not row.get('axis_critic') or not a.get('traversed') or not a.get('distance_m', 0.) >= 5. or not all(
                isinstance(a.get(k), (float, int)) and math.isfinite(a[k]) for k in
                ('heading_p95_deg', 'course_p95_deg', 'cross_track_p95_mm', 'forward_within_5deg', 'against_path_m')):
            return False
    return True


def metrics(rows):
    """Use worst cases. A fast success must never hide a failure or poor pre-stop pose."""
    if not rows or not all(map(admissible, rows)):
        return None
    result = dict(center_mm=max(r['navigation']['center_mm'] for r in rows),
                  yaw_deg=max(r['navigation']['yaw_deg'] for r in rows),
                  total_s=max(r['elapsed_s'] + (r.get('precision_s') or 0.) for r in rows),
                  intervention_s=max(r['intervention_s'] for r in rows),
                  reverse_m=max(r['translation']['reverse_m'] for r in rows))
    lanes = [r['aisle'] for r in rows if r['site'] in HEADING_SITES]
    if lanes:
        result.update(off_heading=1.-min(a['forward_within_5deg'] for a in lanes),
                      **{k: max(a[k] for a in lanes) for k in
                         ('heading_p95_deg', 'course_p95_deg', 'cross_track_p95_mm', 'against_path_m')})
    return result


def rank(scores, heading):
    order = ('off_heading', 'heading_p95_deg', 'course_p95_deg', 'cross_track_p95_mm') if heading else ()
    return tuple(scores[k] for k in (*order, 'center_mm', 'yaw_deg', 'total_s'))


def improvement(before, after):
    # No trade-off between pose, time, interventions and straight-line quality
    # is silently accepted. Keep all measured alternatives for engineering review.
    return bool(before and after and before.keys() == after.keys() and
                all(after[k] <= before[k] for k in before) and any(after[k] < before[k] for k in before))


def site_metrics(rows):
    """Compare the worst repeat at each goal, independently of the other goals."""
    def key(row):
        return row['site'] + ('@stress' if row.get('stress') else '')
    return {site: metrics([r for r in rows if key(r) == site])
            for site in dict.fromkeys(key(r) for r in rows)}


def site_regressions(before, after):
    return {site: losses for site, old in before.items()
            if old and (new := after.get(site)) and
            (losses := sorted(k for k in old if new[k] > old[k]))}


def better_candidate(before, after):
    # Group maxima alone can hide a regression on an easier goal.
    original, candidate = before['by_site'], after['by_site']
    return bool(original and original.keys() == candidate.keys() and
                all(original.values()) and all(candidate.values()) and
                improvement(before['metrics'], after['metrics']) and
                not site_regressions(original, candidate))


def decision(summary):
    """Report why a measured winner is or isn't suitable for a recommendation."""
    if summary.get('error'):
        return 'incomplete', []
    if summary['selected'] is None:
        return 'screen_failed', []
    if not summary['candidates'][0]['metrics']:
        return 'baseline_failed', []
    if not summary['validation_passed']:
        if not summary['checks'][0]['metrics']:
            return 'baseline_failed', []
        return 'validation_failed', []
    if summary['selected'] == 0:
        return 'baseline', []
    if summary['recommended']:
        return 'recommend', []
    worse = set()
    for group in (summary['candidates'], summary['checks']):
        before = group[0]['metrics']
        if not before:
            return 'baseline_failed', []
        selected = next(c for c in group if c['index'] == summary['selected'])
        after = selected['metrics']
        worse.update(key for key in before if after[key] > before[key])
        for losses in selected.get('site_regressions', {}).values():
            worse.update(losses)
    return 'tradeoff', sorted(worse)


def run(args, base, vehicle, store, *, progress=None, on_worker=None):
    model = MODELS[args.model]
    scene, _ = point_source(store, getattr(args, 'scene', None))
    heading = args.fields[0] in HEADING
    screen, validation = sites(model, heading, not base['nav_tuning'].get('travel_mode'), scene)
    joint, robust = getattr(args, 'joint', False), getattr(args, 'robust', False)
    summary = dict(model=args.model, planner=args.planner, controller=args.controller, mode=args.mode,
                   scene=scene, joint=joint, robust=robust,
                   vehicle=vehicle, repeat=args.repeat, screen=screen, validation=validation,
                   candidates=[], selected=None, recommended=None, validation_passed=False)
    with (args.out/'results.jsonl').open('x') as log:
        def evaluate(stage, index, strategy, changes, goals, reference=None):
            folder = args.out/f'{stage}-{index}'
            folder.mkdir()
            rows = []
            variants = (False, True) if robust and stage == 'validation' else (False,)
            for n in range(1, args.repeat+1):
                for site, stress in ((s, v) for s in goals for v in variants):
                    if progress:
                        progress(dict(stage=stage, candidate=index, changes=changes, scene=scene, site=site, repeat=n, stress=stress))
                    key, row = trial(store, args.model, strategy, site, args.mode, vehicle, n, folder,
                                     args.domain, on_worker=on_worker, stress=stress, scene=scene)
                    path = folder/(key+'.json')
                    row.update(stage=stage, candidate=index, changes=changes, trace_path=str(path.relative_to(args.out)))
                    audit_trial(row, json.loads(path.read_text()) if path.exists() else {}, args.fields, changes,
                                summary.get('baseline'))
                    row['eligible'] = admissible(row)
                    print(json.dumps(row, ensure_ascii=False, allow_nan=False), file=log, flush=True)
                    print(stage, index, changes, site, 'stress' if stress else 'nominal', n, row['eligible'], row.get('failures'), flush=True)
                    if progress:
                        progress(row)
                    rows.append(row)
            scores = site_metrics(rows)
            result = dict(index=index, changes=changes, metrics=metrics(rows), by_site=scores,
                          site_regressions=site_regressions(reference['by_site'], scores) if reference else {},
                          passed=sum(r['eligible'] for r in rows), total=len(rows))
            return result, rows

        baseline, rows = evaluate('screen', 0, base, {}, screen)
        summary['candidates'].append(baseline)
        defaults = rows[0]['observed']
        if any(not r['verified'] or r['observed'] != defaults for r in rows):
            summary['error'] = 'Baseline readback or safety evidence missing or inconsistent'
            return summary
        summary['baseline'] = defaults
        if any(not NAV_FIELDS[k]['bounds'][0] <= v <= NAV_FIELDS[k]['bounds'][1] for k, v in defaults.items()):
            summary['error'] = 'Live baseline outside tunable domain'
            return summary
        choices = [(base, {})]
        for strategy, changes in variations(base, model, args.fields, defaults, args.values, joint=joint):
            index = len(choices)
            choices.append((strategy, changes))
            report, _ = evaluate('screen', index, strategy, changes, screen, baseline)
            summary['candidates'].append(report)
        eligible = [r for r in summary['candidates'] if r['metrics']]
        if not eligible:
            return summary
        # A faster or more accurate candidate with a regression must not displace
        # one that already improves on the baseline on every measured dimension.
        preferred = [r for r in eligible if better_candidate(baseline, r)]
        best = min(preferred or eligible, key=lambda r: rank(r['metrics'], heading))
        index = best['index']
        summary['selected'] = index
        checks = [evaluate('validation', 0, *choices[0], validation)[0]]
        if index:
            checks.append(evaluate('validation', index, *choices[index], validation, checks[0])[0])
        summary['checks'] = checks
        summary['validation_passed'] = all(c['metrics'] for c in checks)
        if index and preferred and better_candidate(checks[0], checks[1]):
            summary['recommended'] = choices[index][1]
        return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    add_scene_argument(parser)
    parser.add_argument('--model', choices=tuple(k for k in MODELS if k != 'carter'), required=True)
    parser.add_argument('--planner', choices=('navfn', 'smac', 'smac2d', 'lattice'), default='navfn')
    parser.add_argument('--controller', choices=FIELDS, required=True)
    parser.add_argument('--fields', nargs='+', help='one factor at a time, defaults to the first two controller fields')
    parser.add_argument('--joint', action='store_true', help='include paired changes for exactly two fields')
    parser.add_argument('--robust', action='store_true', help='repeat each validation goal under scan and drive stress')
    parser.add_argument('--values', type=float, nargs='+', help='single field only, otherwise generate ±20%% neighbors')
    parser.add_argument('--mode', choices=('direct', 'strategy'), default='strategy')
    parser.add_argument('--vehicle', type=json.loads, default={})
    parser.add_argument('--repeat', type=int, default=2)
    parser.add_argument('--domain', type=int, default=85)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    model = MODELS[args.model]
    base = next((s for s in point_strategies(model) if s['planner'] == args.planner and
                 s['controller'] == args.controller), None)
    if not base or args.domain == 87 or not 1 <= args.domain <= 101 or args.repeat < 1:
        parser.error('use a supported combination, positive repeat count and isolated domain in 1..101 except 87')
    allowed = fields_for(base, model)
    args.fields = list(dict.fromkeys(args.fields or allowed[:2]))
    if args.joint and (len(args.fields) != 2 or args.values):
        parser.error('--joint requires exactly two distinct fields without --values')
    if (set(args.fields) - set(allowed) or (len(args.fields) > 1 and
            (args.values or set(HEADING).intersection(args.fields)))):
        parser.error(f'choose from {allowed}, heading or explicit values require one field')
    try:
        vehicle = vehicle_options(args.vehicle)
        if args.values:
            lo, hi = NAV_FIELDS[args.fields[0]]['bounds']
            if not all(lo <= v <= hi for v in args.values):
                parser.error(f'candidate outside [{lo}, {hi}]')
    except ValueError as exc:
        parser.error(str(exc))
    args.out.mkdir(parents=True, exist_ok=False)
    with tempfile.TemporaryDirectory() as tmp:
        summary = run(args, base, vehicle, Projects(Path(tmp), Path(tmp)/'runs', [SCENES[args.scene]]))
    summary['decision'], summary['regressions'] = decision(summary)
    (args.out/'summary.json').write_text(json.dumps(summary, indent=2, allow_nan=False)+'\n')
    return int(not summary['validation_passed'])


if __name__ == '__main__':
    raise SystemExit(main())
