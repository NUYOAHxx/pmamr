"""Exercise single-vehicle direction rules through the same ROS worker as Studio.

A correct rejection is a test success but never an arrival. Preserve both outcomes.
"""
import argparse
import json
import math
from pathlib import Path
import tempfile

from vehicle_core.direction import first_conflict
from vehicle_core.model import MODELS
from vehicle_core.nav_config import point_strategies
from .planar import Trial, project_leg
from .point_matrix import SCENES, add_scene_argument, measurement, point_source, run
from .projects import Draft, Projects
from .rehearsal import compile_project


# name, request detour, reverse direction, block whole aisle, stress, expected result
CASES = (
    ('reject', False, True, False, False, 'blocked'),
    ('detour', True, True, False, False, 'rerouted'),
    ('blocked', True, True, True, False, 'blocked'),
    ('forward', True, False, False, True, 'direct'),
    ('detour_stress', True, True, False, True, 'rerouted'),
)


def prepare(store, detour, reverse, wall, stress):
    strategy = next(s for s in point_strategies(MODELS['mecanum'])
                    if s['planner'] == 'navfn' and s['controller'] == 'mppi')
    sx, x, yaw = (12., 3., math.pi) if reverse else (3., 12., 0.)
    scene, source = point_source(store)
    y = 6.5 if scene == 'site' else 1.6
    limits = (-6.475, 17.875) if scene == 'site' else (0., 7.)
    lower, upper = limits if wall else (y-.3, y+.3)
    bounds = [6., lower, 9., upper]
    draft = Draft.model_validate(dict(name='单向绕行 · '+scene, source=source,
        model='mecanum', vehicle_source='design', size=[840., 510., 612.], speed=1.2,
        static_clearance_m=.1, layout=dict(grid_mm=25, opening_deg=60., aisle_mm=3200,
            machine_spacing_mm=1200, offsets=[[0., 0., 0.]] * 3) if scene == 'fab' else None,
        start=[sx, y, yaw], goal=[x, y, yaw], single_goal=True,
        planner='navfn', controller='mppi', precision_stop=True,
        nav_tuning=dict(strategy['nav_tuning'], local_resolution_m=.025),
        direction_checks=[dict(axis='x', sign=1, bounds=bounds)],
        direction_detour=detour, drive_rise_ms=80 if stress else 0))
    view, payload, _ = compile_project(store, draft, stress=stress)
    if any(c['status'] != 'ok' for c in view['preflight']):
        raise ValueError(str(view['preflight']))
    packet = project_leg(payload, view['key'], 0)
    spec = Trial(model=draft.model, planner=draft.planner, controller=draft.controller,
                 scene='straight', precision=True, overrides=packet['settings']['nav_tuning'])
    return packet, spec


def outcome(row, trace):
    audit = trace.get('direction_audit') or {}
    if not row.get('plugins_matched') or not audit:
        return 'failed'
    if row.get('passed'):
        return 'rerouted' if audit.get('rerouted') else 'direct'
    if (audit.get('violation') or {}).get('stage') == 'plan' and not trace.get('at_success') and (
            audit.get('tracking_requested') is False and audit.get('rules')
            and first_conflict(audit['rules'], trace.get('plan') or []) == audit['violation']
            and trace.get('failures') == [audit.get('failure')] == row.get('failures')
            and audit.get('failure') and not any(audit['against_m']['motion'])
            and not any(s[4] or s[5] or s[13] for s in trace['samples'])):
        return 'blocked'
    return 'failed'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    add_scene_argument(parser)
    parser.add_argument('--domain', type=int, default=78)
    parser.add_argument('--repeat', type=int, default=1)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    if not 1 <= args.domain <= 101 or args.domain == 87 or args.repeat < 1:
        parser.error('use an unused ROS domain in 1–101 except 87 and a positive repeat count')
    args.out.mkdir(parents=True, exist_ok=False)
    failed = 0
    with tempfile.TemporaryDirectory() as tmp, (args.out/'results.jsonl').open('x') as output:
        store = Projects(Path(tmp), Path(tmp)/'runs', [SCENES[args.scene]])
        for repeat in range(1, args.repeat+1):
            for name, *options, expected in CASES:
                path = args.out / f'{name}-{repeat}.json'
                record = dict(scene=args.scene, case=name, repeat=repeat, expected=expected, actual='failed', passed=False)
                try:
                    packet, spec = prepare(store, *options)
                    record.update(key=packet['key'], rules=packet['direction_checks'])
                    row = run(path, packet, spec, args.domain)
                    record.update(measurement(row))
                    if path.exists():
                        trace = json.loads(path.read_text())
                        record.update(actual=outcome(row, trace), audit=trace.get('direction_audit'),
                                      scan_stats=trace.get('scan_stats'))
                except (ValueError, RuntimeError, OSError, KeyError) as exc:
                    record.update(failures=[str(exc)])
                record['as_expected'] = record['actual'] == expected
                failed += not record['as_expected']
                print(json.dumps(record, ensure_ascii=False, allow_nan=False), file=output, flush=True)
                print(name, repeat, expected, record['actual'], flush=True)
    return int(bool(failed))


if __name__ == '__main__':
    raise SystemExit(main())
