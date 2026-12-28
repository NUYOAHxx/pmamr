"""Compare each registered Studio field to live Jazzy configuration in an isolated ROS domain.

This configures nodes without activating them. It tests the generated values and
ROS types, not motion, factory defaults or the effect of every possible value.
"""
import argparse
import csv
import json
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace
import uuid

from studio.nav_review import preview_values, review
from vehicle_core.model import MODELS
from vehicle_core.nav_config import (NAV_FIELDS, editor_profile, nav_parameters, parameter_yaml,
                                     safety_configuration, station_strategies, vehicle_profile)
from ros2_ws.src.mrp_bringup.mrp_bringup.nav_audit import same


def probes():
    for model, planner, controller in (
        ('differential', 'navfn', 'dwb'), ('differential', 'smac', 'rpp'),
        ('differential', 'smac2d', 'rpp'), ('mecanum', 'smac', 'mppi'),
        ('mecanum', 'navfn', 'dwb'), ('mecanum', 'smac', 'graceful'),
        ('dual_steer', 'lattice', 'nmpc')):
        m = MODELS[model]
        settings = dict(navigation=dict(planner=planner, controller=controller), clearance_m={'static': .1})
        profile = editor_profile(m)
        opts = {k: profile[k] for k, field in NAV_FIELDS.items() if k in profile
                and field['owner'] in {None, controller, planner, 'smac' if planner == 'smac2d' else planner,
                                       'hybrid' if planner == 'smac' and not m.holonomic else planner}}
        opts.update(safety_configuration(m, settings, vehicle_profile(m, settings))['defaults'])
        opts.update(local_resolution_m=.025, goal_xy_m=.05, goal_yaw_rad=.08, goal_stopped=1, tolerance=.04)
        if not m.holonomic:
            opts.pop('vy_samples', None)
            opts.pop('travel_mode', None)
            opts.pop('dwb_axis_scale', None)
        if controller != 'nmpc':
            opts = {k:v for k,v in opts.items() if not k.startswith('terminal_nmpc') and k != 'terminal_fine_switch'}
        if controller == 'mppi':
            opts.update(terminal_range_m=.5, terminal_damping=.15)
        else:
            opts = {k:v for k,v in opts.items() if not k.startswith('terminal_lateral') and k != 'terminal_damping'}
        if controller == 'graceful':
            opts['travel_mode'] = 2
        if controller == 'rpp' and planner == 'smac':
            opts.pop('rpp_lookahead_m', None)
            opts['rpp_center_budget'] = 1
        if planner == 'smac2d':
            opts.update(path_xy_reserve_m=.02, path_yaw_reserve_rad=.01)
        if planner == 'lattice':
            opts.update(lattice_change_penalty=.12, lattice_rotation_penalty=5.5)
        if controller == 'dwb':
            opts['dwb_rotate_lookahead_s'] = .35
            opts['dwb_oscillation_angle_rad'] = .05
        yield 'field', m, dict(planner=planner, controller=controller, nav_tuning=opts)


def configurations(stations=False):
    yield from probes()
    if stations:
        for m in MODELS.values():
            for strategy in station_strategies(m):
                yield 'station', m, dict(strategy, nav_tuning=dict(strategy['nav_tuning'], local_resolution_m=.025))


def generated(model, strategy, namespace):
    settings = dict(navigation={k: strategy[k] for k in ('planner', 'controller')},
                    nav_tuning=strategy['nav_tuning'], clearance_m={'static': .1})
    case = SimpleNamespace(model=model, settings=settings, inventory=True, planning_grid=SimpleNamespace(resolution=.025),
                           frame=lambda name: namespace+'/'+name)
    params = nav_parameters(case)
    audit = review(SimpleNamespace(**strategy), model, preview_values(model, params))
    return case, params, audit


def compare_writes(writes, observed):
    for row in writes:
        matched = {}
        for path, value in row['generated'].items():
            node, rest = path.split('.', 1)
            if node in ('local_costmap', 'global_costmap'):
                path = f'{node}/{node}.{rest}'
            got = observed.get(path)
            matched[path] = dict(expected=value, observed=got, matched=same(value, got))
        yield dict(key=row['key'], requested=row['requested'], bindings=matched,
                   matched=bool(matched) and all(v['matched'] for v in matched.values()))


def field_report(records, output):
    """One representative configuration per field. Keep every trial in the JSONL."""
    examples = {}
    for record in records:
        if record['mode'] != 'field' or not record['passed']:
            continue
        for row in record['writes']:
            if row['matched']:
                examples.setdefault(row['key'], (record, row))
    with output.open('x', encoding='utf-8-sig', newline='') as stream:
        table = csv.writer(stream)
        table.writerow(['key','label','group','kind','unit','model','planner','controller',
                        'requested','generated','observed','status'])
        for key, field in sorted(NAV_FIELDS.items()):
            meta = [key, field['label'], field['group'], field['kind'], field['unit']]
            if key not in examples:
                table.writerow(meta + ['']*6 + ['unverified'])
                continue
            record, row = examples[key]
            values = [json.dumps({path: v[side] for path, v in row['bindings'].items()},
                                 ensure_ascii=False, sort_keys=True) for side in ('expected', 'observed')]
            table.writerow(meta + [record['model'], record['planner'], record['controller'],
                                   row['requested'], *values, 'matched'])


def main():
    import rclpy
    from tools.check_nav2_jazzy import configured
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stations', action='store_true', help='also configure all Studio station strategies')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--csv', type=Path, help='also export one matched field probe per Studio setting')
    args = parser.parse_args()
    if not os.environ.get('ROS_DOMAIN_ID') or os.environ['ROS_DOMAIN_ID'] == '87':
        parser.error('set an isolated ROS_DOMAIN_ID, excluding Studio domain 87')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    rclpy.init(args=[])
    seen, failures = set(), 0
    try:
        with args.output.open('x', encoding='utf-8') as out, tempfile.TemporaryDirectory() as root:
            for mode, model, strategy in configurations(args.stations):
                record = dict(mode=mode, model=model.name, planner=strategy['planner'], controller=strategy['controller'])
                print(*record.values(), flush=True)
                ns = 'audit_'+uuid.uuid4().hex[:10]
                try:
                    case, params, audit = generated(model, strategy, ns)
                    (Path(root)/'nav2.yaml').write_text(parameter_yaml(params))
                    path = Path(root)/'params.yaml'
                    path.write_text(parameter_yaml({ns: params}))
                    with configured(path, '/'+ns, case, simulation=False) as (_, _, report):
                        rows = list(compare_writes(audit['writes'], report['observed']))
                        record.update(writes=rows, inactive=audit['inactive'], readback=report,
                                      passed=report['status']=='matched' and not report['errors'] and all(row['matched'] for row in rows)
                                      and (mode != 'station' or not audit['inactive']))
                except (RuntimeError, ValueError, TimeoutError) as exc:
                    record.update(passed=False, error=str(exc))
                if mode == 'field' and record['passed']:
                    seen.update(row['key'] for row in record['writes'] if row['matched'])
                failures += not record['passed']
                print(json.dumps(record, ensure_ascii=False, allow_nan=False), file=out, flush=True)
    finally:
        rclpy.shutdown()
    if args.csv:
        with args.output.open(encoding='utf-8') as records:
            field_report(map(json.loads, records), args.csv)
    print('unverified', sorted(NAV_FIELDS.keys()-seen), 'failed', failures)
    return int(bool(failures or NAV_FIELDS.keys()-seen))


if __name__ == '__main__':
    raise SystemExit(main())
