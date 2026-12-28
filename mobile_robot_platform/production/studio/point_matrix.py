"""Repeatable Studio FAB point trials on an isolated ROS domain, without editing saved projects.

MRP_PLANAR_CONTAINER=nav-jazzy-check-01 MRP_PLANAR_ROOT=/check python -m studio.point_matrix \
    --out /tmp/fab-1 --model mecanum --planner smac --controller graceful --mode direct strategy
"""
from itertools import pairwise
import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
from threading import Condition

from tools.planar_field import HEARTBEAT_S
from tools.planar_matrix import result
from vehicle_core.model import MODELS
from vehicle_core.nav_config import point_strategies
from .planar import Trial, command, project_leg
from .planar_evidence import verify_project_trace
from .projects import Draft, FAB, Projects
from .rehearsal import compile_project
from .scenes import new_fab_layout


# Two unobstructed straight runs along the main FAB aisle. Start transverse to
# the lane or facing away from travel. Short docking probes keep the same start.
AISLES = {'aisle': ((2., 1.6, 90.), (12.8, 1.6, 0.)),
          'return': ((12.8, 1.6, 0.), (2., 1.6, 180.)),
          'aligned': ((2., 1.6, 0.), (12.8, 1.6, 0.))}
GOALS = {'open': (5., 2.5, 120.), 'near': (6.6, 3.6, 120.), 'turn': (5., 2.5, 97.),
         'reverse': (7.485, .9, 90.), 'side': (6.485, 1.6, 90.), 'diagonal': (6.485, 2.6, 90.),
         **{name: ends[1] for name, ends in AISLES.items()}}


def vehicle_options(vehicle):
    """Limit batch overrides to a vehicle design. Draft validates dimensions and motion."""
    allowed = {'size', 'speed', 'motion', 'structure'}
    if not isinstance(vehicle, dict) or vehicle.keys() - allowed:
        raise ValueError('vehicle accepts only size, speed, motion and structure')
    return dict({'size': [840., 510., 612.], 'speed': 1.2}, **vehicle)


def prepare(store, model, strategy, site, mode, *, vehicle=None, stress=False):
    x, y, degrees = GOALS[site]
    sx, sy, heading = AISLES[site][0] if site in AISLES else (7.485, 1.6, 90.)
    planner, controller = strategy['planner'], strategy['controller']
    # on/off vary only the user-facing switch. Keep embedded controller stages
    # and let Draft resolve phase-specific goal tolerances just as Studio does.
    precision = mode == 'on' or (mode == 'strategy' and strategy['precision_stop'])
    options = dict(strategy['nav_tuning'], local_resolution_m=.025)
    if mode == 'direct' and controller != 'nmpc':
        # Compare controllers without either the optional continuous adapter or post-stop correction.
        # NMPC itself still contains a low-speed alignment stage.
        options = {k: v for k, v in options.items() if not k.startswith('terminal_')}
    draft = Draft.model_validate(dict(name='FAB GT 25 mm', source=next(iter(store.sources)),
        model=model, vehicle_source='design', **vehicle_options({} if vehicle is None else vehicle),
        static_clearance_m=.1, layout=new_fab_layout(),
        start=[sx, sy, math.radians(heading)], goal=[x, y, math.radians(degrees)], single_goal=True,
        planner=planner, controller=controller, nav_tuning=options, precision_stop=precision))
    if stress:
        draft.drive_rise_ms = 80
        view, packet, _ = compile_project(store, draft, stress=True)
    else:
        view, packet, _ = compile_project(store, draft)
    if any(check['status'] != 'ok' for check in view['preflight']):
        raise ValueError(str(view['preflight']))
    packet = project_leg(packet, view['key'], 0)
    spec = Trial(model=model, planner=planner, controller=controller, scene='straight',
                 precision=precision, overrides=packet['settings']['nav_tuning'])
    return packet, spec


def run(path, packet, spec, domain, *, on_worker=None):
    args = [*command(spec, 'project', domain=domain), '--trace-only']
    with path.with_suffix('.log').open('x') as log, subprocess.Popen(
            args, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log, text=True,
            env=dict(os.environ, ROS_DOMAIN_ID=str(domain))) as proc:
        # The worker takes EOF as cancellation. Keep stdin open until the trace arrives.
        proc.stdin.write(json.dumps(packet) + '\n')
        proc.stdin.flush()
        if on_worker:
            on_worker(proc)
        for line in proc.stdout:
            if line.startswith('TRACE '):
                with path.open('x') as stream:
                    stream.write(line[6:])
            elif not line.startswith(('LIVE ', 'GRID ')):
                log.write(line)
        code = proc.wait()
    if not path.exists():
        detail = path.with_suffix('.log').read_text(errors='replace').strip()[-1800:]
        return dict(passed=False, exit_code=code, tuning=spec.overrides,
                    failures=[f'No project trace (exit {code}): {detail}'])
    row = result(path, code, 'project', spec.planner, spec.controller, spec.overrides,
                 model=spec.model, precision=spec.precision)
    verify_project_trace(json.loads(path.read_text()), packet, row['passed'])
    return row


def translation_metrics(trace):
    """Integrate measured body velocities during navigation, excluding docking."""
    cols = trace['columns']
    time, x, y = (cols.index(k) for k in ('seconds', 'v', 'vy'))
    distance = reverse = side = mixed = 0.
    samples = trace['samples']
    for a, b in pairwise(samples):
        dt = b[time] - a[time]
        vx, vy = b[x], b[y]
        distance += dt * math.hypot(vx, vy)
        reverse += dt * max(-vx, 0.)
        side += dt * abs(vy)
        mixed += dt * min(abs(vx), abs(vy))
    return dict(distance_m=distance, reverse_m=reverse, lateral_m=side,
                off_axis_m=mixed, off_axis_ratio=mixed/distance if distance else None)


def aisle_metrics(trace, site, model):
    from tools.planar_matrix import line_metrics
    start, end = AISLES[site]
    return line_metrics(trace, model, start[:2], end[:2])


def measurement(row):
    blocked = ((row.get('direction_audit') or {}).get('violation') or {}).get('stage') == 'plan'
    # A rejected plan never reached FollowPath. Its start-to-goal distance is
    # neither a measured arrival error nor an attempted precision correction.
    no_path = row.get('path_points') == 0 and not row.get('navigation_passed') and not row.get('precision')
    nav = {} if blocked or no_path else row.get('navigation_outcome') or {}
    fine = {} if blocked else row.get('precision') or {}
    final = fine or nav
    def errors(data):
        return dict(center_mm=data['center_error_m'] * 1000 if data.get('center_error_m') is not None else None,
                    yaw_deg=abs(math.degrees(data['yaw_error_rad'])) if data.get('yaw_error_rad') is not None else None)
    fields = ('passed', 'failures', 'drive_response', 'trace', 'exit_code', 'planner_plugin', 'controller_plugin', 'cruise_plugin',
              'readback_status', 'plugins_matched', 'axis_critic', 'speed_limited_steps', 'nav2_action_succeeded', 'native_target_passed',
              'strict_navigation_passed', 'navigation_passed', 'local_costmap_readback', 'steering_modes',
              'final_segment_sampled', 'elapsed_s', 'hold_s', 'measured_hz', 'max_sample_gap_ms', 'longest_step',
              'planner_endpoint_error_m', 'planner_endpoint_center_error_m', 'planner_endpoint_yaw_error_rad', 'tuning')
    if 'path_points' in row:
        fields += ('path_points',)
    if row.get('arrival_profile'):
        fields += ('arrival_profile',)
    return dict({k: row.get(k) for k in fields}, navigation=errors(nav), final=errors(final),
                precision_started=bool(fine),
                precision_s=fine.get('elapsed_s'), corrected=fine.get('corrected'),
                terminal_active=nav.get('terminal_active'))


class BatchCapacity:
    """Throttle only new independent ROS worlds. Never interrupt a world or rescore its result."""
    def __init__(self, jobs):
        self.limit = jobs
        self.active = 0
        self.ready = Condition()

    def measure(self, runner, *args, **kwargs):
        with self.ready:
            self.ready.wait_for(lambda: self.active < self.limit)
            self.active += 1
            admitted = self.limit
        row = {}
        try:
            row = measurement(runner(*args, **kwargs))
            return row
        finally:
            with self.ready:
                self.active -= 1
                self.ready.notify_all()
                if row:
                    # A failed tick may never reach the trajectory, so also use the simulator clock.
                    gap = max(row.get('max_sample_gap_ms') or 0, (row.get('longest_step') or {}).get('gap_ms') or 0)
                    missed = any('Simulator missed heartbeat' in s for s in (row.get('failures') or ()))
                    if missed or gap >= HEARTBEAT_S * 1000:
                        self.limit = 1
                    elif gap >= .8 * HEARTBEAT_S * 1000:
                        # Keep 20% scheduling headroom. Overlapping slow trials in
                        # the same wave should not each halve the new limit.
                        self.limit = min(self.limit, max(1, admitted // 2))
                    row.update(batch_limit=admitted, next_batch_limit=self.limit)


def trial(store, name, strategy, site, mode, vehicle, repeat, out, domain, *, check=False, on_worker=None, stress=False,
          capacity=None):
    row = dict(model=name, planner=strategy['planner'], controller=strategy['controller'],
               mode=mode, site=site, goal=GOALS[site], repeat=repeat, vehicle=vehicle)
    key = '-'.join([name, row['planner'], row['controller'], mode, site, str(repeat)])
    if stress:
        key += '-stress'
        row['stress'] = True
    try:
        packet, spec = prepare(store, name, strategy, site, mode, vehicle=vehicle, stress=stress)
        row.update(requested_precision=spec.precision, key=packet['key'], tuning=spec.overrides)
        if packet.get('entry'):
            row['entry'] = packet['entry']
        if check:
            row.update(preflight=True)
        else:
            path = out/(key+'.json')
            if capacity is None:
                row.update(measurement(run(path, packet, spec, domain, on_worker=on_worker)))
            else:
                row.update(capacity.measure(run, path, packet, spec, domain, on_worker=on_worker))
            if path.exists():
                trace = json.loads(path.read_text())
                if trace.get('samples'):
                    row['translation'] = translation_metrics(trace)
                    if site in AISLES:
                        from vehicle_core.model import load_model
                        row['aisle'] = aisle_metrics(trace, site, load_model(packet['vehicle']))
    except (OSError, ValueError, KeyError, RuntimeError) as exc:
        row.update(passed=False, failures=[str(exc)])
    return key, row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True, help='new evidence directory')
    parser.add_argument('--domain', type=int, default=85, help='unused ROS domain, separate from Studio (87)')
    parser.add_argument('--model', nargs='+', choices=MODELS, default=list(MODELS))
    parser.add_argument('--planner', nargs='+', choices=('navfn', 'lattice', 'smac', 'smac2d'))
    parser.add_argument('--controller', nargs='+', choices=('dwb', 'mppi', 'rpp', 'graceful', 'nmpc'))
    parser.add_argument('--site', nargs='+', choices=GOALS, default=['open', 'near'])
    parser.add_argument('--mode', nargs='+', choices=('direct', 'strategy', 'on', 'off'), default=['strategy'])
    parser.add_argument('--travel-mode', type=int, choices=(0, 1),
                        help='compare forward-facing straights (0) and full omni (1) for holonomic drives')
    parser.add_argument('--axis-weight', type=float, help='use one controller type and --travel-mode 0')
    parser.add_argument('--vehicle', type=json.loads, default={},
                        help='JSON with optional size (mm), speed (m/s), motion, structure as in Studio Draft')
    parser.add_argument('--repeat', type=int, default=1)
    parser.add_argument('--check', action='store_true', help='compile and preflight only')
    args = parser.parse_args()
    try:
        vehicle = vehicle_options(args.vehicle)
    except ValueError as exc:
        parser.error(str(exc))
    cases = [(name, s) for name in args.model for s in point_strategies(MODELS[name])
             if (not args.controller or s['controller'] in args.controller)
             and (not args.planner or s['planner'] in args.planner)]
    if args.axis_weight is not None and (args.travel_mode != 0 or len(set(s['controller'] for _, s in cases)) != 1):
        parser.error('--axis-weight requires --travel-mode 0 and one controller')
    if args.travel_mode is not None:
        if any(not MODELS[name].holonomic or s['controller'] not in ('dwb', 'mppi', 'nmpc') for name, s in cases):
            parser.error('--travel-mode requires holonomic DWB, MPPI or NMPC cruise')
        for _, strategy in cases:
            strategy['nav_tuning']['travel_mode'] = args.travel_mode
            if args.axis_weight is not None:
                key = 'dwb_axis_scale' if strategy['controller'] == 'dwb' else 'mppi_axis_weight'
                strategy['nav_tuning'][key] = args.axis_weight
    if args.domain == 87 or not 1 <= args.domain <= 101:
        parser.error('use a test ROS domain between 1 and 101, excluding Studio domain 87')
    if not cases or args.repeat < 1:
        parser.error('select at least one supported combination and a positive repeat count')
    args.out.mkdir(parents=True, exist_ok=False)
    failed = 0
    with tempfile.TemporaryDirectory() as tmp, (args.out/'results.jsonl').open('x') as stream:
        store = Projects(Path(tmp), Path(tmp)/'runs', [FAB])
        for repeat in range(1, args.repeat + 1):
            for name, strategy in cases:
                for mode in args.mode:
                    for site in args.site:
                        key, row = trial(store, name, strategy, site, mode, vehicle, repeat, args.out,
                                         args.domain, check=args.check)
                        failed += row.get('passed') is False
                        print(json.dumps(row, ensure_ascii=False, allow_nan=False), file=stream, flush=True)
                        print(key, row.get('passed', 'preflight'), str(row.get('failures', []))[:96], flush=True)
    return int(bool(failed))


if __name__ == '__main__':
    raise SystemExit(main())
