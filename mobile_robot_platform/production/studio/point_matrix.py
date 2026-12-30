"""Repeatable Studio point trials on an isolated ROS domain, without editing saved projects.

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
from vehicle_core.nav_config import POINT_ARRIVAL, point_strategies
from .planar import Trial, command, project_leg
from .planar_evidence import project_verdict
from .projects import Draft, FAB, SITE, Projects
from .rehearsal import compile_project
from .scenes import new_fab_layout


SCENES = {'site': SITE, 'fab': FAB}

# Poses here and in the evidence index use degrees. precision_report resolves
# targets by site ID alone, so the unprefixed IDs must keep their FAB geometry.
AISLES = {'aisle': ((2., 1.6, 90.), (12.8, 1.6, 0.)),
          'return': ((12.8, 1.6, 0.), (2., 1.6, 180.)),
          'aligned': ((2., 1.6, 0.), (12.8, 1.6, 0.)),
          # The middle half of this clear stretch on fab_map_true is 5.5 m.
          'site-aisle': ((1.5, 6., 90.), (12.5, 6., 0.)),
          'site-return': ((12.5, 6., 0.), (1.5, 6., 180.)),
          'site-aligned': ((1.5, 6., 0.), (12.5, 6., 0.))}
GOALS = {'open': (5., 2.5, 120.), 'near': (6.6, 3.6, 120.), 'turn': (5., 2.5, 97.),
         'reverse': (7.485, .9, 90.), 'side': (6.485, 1.6, 90.), 'diagonal': (6.485, 2.6, 90.),
         'site-open': (5., 6., 0.), 'site-near': (7.5, 7.05, 90.), 'site-turn': (5., 6., 90.),
         'site-reverse': (.5, 6., 0.), 'site-side': (1.5, 7., 0.), 'site-diagonal': (2.5, 7., 0.),
         **{name: ends[1] for name, ends in AISLES.items()}}


def add_scene_argument(parser):
    parser.add_argument('--scene', choices=SCENES, default='site',
                        help='site: fab_map_true (default), fab: historical synthetic FAB')


def point_source(store, scene=None):
    sources = {path: key for key, (path, _) in store.sources.items()}
    if scene is None:
        scene = 'site' if SITE in sources else 'fab'
    if scene not in SCENES or SCENES[scene] not in sources:
        raise ValueError(f'Point trial scene not loaded: {scene}')
    return scene, sources[SCENES[scene]]


def point_id(scene, site):
    if scene == 'site' and not site.startswith('site-'):
        site = 'site-' + site
    if scene not in SCENES or site not in GOALS or (scene == 'site') != site.startswith('site-'):
        raise ValueError(f'Invalid point {site} for scene {scene}')
    return site


def selected_sites(scene, sites):
    ids = [point_id(scene, site) for site in sites or ('open', 'near')]
    if len(set(ids)) != len(ids):
        raise ValueError('select each point only once')
    return ids


def point_start(scene, site):
    if site in AISLES:
        return AISLES[site][0]
    return (1.5, 6., 0.) if scene == 'site' else (7.485, 1.6, 90.)


def vehicle_options(vehicle):
    """Limit batch overrides to a vehicle design. Draft validates dimensions and motion."""
    allowed = {'size', 'speed', 'motion', 'structure'}
    if not isinstance(vehicle, dict) or vehicle.keys() - allowed:
        raise ValueError('vehicle accepts only size, speed, motion and structure')
    return dict({'size': [840., 510., 612.], 'speed': 1.2}, **vehicle)


def convergence_options(strategy):
    """Continuous navigation only. No correction after action return."""
    if strategy['controller'] == 'rpp':
        return dict(rpp_center_budget=1, rpp_approach_mps=.009, rpp_rotate_speed=.3,
                    rpp_rotate_accel=.45, goal_angular_rps=.015, rpp_approach_dist_m=.2,
                    rpp_speed_mps=.45, goal_stopped=1)
    if strategy['controller'] in ('dwb', 'mppi'):
        return dict(terminal_range_m=.2, goal_stopped=1, goal_linear_mps=.0001,
                    goal_angular_rps=.002, terminal_position_gain=1.5, terminal_heading_gain=4.)
    return {}


def prepare(store, model, strategy, site, mode, *, vehicle=None, stress=False, scene=None):
    scene, source = point_source(store, scene)
    site = point_id(scene, site)
    x, y, degrees = GOALS[site]
    sx, sy, heading = point_start(scene, site)
    planner, controller = strategy['planner'], strategy['controller']
    # on/off vary only the user-facing switch. Keep embedded controller stages
    # and let Draft resolve phase-specific goal tolerances just as Studio does.
    precision = mode == 'on' or (mode == 'strategy' and strategy['precision_stop'])
    options = dict(strategy['nav_tuning'], local_resolution_m=.025)
    platform_continuous = mode == 'off' or (mode == 'strategy' and not strategy['precision_stop'])
    link = False
    if platform_continuous:
        from vehicle_core.nav_config import uses_smac_hybrid
        link = planner in ('smac', 'smac2d') and not uses_smac_hybrid(MODELS[model], strategy)
    if mode == 'direct' and controller != 'nmpc':
        # Compare controllers without either the optional continuous adapter or post-stop correction.
        # NMPC itself still contains a low-speed alignment stage.
        options = {k: v for k, v in options.items() if not k.startswith('terminal_')}
    draft = Draft.model_validate(dict(name='fab_map_true 25 mm' if scene == 'site' else 'FAB GT 25 mm', source=source,
        model=model, vehicle_source='design', **vehicle_options({} if vehicle is None else vehicle),
        platform_continuous=platform_continuous,
        static_clearance_m=.1, layout=new_fab_layout() if scene == 'fab' else None,
        start=[sx, sy, math.radians(heading)], goal=[x, y, math.radians(degrees)], single_goal=True,
        planner=planner, controller=controller, nav_tuning=options, precision_stop=precision, link_grid_goal=link))
    if stress:
        draft.drive_rise_ms = 80
        view, packet, _ = compile_project(store, draft, stress=True)
    else:
        view, packet, _ = compile_project(store, draft)
    if packet['resolution'] != .025:
        raise ValueError('Point trials require a 25 mm map')
    if any(check['status'] != 'ok' for check in view['preflight']):
        raise ValueError(str(view['preflight']))
    packet = project_leg(packet, view['key'], 0)
    spec = Trial(model=model, planner=planner, controller=controller, scene='straight',
                 precision=precision, overrides=packet['settings']['nav_tuning'])
    return packet, spec


def run(path, packet, spec, domain, *, on_worker=None):
    from contextlib import nullcontext
    from .batch_admission import admission
    # One offline world per container. Overlapping site tours missed the
    # simulator heartbeat even with staggered starts. Never queue Studio.
    gate = admission(os.getenv('MRP_PLANAR_CONTAINER', 'local'), slots=1) if on_worker is None else nullcontext()
    args = [*command(spec, 'project', domain=domain), '--trace-only']
    with gate, path.with_suffix('.log').open('x') as log, subprocess.Popen(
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
    project_verdict(row, json.loads(path.read_text()), packet)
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
    if 'acceptance' in row:
        fields += ('task_passed', 'platform_passed', 'point_comparison_passed', 'acceptance')
    if 'path_points' in row:
        fields += ('path_points',)
    if row.get('near_handoff'):
        fields += ('near_handoff',)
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
          capacity=None, scene=None):
    scene, _ = point_source(store, scene)
    site = point_id(scene, site)
    row = dict(model=name, planner=strategy['planner'], controller=strategy['controller'],
               mode=mode, scene=scene, site=site, start=point_start(scene, site), goal=GOALS[site],
               repeat=repeat, vehicle=vehicle)
    key = '-'.join([name, row['planner'], row['controller'], mode, site, str(repeat)])
    platform_continuous = mode == 'off' or (mode == 'strategy' and not strategy['precision_stop'])
    if platform_continuous:
        key += '-continuous'
        row['continuous_navigation'] = True
    if stress:
        key += '-stress'
        row['stress'] = True
    try:
        packet, spec = prepare(store, name, strategy, site, mode, vehicle=vehicle, stress=stress, scene=scene)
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


def trial_passed(row):
    """Require evidence for the selected contract, including on a retry."""
    if row.get('scene') == 'site' and row.get('arrival_profile') == POINT_ARRIVAL:
        audit = row.get('acceptance') or {}
        return (row.get('passed') is True and audit.get('point_profile') == POINT_ARRIVAL
                and audit.get('point_passed') is True and not row.get('precision_started'))
    return (row.get('passed') is True and
            (row.get('scene') != 'site' or row.get('platform_passed') is True))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    add_scene_argument(parser)
    parser.add_argument('--out', type=Path, required=True, help='new evidence directory')
    parser.add_argument('--domain', type=int, default=85, help='unused ROS domain, separate from Studio (87)')
    parser.add_argument('--model', nargs='+', choices=MODELS, default=list(MODELS))
    parser.add_argument('--planner', nargs='+', choices=('navfn', 'lattice', 'smac', 'smac2d'))
    parser.add_argument('--controller', nargs='+', choices=('dwb', 'mppi', 'rpp', 'graceful', 'nmpc'))
    parser.add_argument('--site', nargs='+', choices=GOALS)
    parser.add_argument('--mode', nargs='+', choices=('direct', 'strategy', 'on', 'off'), default=['strategy'])
    parser.add_argument('--travel-mode', type=int, choices=(0, 1),
                        help='compare forward-facing straights (0) and full omni (1) for holonomic drives')
    parser.add_argument('--axis-weight', type=float, help='use one controller type and --travel-mode 0')
    parser.add_argument('--vehicle', type=json.loads, default={},
                        help='JSON with optional size (mm), speed (m/s), motion, structure as in Studio Draft')
    parser.add_argument('--converge', action='store_true', help='兼容旧脚本，关闭精停默认启用连续末段收敛')
    parser.add_argument('--repeat', type=int, default=1)
    parser.add_argument('--check', action='store_true', help='compile and preflight only')
    args = parser.parse_args()
    try:
        args.site = selected_sites(args.scene, args.site)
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
        store = Projects(Path(tmp), Path(tmp)/'runs', [SCENES[args.scene]])
        for repeat in range(1, args.repeat + 1):
            for name, strategy in cases:
                if args.converge:
                    strategy = dict(strategy, converge=True)
                for mode in args.mode:
                    for site in args.site:
                        key, row = trial(store, name, strategy, site, mode, vehicle, repeat, args.out,
                                         args.domain, check=args.check)
                        ok = row.get('preflight') is True if args.check else trial_passed(row)
                        failed += not ok
                        print(json.dumps(row, ensure_ascii=False, allow_nan=False), file=stream, flush=True)
                        reason = '' if ok else row.get('failures') or (
                            '普通单点验收未通过' if row.get('arrival_profile') == POINT_ARRIVAL
                            else (row.get('acceptance') or {}).get('reason', ''))
                        print(key, 'preflight' if args.check else 'result', ok, str(reason)[:96], flush=True)
    return int(bool(failed))


if __name__ == '__main__':
    raise SystemExit(main())
