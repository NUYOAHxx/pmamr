"""Run fixed-seed single-point probes against one existing Studio slice, without saving any draft."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from itertools import pairwise, product
from threading import Lock
import json
import math
from pathlib import Path
import shutil
import tempfile

from .manual import Probe
from .planar import Trial, project_leg
from .point_matrix import BatchCapacity, measurement, run, vehicle_options
from .projects import Projects
from .rehearsal import compile_project
from .point_goals import initial_turn_conflicts, point_candidate, sample_pair, supports_point_entry
from vehicle_core.model import MODELS, Pose
from vehicle_core.nav_config import planner_parameters, point_strategies


def hybrid_handoff(strategy):
    candidate = point_candidate(MODELS['differential'], strategy['planner'], strategy['controller'],
                                True, strategy['nav_tuning'])
    if (strategy['planner'], strategy['controller']) != ('smac', 'graceful') or not candidate:
        raise ValueError('航向量化对照仅适用于 Smac Hybrid + Graceful')
    return candidate['changes']


def strategy_for(name, planner, controller):
    return next(s for s in point_strategies(MODELS[name])
                if (s['planner'], s['controller']) == (planner, controller))


def configure_trial(draft, planner, controller, precision, link, reserve, *, base_dwb=False):
    draft.planner, draft.controller, draft.precision_stop = planner, controller, precision
    draft.link_grid_goal = link
    strategy = strategy_for(draft.model, planner, controller)
    if base_dwb and ((planner, controller) != ('navfn', 'dwb') or link or reserve):
        raise ValueError('base_dwb requires NavFn + DWB without a path or handoff experiment')
    # The Studio base combination has no single-point tuning. Compilation adds
    # only the active arrival contract, exactly as for an untouched project.
    draft.nav_tuning = dict({} if base_dwb else strategy['nav_tuning'], local_resolution_m=.025)
    if reserve:
        draft.nav_tuning.update(hybrid_handoff(strategy))


def tuning_overrides(strategy, model, overrides):
    """Only the same non-safety scalar fields as the Studio tuning lab."""
    from .navigation_tuning import fields_for
    from vehicle_core.nav_config import NAV_FIELDS
    allowed = fields_for(strategy, model)
    if not isinstance(overrides, dict):
        raise ValueError('tuning must be a JSON object')
    for key, value in overrides.items():
        if key not in allowed:
            raise ValueError(f'{key} is not tunable for this vehicle and controller')
        lo, hi = NAV_FIELDS[key]['bounds']
        if type(value) not in (int, float) or not math.isfinite(value) or not lo <= value <= hi:
            raise ValueError(f'{key} must be a finite number in [{lo}, {hi}]')
    return overrides


def apply_trial_options(draft, probe, candidate, overrides):
    """Recreate the requested variant from the catalog, also used by the offline audit."""
    strategy = strategy_for(draft.model, draft.planner, draft.controller)
    label = None
    if candidate:
        conflicts = (initial_turn_conflicts(probe.grid, probe.model, Pose(*draft.start), probe.margin)
                     if draft.align_before_goal else None)
        change = point_candidate(probe.model, draft.planner, draft.controller, draft.precision_stop,
                                 draft.nav_tuning, resolution=probe.grid.resolution,
                                 link_grid_goal=draft.link_grid_goal, align_before_goal=draft.align_before_goal,
                                 start_conflicts=conflicts)
        if draft.align_before_goal and not conflicts:
            label = '起点左右各 10° 采样未见冲突，沿用原配置'
        elif not change:
            raise ValueError('当前底盘、控制器和精停设置没有对应的实验参数')
        else:
            draft.nav_tuning.update(change['changes'])
            label = change['label']
    draft.nav_tuning.update(tuning_overrides(strategy, MODELS[draft.model], overrides))
    return label


def failure_stage(row, trace):
    if row['passed']:
        return 'passed'
    if any('Simulator missed heartbeat' in error for error in row['failures']):
        return 'heartbeat'
    if trace.get('clearance_failure'):
        return 'clearance'
    if 'grid_link' in trace and trace.get('plan') and 'length_m' not in trace['grid_link']:
        return 'grid_link'
    if row['precision_started']:
        return 'precision'
    if row['nav2_action_succeeded']:
        return 'arrival'
    return 'tracking' if trace.get('plan') else 'planning'


def probe(store, source, name, planner, controller, start, seed, folder, domain, *, reserve=False,
          precision=True, candidate=False, random_start=False, kind='any', vehicle=None, connected=False,
          capacity=None, continuous=False, link_grid_goal=False, overrides=None, align_before_goal=False,
          straighten_pivot=False, hybrid_approach=None, base_dwb=False):
    d = store.template(source)['draft']
    try:
        d = type(d).model_validate(dict(d.model_dump(), model=name, **vehicle_options(vehicle or {})))
    except ValueError as exc:
        return dict(model=name, planner=planner, controller=controller, seed=seed, kind=kind,
                    mode='on' if precision else 'off', passed=False, placed=False, planned=False,
                    stage='configuration', failures=[str(exc)])
    configure_trial(d, planner, controller, precision, link_grid_goal, reserve, base_dwb=base_dwb)
    d.align_before_goal = align_before_goal
    d.straighten_pivot = straighten_pivot
    d.hybrid_approach = hybrid_approach
    if start:
        d.start = list(start)
        d.missing_start = False
    row = dict(model=name, planner=planner, controller=controller, seed=seed, start=d.start, kind=kind,
               passed=False, placed=False, planned=False, reserve=reserve, tuning=d.nav_tuning,
               mode='on' if precision else 'off', candidate=None, stage='geometry')
    try:
        p = Probe(store, d, sampling_start=random_start)
        pair = sample_pair(p, seed, None if random_start else d.start, kind, connected=connected,
                           continuous=continuous)
        d.start, d.goal = pair['start'], pair['goal']
        d.missing_start = d.missing_goal = False
        row.update(pair, placed=True, stage='preflight')
        row['candidate'] = apply_trial_options(d, p, candidate, {} if overrides is None else overrides)
        view, packet, _ = compile_project(store, d)
        if any(x['status'] != 'ok' for x in view['preflight']):
            raise ValueError(str(view['preflight']))
        row.update(tuning=packet['settings']['nav_tuning'], key=view['key'],
                   point_alignment=packet.get('point_alignment'))
        spec = Trial(model=name, planner=planner, controller=controller, scene='straight', precision=precision,
                     overrides=packet['settings']['nav_tuning'])
        file = folder / f'{name}-{planner}-{controller}-{seed}.json'
        row['stage'] = 'navigation'
        args = (file, project_leg(packet, view['key'], 0), spec, domain)
        row.update(capacity.measure(run, *args) if capacity else measurement(run(*args)))
        if file.exists():
            trace = json.loads(file.read_text())
            plan = trace['plan']
            row.update(planned=bool(plan), path_m=sum(math.dist(a,b) for a,b in pairwise(plan)) if plan else None)
            if 'grid_link' in trace:
                row['grid_link'] = trace['grid_link']
            if not plan:
                # No tracking took place. Start-to-goal distance is not a parking error.
                row['navigation'] = row['final'] = dict(center_mm=None, yaw_deg=None)
            row['stage'] = failure_stage(row, trace)
    except (ValueError, RuntimeError, TimeoutError) as exc:
        if row['stage'] == 'navigation' and file.exists():
            row['stage'] = 'evidence'
        row.update(passed=False, failures=[str(exc)])
    return row


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True, help='Studio slice directory containing source.json')
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--start', type=float, nargs=3, metavar=('X_M','Y_M','YAW_RAD'))
    parser.add_argument('--hybrid-approach', choices=('handoff', 'corridor', 'turn', 'reserve'), help='differential Hybrid + Graceful point experiment')
    parser.add_argument('--align-before-goal', action='store_true', help='try to turn before final point insertion')
    parser.add_argument('--straighten-pivot', action='store_true', help='straighten only inside a checked turning corridor')
    parser.add_argument('--link-grid-goal', action='store_true', help='check and append the original Smac 2D goal before tracking')
    parser.add_argument('--continuous', action='store_true', help='sample continuous coordinates within cells')
    parser.add_argument('--random-start', action='store_true', help='draw both poses using separate deterministic streams')
    parser.add_argument('--connected', action='store_true', help='exclude provably disconnected endpoints and record counts')
    parser.add_argument('--kind', choices=('any','open','near','behind','turn'), default='any')
    parser.add_argument('--vehicle', type=json.loads, default={}, help='JSON vehicle size, speed, motion and structure')
    parser.add_argument('--tuning', type=json.loads, default={},
                        help='JSON overrides from the tuning lab, applied after the candidate')
    parser.add_argument('--mode', choices=('on','off','both'), default='on')
    parser.add_argument('--base-dwb', action='store_true', help='Studio NavFn + DWB without single-point preset values')
    parser.add_argument('--all', action='store_true', help='all single-point combinations instead of only defaults')
    parser.add_argument('--jobs', type=int, choices=range(1, 5), default=1, help='upper limit for isolated ROS worlds')
    parser.add_argument('--candidate', action='store_true', help='explicit point-goal trial settings from Studio')
    parser.add_argument('--seed', type=int, nargs='+', action='extend', help='one or more unique seeds, repeatable')
    parser.add_argument('--case', action='append', help='model/planner/controller, repeatable')
    parser.add_argument('--hybrid-reserve', action='store_true',
                        help='Smac Hybrid + Graceful only, reserve 2 mm and 0.009 rad at handoff')
    parser.add_argument('--domain', type=int, default=69)
    args = parser.parse_args(argv)
    if args.seed is None:
        args.seed = [80, 81, 82]
    if (args.start and args.random_start) or (args.candidate and args.hybrid_reserve):
        parser.error('choose one start source and one parameter variation')
    if not isinstance(args.vehicle, dict):
        parser.error('--vehicle must be a JSON object')
    vehicle_options(args.vehicle)
    if args.link_grid_goal and (args.mode != 'off' or not args.case):
        parser.error('--link-grid-goal requires --mode off and explicit Smac 2D cases')
    if args.all and args.case:
        parser.error('choose either --case or --all')
    if args.mode == 'both' and (args.candidate or args.hybrid_reserve or args.hybrid_approach or args.tuning):
        parser.error('paired trials use the same unmodified preset in both modes')
    domains = range(args.domain, args.domain + args.jobs)
    if any(d == 87 or not 1 <= d <= 101 for d in domains):
        parser.error('use isolated domains in 1–101, excluding Studio domain 87')
    cases = args.case or [f"{name}/{s['planner']}/{s['controller']}" for name, vehicle in MODELS.items()
                          for s in point_strategies(vehicle) if args.all or s.get('point_default')]
    known = {f"{name}/{s['planner']}/{s['controller']}" for name, vehicle in MODELS.items()
             for s in point_strategies(vehicle)}
    if not cases or not set(cases) <= known or len(set(cases)) != len(cases) or len(set(args.seed)) != len(args.seed):
        parser.error('specify supported, unique single-point presets and unique seeds')
    if args.base_dwb and (not args.case or any(not k.endswith('/navfn/dwb') for k in cases)
                          or args.tuning or args.candidate or args.link_grid_goal):
        parser.error('--base-dwb requires explicit NavFn + DWB cases without tuning or candidates')
    if args.hybrid_approach and (cases != ['differential/smac/graceful'] or args.candidate or args.hybrid_reserve
                                 or (args.hybrid_approach == 'handoff' and args.mode != 'on')
                                 or (args.hybrid_approach == 'reserve' and args.mode != 'off')):
        parser.error('--hybrid-approach requires differential/smac/graceful without another candidate, handoff on or reserve off')
    if args.straighten_pivot and not args.align_before_goal:
        parser.error('--straighten-pivot requires --align-before-goal')
    if args.align_before_goal and (args.mode != 'on' or args.base_dwb or not all(
            supports_point_entry(*k.split('/'), straighten=args.straighten_pivot) for k in cases)):
        parser.error('--align-before-goal requires --mode on and NavFn with Graceful or differential MPPI/DWB')
    if args.align_before_goal and args.candidate and any(not k.endswith('/graceful') for k in cases):
        parser.error('initial turn candidates are only defined for Graceful')
    if args.hybrid_reserve and not all(k.endswith('/smac/graceful') for k in cases):
        parser.error('--hybrid-reserve requires explicit Smac Hybrid + Graceful cases')
    for case in cases:
        name, planner, controller = case.split('/')
        strategy = strategy_for(name, planner, controller)
        if args.link_grid_goal and planner_parameters(MODELS[name], strategy)['plugin'] != 'nav2_smac_planner::SmacPlanner2D':
            parser.error('--link-grid-goal requires the actual Smac 2D plugin')
        try:
            tuning_overrides(strategy, MODELS[name], args.tuning)
        except ValueError as exc:
            parser.error(str(exc))
    return args, cases, domains


def main():
    args, cases, domains = parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    modes = ('off', 'on') if args.mode == 'both' else (args.mode,)
    for mode in modes:
        (args.out/mode if args.mode == 'both' else args.out).mkdir(exist_ok=True)
    capacity = BatchCapacity(args.jobs)
    tasks = iter(product(args.seed, cases, modes))
    lock = Lock()

    # Snapshot the inputs once. A later source change cannot split a paired comparison.
    with tempfile.TemporaryDirectory() as tmp, (args.out/'summary.jsonl').open('x') as results:
        root = Path(tmp).resolve()
        dest = root/'slices'/('0'*32)
        dest.mkdir(parents=True)
        for file in ('source.json', 'map.yaml', 'map.png'):
            shutil.copyfile(args.source/file, dest/file)
        original = Projects(root, root/'runs', [])
        source, = original.sources
        _, raw = original.source(source)
        (args.out/'inputs.json').write_text(json.dumps(dict(cases=cases, seeds=args.seed, slice=raw['slice'],
            hashes=raw['map_hashes'], start=args.start, domain=args.domain, reserve=args.hybrid_reserve,
            mode=args.mode, base_dwb=args.base_dwb, jobs=args.jobs, kind=args.kind, random_start=args.random_start, connected=args.connected,
            candidate=args.candidate, vehicle=args.vehicle, continuous=args.continuous,
            link_grid_goal=args.link_grid_goal, align_before_goal=args.align_before_goal,
            pivot_policy='handoff' if args.align_before_goal else None, precision_policy='auto-axis-v2',
            straighten_pivot=args.straighten_pivot, hybrid_approach=args.hybrid_approach, tuning=args.tuning,
            candidate_version='turn-v1' if args.candidate and args.align_before_goal else None), allow_nan=False))

        def lane(domain):
            home = root/str(domain)
            shutil.copytree(dest, home/'slices'/dest.name)
            store = Projects(home, home/'runs', [])
            failed = 0
            while True:
                with lock:
                    task = next(tasks, None)
                if task is None:
                    return failed
                seed, key, mode = task
                output = args.out/mode if args.mode == 'both' else args.out
                row = probe(store, source, *key.split('/'), args.start, seed, output, domain,
                            reserve=args.hybrid_reserve, precision=mode == 'on', candidate=args.candidate,
                            kind=args.kind, random_start=args.random_start, connected=args.connected,
                            vehicle=args.vehicle, capacity=capacity, continuous=args.continuous,
                            link_grid_goal=args.link_grid_goal, overrides=args.tuning,
                            align_before_goal=args.align_before_goal, straighten_pivot=args.straighten_pivot,
                            hybrid_approach=args.hybrid_approach, base_dwb=args.base_dwb)
                row['domain'] = domain
                with lock:
                    print(json.dumps(row, allow_nan=False), file=results, flush=True)
                    print(key, seed, mode, row['stage'], str(row.get('failures'))[:90], flush=True)
                failed += not row['passed']

        with ThreadPoolExecutor(max_workers=args.jobs) as pool:
            return int(bool(sum(pool.map(lane, domains))))

if __name__ == '__main__':
    raise SystemExit(main())
