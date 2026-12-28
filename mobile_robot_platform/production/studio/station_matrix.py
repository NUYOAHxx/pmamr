"""Six FAB stations using the same packet, worker and acceptance as Studio.

Each concurrent job owns one independent ROS domain. Trials within a route are
sequential. Independent runs start at home even after a failed station.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path
import tempfile
import time

from .planar import Trial, advance_route, project_leg
from .point_matrix import BatchCapacity, measurement, run
from .projects import Draft, FAB, Projects
from .rehearsal import compile_project
from vehicle_core.model import MODELS
from vehicle_core.nav_config import station_strategies


def station_names():
    return [target['id'] for target in json.loads((FAB.parent/'six.json').read_text())['targets']]


def station_draft(store, model, strategy, *, route, opening, gap, options, names):
    tuning = dict(strategy['nav_tuning'])
    tuning.update(options)
    tuning['local_resolution_m'] = .025
    return Draft.model_validate(dict(name='FAB GT stations', source=next(iter(store.sources)),
        model=model, vehicle_source='design', size=[840., 510., 612.], speed=1.2,
        static_clearance_m=.1, layout=dict(grid_mm=25, opening_deg=opening, aisle_mm=3200,
            machine_spacing_mm=1200, offsets=[[0., 0., 0.]] * 3),
        start=[7.485, 1.6, math.pi/2], goal=[5., 2.5, math.radians(120)], single_goal=False,
        stops=[dict(id=n, face=n, gap_mm=gap) for n in names], entry_mm=250,
        route=dict(ids=names) if route else None, planner=strategy['planner'], controller=strategy['controller'],
        nav_tuning=tuning, precision_stop=True))


def experiment(store, folder, domain, model, strategy, args, route, *, capacity=None):
    names = args.stations or station_names()
    planner, controller = strategy['planner'], strategy['controller']
    mode = 'route' if route else 'home'
    for index, name in enumerate(names):
        key = '-'.join([model, planner, controller, mode, name])
        record = dict(model=model, planner=planner, controller=controller, mode=mode, station=name,
                      domain=domain, opening_deg=args.opening, gap_mm=args.gap, begin=time.time())
        try:
            if not route or index == 0:
                draft = station_draft(store, model, strategy, route=route, opening=args.opening,
                                      gap=args.gap, options=args.tuning, names=names if route else [name])
                view, payload, _ = compile_project(store, draft)
                if any(c['status'] != 'ok' for c in view['preflight']):
                    raise ValueError(str(view['preflight']))
            packet = project_leg(payload, view['key'], index if route else 0)
            spec = Trial(model=model, planner=planner, controller=controller, scene='straight',
                         precision=True, overrides=packet['settings']['nav_tuning'])
            record.update(preflight=True, key=view['key'], gate=packet['entry'], target=packet['target'],
                          tuning=spec.overrides)
            if not args.check:
                path = folder / (key + '.json')
                if capacity is None:
                    record.update(measurement(run(path, packet, spec, domain)))
                else:
                    record.update(capacity.measure(run, path, packet, spec, domain))
                if path.exists():
                    trace = json.loads(path.read_text())
                    exit_data = trace.get('departure') or {}
                    record.update(start_base=trace.get('start_base'), speed_limited_steps=trace.get('speed_limited_steps'),
                                  reverse_m=exit_data.get('reverse_m'), departure_s=exit_data.get('elapsed_s'),
                                  departed=exit_data.get('passed'), exit_base=exit_data.get('final_base'))
                    if route and record['passed']:
                        advance_route(payload, packet, trace, True)
        except (ValueError, OSError, RuntimeError, KeyError) as exc:
            record.update(passed=False, failures=[str(exc)])
        record['end'] = time.time()
        yield record
        if route and record.get('passed') is False:
            for skipped in names[index+1:]:
                yield dict(model=model, planner=planner, controller=controller, mode=mode,
                           station=skipped, skipped_after=name, domain=domain)
            break


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case', nargs='+', action='extend', required=True, help='model/planner/controller, repeatable')
    parser.add_argument('--mode', nargs='+', choices=['home','route'], default=['home','route'])
    parser.add_argument('--stations', nargs='+', choices=station_names(), help='home retries only, never shorten a route')
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--domain', type=int, default=81)
    parser.add_argument('--jobs', type=int, choices=[1,2,3,4], default=1,
                        help='maximum concurrent worlds, reduced after near or missed heartbeats')
    parser.add_argument('--opening', type=float, default=65.)
    parser.add_argument('--gap', type=int, default=150)
    parser.add_argument('--tuning', type=json.loads, default={})
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--baseline', action='store_true', help='original gate presets without path reserves or axis preference')
    args = parser.parse_args()
    catalog = {f"{name}/{s['planner']}/{s['controller']}": (name, s)
               for name, model in MODELS.items() for s in station_strategies(model, baseline=args.baseline)}
    if not set(args.case) <= catalog.keys() or len(set(args.case)) != len(args.case):
        parser.error('select supported, unique model/planner/controller triples')
    if len(set(args.mode)) != len(args.mode) or not isinstance(args.tuning, dict):
        parser.error('use unique modes and a JSON tuning object')
    if args.stations and (args.mode != ['home'] or len(set(args.stations)) != len(args.stations)):
        parser.error('--stations requires --mode home and unique stations')
    domains = range(args.domain, args.domain+args.jobs)
    if any(d == 87 or not 1 <= d <= 101 for d in domains):
        parser.error('use unused ROS domains 1–101, excluding Studio domain 87')
    args.out.mkdir(parents=True, exist_ok=False)
    (args.out/'settings.json').write_text(json.dumps(vars(args), default=str, indent=2, ensure_ascii=False))

    capacity = BatchCapacity(args.jobs)

    def lane(number):
        failed = 0
        with tempfile.TemporaryDirectory() as tmp, (args.out/f'domain-{number}.jsonl').open('x') as output:
            store = Projects(Path(tmp), Path(tmp)/'runs', [FAB])
            for case in args.case[number-args.domain::args.jobs]:
                for mode in args.mode:
                    for record in experiment(store, args.out, number, *catalog[case], args, mode == 'route',
                                             capacity=capacity):
                        failed += record.get('passed') is False
                        print(json.dumps(record, ensure_ascii=False, allow_nan=False), file=output, flush=True)
                        print(number, case, mode, record['station'], record.get('passed', 'skipped' if
                              'skipped_after' in record else 'preflight'), str(record.get('failures', []))[:90], flush=True)
        return failed

    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        return int(bool(sum(pool.map(lane, domains))))


if __name__ == '__main__':
    raise SystemExit(main())
