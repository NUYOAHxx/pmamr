"""Paired on/off trials for every supported single-point Studio preset.

Each lane uses a fresh store and an independent ROS domain. No project writes.
Only the requested precision_stop toggle changes. The Studio compiler may
therefore choose different handoff tolerances, recorded separately for each mode.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
from queue import Empty, Queue
import tempfile
import time

from vehicle_core.model import MODELS
from vehicle_core.nav_config import point_strategies
from .point_matrix import BatchCapacity, GOALS, trial
from .projects import Projects, FAB
from .scenes import new_fab_layout


def cases(sites):
    for site in sites:
        for model, vehicle in MODELS.items():
            for strategy in point_strategies(vehicle):
                for mode in ('off', 'on'):
                    yield model, strategy, site, mode


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--site', choices=GOALS, nargs='+', action='extend')
    parser.add_argument('--domain', type=int, default=65)
    parser.add_argument('--jobs', type=int, choices=range(1, 5), default=2,
                        help='maximum concurrent worlds, reduced after near or missed heartbeats')
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--mode', choices=('on', 'off'), help='restrict trials to one precision setting')
    parser.add_argument('--retry', type=Path, help='run only failed trials from an earlier output directory')
    parser.add_argument('--retry-mode', choices=('off', 'on'), help='restrict retries to one precision switch setting')
    args = parser.parse_args()
    args.site = args.site or ['open', 'near']
    if args.retry_mode and not args.retry:
        parser.error('--retry-mode requires --retry')
    domains = range(args.domain, args.domain+args.jobs)
    if any(d == 87 or not 1 <= d <= 101 for d in domains) or len(set(args.site)) != len(args.site):
        parser.error('use unique sites and isolated domains 1–101, excluding Studio domain 87')
    previous = set()
    layout = new_fab_layout().model_dump(mode='json')
    if args.retry:
        settings = args.retry/'settings.json'
        if not settings.exists() or json.loads(settings.read_text()).get('layout') != layout:
            parser.error('retry needs an earlier run with the same recorded FAB layout')
        for file in args.retry.glob('domain-*.jsonl'):
            for row in map(json.loads, file.read_text().splitlines()):
                if row.get('passed') is False and (not args.retry_mode or args.retry_mode == row['mode']):
                    previous.add((row['model'], row['planner'], row['controller'], row['site'], row['mode']))
        if not previous:
            parser.error('no failed records to retry')
    tasks = Queue()
    for m, s, site, mode in cases(args.site):
        if args.mode and mode != args.mode:
            continue
        if not previous or (m, s['planner'], s['controller'], site, mode) in previous:
            tasks.put((m, s, site, mode))
    if tasks.empty():
        parser.error('no matching failed records for the requested sites and combinations')
    args.out.mkdir(parents=True, exist_ok=False)
    (args.out/'settings.json').write_text(json.dumps(dict(vars(args), layout=layout, total=tasks.qsize()), default=str))

    capacity = BatchCapacity(args.jobs)

    def lane(domain):
        failed = 0
        with tempfile.TemporaryDirectory() as tmp, (args.out/f'domain-{domain}.jsonl').open('x') as log:
            store = Projects(Path(tmp), Path(tmp)/'runs', [FAB])
            while True:
                try:
                    model, strategy, site, mode = tasks.get_nowait()
                except Empty:
                    return failed
                start = time.time()
                key, row = trial(store, model, strategy, site, mode, {}, 1, args.out, domain,
                                 check=args.check, capacity=capacity)
                row.update(begin=start, end=time.time(), domain=domain, preset=strategy['nav_tuning'],
                           name=strategy['name'], preset_precision=strategy['precision_stop'])
                print(json.dumps(row, allow_nan=False, ensure_ascii=False), file=log, flush=True)
                ok = row.get('preflight' if args.check else 'passed') is True
                failed += not ok
                print(domain, key, ok, str(row.get('failures', []))[:110], flush=True)
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        return int(bool(sum(pool.map(lane, domains))))


if __name__ == '__main__':
    raise SystemExit(main())
