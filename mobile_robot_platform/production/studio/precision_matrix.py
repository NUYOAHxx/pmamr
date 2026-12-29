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

from vehicle_core import course
from vehicle_core.model import MODELS
from vehicle_core.nav_config import point_strategies
from .point_matrix import BatchCapacity, GOALS, SCENES, add_scene_argument, selected_sites, trial, trial_passed
from .projects import Projects, SITE
from .scenes import new_fab_layout


def site_map_hashes():
    assets = course.map_assets(json.loads(SITE.read_text()), SITE.parent)
    maps = SITE.parents[1] / 'maps'
    if (assets != dict(map_yaml=maps/'fab_map_true.yaml', map_pgm=maps/'fab_map_true.pgm')
            or course.map_yaml(assets['map_yaml'])['resolution'] != .025):
        raise ValueError('Expected the 25 mm fab_map_true YAML and PGM')
    return {path.name: course.digest(path) for path in assets.values()}


def batch_scene(settings):
    """Recorded IDs must already be canonical. Only CLI input accepts short aliases."""
    scene = settings.get('scene', 'fab')
    sites = settings.get('site')
    if (scene not in SCENES or not isinstance(sites, list) or not sites
            or any(s not in GOALS for s in sites) or selected_sites(scene, sites) != sites):
        raise ValueError('Invalid scene or recorded site IDs')
    if scene == 'site':
        if settings.get('layout') is not None or settings.get('map_hashes') != site_map_hashes():
            raise ValueError('Site map hashes or layout do not match fab_map_true')
    else:
        layout = settings.get('layout')
        if (settings.get('map_hashes') is not None
                or layout is not None and (not isinstance(layout, dict) or layout.get('grid_mm') != 25)):
            raise ValueError('Invalid map hashes or layout for synthetic FAB')
    return scene


def check_record(settings, row):
    if (row.get('scene', 'fab') != settings.get('scene', 'fab') or row.get('site') not in settings['site']
            or row.get('map_hashes', settings.get('map_hashes')) != settings.get('map_hashes')
            or row.get('layout', settings.get('layout')) != settings.get('layout')
            or settings.get('mode') not in (None, row.get('mode'))
            or settings.get('retry_mode') not in (None, row.get('mode'))):
        raise ValueError('Record does not match the batch scene, map, sites or mode')


def cases(sites):
    for site in sites:
        for model, vehicle in MODELS.items():
            for strategy in point_strategies(vehicle):
                for mode in ('off', 'on'):
                    yield model, strategy, site, mode


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    add_scene_argument(parser)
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
    try:
        args.site = selected_sites(args.scene, args.site)
    except ValueError as exc:
        parser.error(str(exc))
    if args.retry_mode and not args.retry:
        parser.error('--retry-mode requires --retry')
    domains = range(args.domain, args.domain+args.jobs)
    if any(d == 87 or not 1 <= d <= 101 for d in domains):
        parser.error('use isolated domains 1–101, excluding Studio domain 87')
    previous = set()
    layout = map_hashes = None
    if args.scene == 'fab':
        layout = new_fab_layout().model_dump(mode='json')
    else:
        map_hashes = site_map_hashes()
    if args.retry:
        settings = args.retry/'settings.json'
        saved = json.loads(settings.read_text()) if settings.is_file() else {}
        # Older FAB evidence recorded only the layout. A missing layout alone
        # cannot identify the site map or establish that its pixels match.
        try:
            scene = batch_scene(saved)
        except ValueError as exc:
            parser.error(str(exc))
        if scene != args.scene or saved.get('layout') != layout or saved.get('map_hashes') != map_hashes:
            parser.error('retry needs the same --scene and recorded layout or map hashes')
        for file in args.retry.glob('domain-*.jsonl'):
            for row in map(json.loads, file.read_text().splitlines()):
                try:
                    check_record(saved, row)
                except ValueError as exc:
                    parser.error(str(exc))
                failed = row.get('passed') is False or (scene == 'site' and row.get('platform_passed') is False)
                if failed and (not args.retry_mode or args.retry_mode == row['mode']):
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
    (args.out/'settings.json').write_text(json.dumps(dict(vars(args), layout=layout, map_hashes=map_hashes,
                                                         total=tasks.qsize()), default=str))

    capacity = BatchCapacity(args.jobs)

    def lane(domain):
        failed = 0
        with tempfile.TemporaryDirectory() as tmp, (args.out/f'domain-{domain}.jsonl').open('x') as log:
            store = Projects(Path(tmp), Path(tmp)/'runs', [SCENES[args.scene]])
            while True:
                try:
                    model, strategy, site, mode = tasks.get_nowait()
                except Empty:
                    return failed
                start = time.time()
                key, row = trial(store, model, strategy, site, mode, {}, 1, args.out, domain,
                                 check=args.check, capacity=capacity)
                if map_hashes:
                    row['map_hashes'] = map_hashes
                row.update(begin=start, end=time.time(), domain=domain, preset=strategy['nav_tuning'],
                           name=strategy['name'], preset_precision=strategy['precision_stop'])
                print(json.dumps(row, allow_nan=False, ensure_ascii=False), file=log, flush=True)
                ok = row.get('preflight') is True if args.check else trial_passed(row)
                failed += not ok
                reason = row.get('failures') or (row.get('acceptance') or {}).get('reason', '')
                print(domain, key, ok, str(reason)[:110], flush=True)
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        return int(bool(sum(pool.map(lane, domains))))


if __name__ == '__main__':
    raise SystemExit(main())
