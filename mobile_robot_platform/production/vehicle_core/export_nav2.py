"""Generate complete, standalone parameter files for the default fleet models."""
import argparse
from pathlib import Path
from types import SimpleNamespace

from vehicle_core.carter import navigation_model
from vehicle_core.model import MODELS
from vehicle_core.nav_config import CONTROLLER_PACKAGES, DEFAULT_PLANNERS, nav_parameters, parameter_yaml, strategy_catalog


OUTPUT = Path(__file__).resolve().parents[1] / 'configs' / 'nav2'


def catalog():
    for model in (*MODELS.values(), navigation_model()):
        for planner in (*DEFAULT_PLANNERS, 'lattice'):
            for controller in CONTROLLER_PACKAGES:
                if controller == 'rpp' and model.holonomic:
                    continue
                if controller == 'nmpc' and model.name != 'dual_steer':
                    continue
                choice = {'planner': planner, 'controller': controller}
                entry = next((item for item in strategy_catalog(model)
                              if item['planner'] == planner and item['controller'] == controller), None)
                settings = {'navigation': choice}
                if entry and entry.get('nav_tuning'):
                    settings['nav_tuning'] = dict(entry['nav_tuning'])
                case = SimpleNamespace(model=model, settings=settings,
                                       frame=lambda name: f'robot01/{name}')
                path = Path(model.name) / f'{planner}_{controller}.yaml'
                yield path, parameter_yaml(nav_parameters(case))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='Check generated files without writing')
    args = parser.parse_args()
    files = dict(catalog())
    if args.check:
        errors = set(OUTPUT.glob('*/*.yaml')) - {OUTPUT / path for path in files}
        for path, contents in files.items():
            target = OUTPUT / path
            if not target.is_file() or target.read_text(encoding='utf-8') != contents:
                errors.add(target)
        if errors:
            raise SystemExit('Unexpected, missing or stale parameters:\n' + '\n'.join(map(str, sorted(errors))))
    else:
        for path, contents in files.items():
            target = OUTPUT / path
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text(contents, encoding='utf-8')
    print(f'{len(files)} Nav2 YAML files {"verified" if args.check else "generated"} in {OUTPUT}')


if __name__ == '__main__':
    main()
