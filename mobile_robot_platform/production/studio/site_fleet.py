"""Run the shipped site map through the Studio fleet worker in a separate ROS domain."""
import argparse
import json
from math import pi
from pathlib import Path
import subprocess
import tempfile
from zipfile import ZIP_DEFLATED, ZipFile

from vehicle_core.model import MODELS
from vehicle_core.nav_config import default_strategy
from .fleet_audit import records
from .planar import Trial, command, compile_project, project_leg
from .projects import Draft, Projects, SITE, site_fleet_plan


def example(store, scenario, *, precision=True):
    key = next(k for k, (path, _) in store.sources.items() if path == SITE)
    template = store.template(key)['draft']
    if scenario == 'parallel':
        plan = site_fleet_plan(template, precision=precision)
        return template.model_copy(update=dict(mode='fleet', fleet_plan=plan))
    elif scenario == 'crossing':
        tasks = [('differential', dict(planner='navfn', controller='dwb'), [3.,6.5,0.], [8.,6.5,0.]),
                 ('mecanum', dict(planner='navfn', controller='mppi'), [5.5,4.,pi/2], [5.5,9.,pi/2])]
    elif scenario in ('mixed', 'catalog'):
        tasks = [(model, dict(planner='navfn', controller=controller), [x,6.,0.], [x+2.,6.,0.])
                 for x,model,controller in [(1.5,'differential','dwb'), (6.,'mecanum','mppi'),
                                            (10.5,'orthogonal_omni','mppi'), (15.,'dual_steer','dwb')]]
    else:
        raise ValueError(scenario)
    jobs = [[*start,*goal,len(tasks)-i] for i,(_,_,start,goal) in enumerate(tasks)]
    profiles = [dict(model=model, size=template.size, speed=template.speed, **nav) for model,nav,_,_ in tasks]
    if scenario == 'catalog':
        for profile in profiles:
            preset = default_strategy(MODELS[profile['model']])
            tuning = dict(preset.get('nav_tuning', {}))
            tuning.pop('local_resolution_m', None)
            profile.update(planner=preset['planner'], controller=preset['controller'], nav_tuning=tuning)
    return Draft.model_validate(dict(template.model_dump(), mode='fleet', start=jobs[0][:3], goal=jobs[0][3:6],
                                     fleet_plan=dict(auto=False, zones=[], precision_stop=precision,
                                                     jobs=jobs, profiles=profiles)))


def run(store, draft, folder, domain):
    view, payload, model = compile_project(store, draft)
    packet = project_leg(payload, view['key'], 0)
    folder.mkdir()
    (folder/'project.json').write_text(json.dumps(payload, allow_nan=False))
    spec = Trial(model=model.name, scene='straight', **payload['settings']['navigation'],
                 overrides=payload['settings']['nav_tuning'], precision=payload['precision_stop'])
    # Keep stdin open. The Studio worker treats EOF as a cancellation request.
    with (folder/'worker.log').open('x') as log, subprocess.Popen(
            command(spec, 'project', domain=domain), stdin=subprocess.PIPE,
            stdout=subprocess.PIPE, stderr=log, text=True) as proc:
        proc.stdin.write(json.dumps(packet, allow_nan=False)+'\n')
        proc.stdin.flush()
        for line in proc.stdout:
            if line.startswith('TRACE '):
                (folder/'fleet.json').write_text(line[6:])
            elif not line.startswith(('LIVE ', 'GRID ')):
                log.write(line)
        code = proc.wait()
    (folder/'exit.txt').write_text(str(code))
    if not (folder/'fleet.json').exists():
        raise RuntimeError(f'Worker did not produce a trace. See {folder}/worker.log')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--domain', type=int, default=76)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--cases', choices=['parallel','crossing','mixed','catalog'], nargs='+',
                        default=['parallel','crossing','mixed','catalog'])
    parser.add_argument('--no-precision', action='store_true')
    args = parser.parse_args()
    if not 1 <= args.domain <= 101 or args.domain in (87,98) or len(set(args.cases)) != len(args.cases):
        parser.error('Choose an isolated domain and distinct cases')
    args.out.mkdir(parents=True, exist_ok=False)
    evidence = args.out/'site-fleet.zip'
    with tempfile.TemporaryDirectory() as tmp, ZipFile(evidence, 'x', ZIP_DEFLATED) as archive:
        store = Projects(Path(tmp), Path(tmp)/'runs', [SITE])
        for name in args.cases:
            folder = args.out/name
            print(name, flush=True)
            run(store, example(store, name, precision=not args.no_precision), folder, args.domain)
            for f in ('project.json','fleet.json','exit.txt'):
                archive.write(folder/f, name+'/'+f)
    with ZipFile(evidence) as archive:
        rows = list(records(archive))
    for r in rows:
        print(r['case'], r['robot'], r['readback'], r['passed'], r['final_center_mm'], r['failure'])
    return int(not all(r['passed'] for r in rows))


if __name__ == '__main__':
    raise SystemExit(main())
