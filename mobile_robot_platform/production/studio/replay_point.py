"""Repeat a finished Studio point preview from its frozen packet, without loading a live draft."""
import argparse
import json
import os
from pathlib import Path

from tools.check_planar import verify_sources
from tools.planar_matrix import result
from vehicle_core.model import load_model

from .planar import Trial, project_leg
from .planar_evidence import verify_project_trace
from .point_matrix import measurement, run
from .precision_report import verify_readback, write
from .rehearsal import project_key
from .slice_matrix import failure_stage


def frozen_point(summary, payload):
    key = project_key(payload)
    if (summary.get('state') != 'finished' or summary.get('planned') != 1 or len(summary['rows']) != 1
            or summary['project']['key'] != key or payload.get('members') or payload.get('continuous')
            or len(payload['stops']) != 1 or payload.get('station_flags') != [False]):
        raise ValueError('需要已完成、快照一致的单车单点预演')
    settings = payload['settings']
    packet = project_leg(payload, key, 0)
    spec = Trial(model=load_model(payload['vehicle']).name, scene='straight',
                 precision=bool(payload['precision_stop']), overrides=settings['nav_tuning'],
                 **settings['navigation'])
    # The generic fixture scene and tolerance are never passed to project runs.
    recorded = summary['spec']
    if (recorded.get('scene') != 'project' or recorded.get('motion') or recorded.get('use_candidate')
            or any(recorded[k] != getattr(spec, k) for k in ('model', 'planner', 'controller', 'precision', 'overrides'))):
        raise ValueError('原始预演参数与快照不符')
    return packet, spec


def compare(folder, output, domain):
    summary = json.loads((folder/'summary.json').read_text())
    packet, trial = frozen_point(summary, json.loads((folder/'project.json').read_text()))
    original = summary['rows'][0]
    before = folder/'1-project.json'
    if original.get('trace') != before.name or before.is_symlink():
        raise ValueError('单点原始轨迹不符')
    after = output/(folder.name+'.json')
    for kind, path in (('original', before), ('repeat', after)):
        if kind == 'original':
            row = result(path, original['exit_code'], 'project', trial.planner, trial.controller,
                         trial.overrides, model=trial.model, precision=trial.precision)
            if (row['passed'], row['failures']) != (original['passed'], original['failures']):
                raise ValueError(f'历史记录与原始轨迹判定不一致 {folder.name}')
        else:
            row = run(path, packet, trial, domain)
        trace = json.loads(path.read_text())
        verify_project_trace(trace, packet, row['passed'])
        audit = verify_readback(trace, dict(row, key=packet['key']))
        measured = measurement(row)
        stage = failure_stage(measured, trace)
        gate = bool(packet.get('entry'))
        final = measured['final'] if not gate or measured['precision_started'] else {}
        yield dict(job=folder.name, batch=kind, project_key=packet['key'], model=trial.model,
                   planner=trial.planner, controller=trial.controller, precision_requested=trial.precision,
                   grid_mm=packet['resolution']*1000,
                   local_mm=audit['observed']['local_costmap/local_costmap.resolution']*1000,
                   readback=audit['status'], stage=stage, passed=row['passed'], path_points=row['path_points'],
                   failure=(row['failures'] or [''])[0].split(' {')[0],
                   navigation_reference='gate' if gate else 'target',
                   navigation_mm=measured['navigation']['center_mm'], navigation_deg=measured['navigation']['yaw_deg'],
                   precision_started=measured['precision_started'], corrected=measured['corrected'],
                   final_mm=final.get('center_mm'), final_deg=final.get('yaw_deg'),
                   hold_s=measured['hold_s'], max_gap_ms=measured['max_sample_gap_ms'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folders', type=Path, nargs='+', help='Studio planar job directories, one per finished point run')
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--domain', type=int, default=85)
    args = parser.parse_args()
    if args.domain == 87 or not 1 <= args.domain <= 101:
        parser.error('use an isolated ROS domain in 1–101, excluding Studio domain 87')
    if len({p.name for p in args.folders}) != len(args.folders) or any(
            args.out.resolve().is_relative_to(p.resolve()) for p in args.folders):
        parser.error('choose distinct jobs and a new output directory outside the original jobs')
    if container := os.getenv('MRP_PLANAR_CONTAINER'):
        verify_sources(container, os.getenv('MRP_PLANAR_ROOT', '/check'))
    args.out.mkdir(parents=True, exist_ok=False)
    rows = []
    for folder in args.folders:
        for item in compare(folder, args.out, args.domain):
            print(item['job'][:8], item['batch'], item['stage'], item['failure'], flush=True)
            rows.append(item)
    write(args.out/'comparison.csv', rows)
    return int(any(not row['passed'] for row in rows if row['batch'] == 'repeat'))


if __name__ == '__main__':
    raise SystemExit(main())
