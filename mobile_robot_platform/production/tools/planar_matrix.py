"""Run isolated multi-chassis Nav2 regressions; keep failed trials in the denominator."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys

from tools.planar_field import FIELDS


def candidate(planner, controller, model='differential', tolerance=.05):
    # Experimental profiles, not production defaults or safety calibration.
    values = {'goal_stopped': 1, 'goal_xy_m': tolerance}
    if model not in ('differential', 'carter'):
        values['travel_mode'] = 1
    if controller == 'rpp':
        values['rpp_approach_dist_m'] = 1.4
    if controller == 'dwb' and (planner == 'navfn' or model != 'differential'):
        values.update(dwb_forward_ratio=.5, dwb_goal_dist_scale=36, dwb_obstacle_scale=.12, dwb_goal_forward_m=.05, dwb_path_forward_m=.05)
    if (planner, controller) == ('smac', 'rpp'):
        values['hybrid_forward'] = 1
    return values


def diagnose(trace):
    """Report observations, not a causal attribution to a particular plugin."""
    if not trace.get('failures') or not trace.get('samples'):
        return None
    last = dict(zip(trace['columns'], trace['samples'][-1]))
    for layer in ('output', 'smooth', 'nav'):
        age = last.get(layer+'_age_s')
        if age is None or age > .2:
            return layer+' stale or missing'
    for prefix, label in (('nav_', 'controller'), ('smooth_', 'smoother'), ('', 'output')):
        if abs(last[prefix+'v']) <= .001 and abs(last[prefix+'w']) <= .001:
            return label+' near zero at last sample'
    return 'moving at last sample'


def result(path, code, scene, planner, controller, tuning, *, model=None, precision=False):
    row = dict(scene=scene, planner=planner, controller=controller, tuning=tuning,
               trace=path.name, exit_code=code, passed=False)
    try:
        trace = json.loads(path.read_text())
        if any(trace[k] != row[k] for k in ('scene', 'planner', 'controller', 'tuning')):
            raise ValueError('Trace does not match requested configuration')
        failures = list(trace['failures'])
        if model and trace.get('model') != model:
            failures.append('Trace does not match requested chassis')
        if not failures and precision:
            dock = trace.get('precision') or {}
            if (trace.get('navigation_passed') is not True or dock.get('passed') is not True
                    or not dock.get('hold_s', 0) >= .5 or not 0 <= dock.get('center_error_m', 1) <= .003
                    or not abs(dock.get('yaw_error_rad', 1)) <= 3.141592653589793 / 60):
                failures.append('Missing or invalid precision evidence')
        if not failures and (trace.get('hold_s') != .5 or not trace['samples'] or
                             not 0 <= trace['final_error_m'] <= tuning.get('goal_xy_m',.1) or not abs(trace['yaw_error_rad']) <= tuning.get('goal_yaw_rad',.12)):
            failures.append('Incomplete stop or pose outside matrix tolerance')
        if code and not failures:
            failures.append('Process failed after trace')
        row.update(model=trace.get('model'), navigation_passed=trace.get('navigation_passed',not failures),
                   precision={k:v for k,v in trace.get('precision',{}).items() if k!='samples'}, passed=not failures, failures=failures, observation=diagnose(trace),
                   monitor_events=trace.get('monitor_events', []), final_error_m=trace['final_error_m'],
                   yaw_error_rad=trace['yaw_error_rad'], elapsed_s=trace.get('elapsed_s'), coast_m=trace.get('coast_m'))
    except (KeyError, TypeError, ValueError, OSError) as exc:
        row['failures'] = [str(exc)]
    return row


def execute(path, scene, planner, controller, tuning, model, precision):
    args = [sys.executable, '-m', 'tools.nav2_planar', '--scene', scene, '--planner', planner,
            '--controller', controller, '--hold', '.5', '--output', str(path), '--tuning', json.dumps(tuning)]
    args += ['--model', model]
    if precision:
        args.append('--precision')
    with path.with_suffix('.log').open('x') as log:
        proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            return proc.wait(timeout=150)
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--repeat', type=int, choices=range(1, 21), default=1)
    parser.add_argument('--scene', choices=list(FIELDS))
    parser.add_argument('--planner', choices=['navfn', 'smac'])
    parser.add_argument('--controller', choices=['dwb', 'mppi', 'rpp'])
    parser.add_argument('--model',choices=['differential','mecanum','orthogonal_omni','dual_steer','carter'],default='differential')
    parser.add_argument('--tolerance',type=float,choices=[.1,.075,.05,.03,.02,.01],default=.05)
    parser.add_argument('--precision',action='store_true')
    args = parser.parse_args()
    args.directory.mkdir()
    cases = [(s, p, c) for s in FIELDS for p in ('navfn', 'smac') for c in ('dwb', 'mppi', 'rpp')
             if (c!='rpp' or args.model in ('carter','differential')) and args.scene in (None, s) and args.planner in (None, p) and args.controller in (None, c)]
    if not cases:
        parser.error('Unsupported model and controller')
    rows = []
    for n in range(args.repeat):
        for scene, planner, controller in cases:
            tuning = candidate(planner, controller,args.model,args.tolerance)
            path = args.directory/f'{scene}-{planner}-{controller}-{n+1}.json'
            try:
                code = execute(path, scene, planner, controller, tuning,args.model,args.precision)
            except subprocess.TimeoutExpired:
                code = 124
            row = result(path, code, scene, planner, controller, tuning, model=args.model, precision=args.precision)
            rows.append(row)
            print(path.stem, 'PASS' if row['passed'] else row['failures'], flush=True)
            tmp = args.directory/'summary.tmp'
            tmp.write_text(json.dumps(dict(schema='planar-v1', model=args.model, planned=len(cases)*args.repeat,
                                           rows=rows), allow_nan=False, indent=2))
            tmp.replace(args.directory/'summary.json')
    return int(not all(r['passed'] for r in rows))


if __name__ == '__main__':
    sys.exit(main())
