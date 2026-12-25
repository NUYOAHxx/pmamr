"""Run isolated multi-chassis Nav2 regressions; keep failed trials in the denominator."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys

from tools.planar_field import FIELDS


from vehicle_core.nav_config import NATIVE_TARGET, NATIVE_RPP_STRAIGHT, native_arrival


# Controlled contrasts only. No results from these probes become chassis defaults.
NATIVE_PROBES = {
    'rpp': NATIVE_RPP_STRAIGHT,
    'mppi': dict(mppi_temperature=.1, mppi_goal_weight=15., mppi_goal_angle_weight=8.,
                 mppi_vx_std=.08, mppi_wz_std=.1),
    'dwb': dict(dwb_forward_ratio=.5, dwb_linear_step_m=.005, dwb_goal_forward_m=.05,
                dwb_path_forward_m=.05, dwb_goal_dist_scale=36.),
}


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
        if trace.get('takeover_m') is not None:
            failures.append('Cancelled navigation is not an arrival')
        if trace.get('navigation_passed') is not True:
            failures.append('Navigation success not confirmed')
        if not precision and 'precision' in trace:
            failures.append('Unexpected post-navigation correction stage')
        if model and trace.get('model') != model:
            failures.append('Trace does not match requested chassis')
        if not failures and tuning.get('terminal_range_m'):
            evidence = trace.get('navigation_outcome') or {}
            if (evidence.get('terminal_active') is not True or
                    not 0 <= evidence.get('center_error_m', 1.) <= tuning.get('goal_xy_m', .00001) or
                    not abs(evidence.get('yaw_error_rad', 1.)) <= tuning.get('goal_yaw_rad', .12) or
                    not 0 <= evidence.get('overshoot_m', 1.) <= 1e-9 or
                    not 0 <= evidence.get('reverse_m', 1.) <= 1e-9):
                failures.append('Missing or invalid direct navigation evidence')
        limit_xy = tuning.get('goal_xy_m', .00001)
        limit_yaw = tuning.get('goal_yaw_rad', .12)
        if not failures and precision:
            dock = trace.get('precision') or {}
            if (trace.get('navigation_passed') is not True or dock.get('passed') is not True
                    or not dock.get('hold_s', 0) >= .5
                    or not 0 <= dock.get('center_error_m', 1) <= limit_xy
                    or not abs(dock.get('yaw_error_rad', 1)) <= limit_yaw):
                failures.append('Missing or invalid precision evidence')
        if not failures and (trace.get('hold_s') != .5 or not trace['samples'] or
                             not 0 <= trace['final_error_m'] <= tuning.get('goal_xy_m',.00001) or not abs(trace['yaw_error_rad']) <= tuning.get('goal_yaw_rad',.12)):
            failures.append('Incomplete stop or pose outside matrix tolerance')
        if not failures and scene == 'project' and not precision:
            pose = trace.get('navigation_outcome') or {}
            if (not 0 <= pose.get('center_error_m', 1) <= limit_xy
                    or not abs(pose.get('yaw_error_rad', 1)) <= limit_yaw):
                failures.append('Final centre or heading outside configured tolerance')
        if code and not failures:
            failures.append('Process failed after trace')
        row['native_target_passed'] = native_arrival(trace.get('navigation_outcome'),
            not failures and not trace.get('entry') and trace.get('navigation_passed') is True and
            trace.get('navigation_readback', {}).get('status') == 'matched' and trace.get('hold_s') == .5 and
            trace.get('native_target_passed') is True, tuning)
        row.update(navigation_outcome=trace.get('navigation_outcome'), model=trace.get('model'), navigation_passed=trace.get('navigation_passed',not failures),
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
    parser.add_argument('--planner', choices=['navfn', 'smac', 'lattice'])
    parser.add_argument('--controller', choices=['dwb', 'mppi', 'rpp', 'nmpc'])
    parser.add_argument('--model',choices=['differential','mecanum','orthogonal_omni','dual_steer','carter'],default='differential')
    parser.add_argument('--tolerance',type=float,choices=[.1,.075,.05,.03,.02,.01],default=.05)
    parser.add_argument('--native', choices=['baseline','probe'], help='Native Nav2 only; fixed 10 micrometre and 0.01 degree target')
    parser.add_argument('--precision',action='store_true')
    args = parser.parse_args()
    if args.native and args.precision:
        parser.error('Native comparison forbids post-action correction')
    args.directory.mkdir()
    cases = [(s, p, c) for s in FIELDS for p in ('navfn', 'smac') for c in ('dwb', 'mppi', 'rpp')
             if (c!='rpp' or args.model in ('carter','differential')) and (c!='nmpc' or args.model == 'dual_steer') and args.scene in (None, s) and args.planner in (None, p) and args.controller in (None, c)]
    if not cases:
        parser.error('Unsupported model and controller')
    rows = []
    for n in range(args.repeat):
        for scene, planner, controller in cases:
            tuning = candidate(planner, controller,args.model,args.tolerance)
            if args.native:
                tuning = dict(NATIVE_TARGET)
                if args.native == 'probe':
                    tuning.update(NATIVE_PROBES[controller])
            path = args.directory/f'{scene}-{planner}-{controller}-{n+1}.json'
            try:
                code = execute(path, scene, planner, controller, tuning,args.model,args.precision)
            except subprocess.TimeoutExpired:
                code = 124
            row = result(path, code, scene, planner, controller, tuning, model=args.model, precision=args.precision)
            if args.native and row['passed'] and not row.get('native_target_passed'):
                row['passed'] = False
                row['failures'].append('Native target not confirmed')
            rows.append(row)
            print(path.stem, 'PASS' if row['passed'] else row['failures'], flush=True)
            tmp = args.directory/'summary.tmp'
            tmp.write_text(json.dumps(dict(schema='planar-v1', native=args.native, model=args.model, planned=len(cases)*args.repeat,
                                           rows=rows), allow_nan=False, indent=2))
            tmp.replace(args.directory/'summary.json')
    return int(not all(r['passed'] for r in rows))


if __name__ == '__main__':
    sys.exit(main())
