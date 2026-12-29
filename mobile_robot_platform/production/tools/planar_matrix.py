"""Run isolated multi-chassis Nav2 regressions; keep failed trials in the denominator."""
from itertools import pairwise
import argparse
from functools import lru_cache
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys

from tools.planar_field import FIELDS, HEARTBEAT_S, PROJECT_HOLD_S, trial_model
from vehicle_core.model import Pose, load_model
from vehicle_core.nav_config import (DEFAULT_PLANNERS, NATIVE_TARGET, NATIVE_RPP_STRAIGHT, POINT_PROFILES, arrival_limits,
                                     is_official_controller, native_arrival, planner_parameters, within_target)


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
        values['travel_mode'] = 2 if controller == 'graceful' else 1
    if controller == 'graceful':
        values['hybrid_forward'] = 1
    if controller == 'rpp':
        values['rpp_approach_dist_m'] = 1.4
    if controller == 'dwb' and (planner == 'navfn' or model != 'differential'):
        values.update(dwb_forward_ratio=.5, dwb_goal_dist_scale=36, dwb_obstacle_scale=.12, dwb_goal_forward_m=.05, dwb_path_forward_m=.05)
    if (planner, controller) == ('smac', 'rpp'):
        values['hybrid_forward'] = 1
    return values


def progress_evidence(trace):
    """Summarize the last observed allowance interval, not Nav2's internal baseline."""
    samples = trace.get('samples', [])
    observed = (trace.get('navigation_readback') or {}).get('observed', {})
    prefix = 'controller_server.progress_checker.'
    window = observed.get(prefix+'movement_time_allowance')
    radius = observed.get(prefix+'required_movement_radius')
    if (not trace.get('failures') or not window or radius is None or len(samples) < 2
            or observed.get(prefix+'plugin') != 'nav2_controller::SimpleProgressChecker'):
        return None
    end = samples[-1][0]
    tail = [s for s in samples if s[0] >= end-window]
    if len(tail) < 2:
        return None
    start, x, y = tail[0][:3]
    cursor, action, active = start, None, 0.
    for event in trace.get('monitor_events') or []:
        t = event['seconds']
        if t > end:
            break
        if action and t > cursor:
            active += t-cursor
        cursor, action = max(cursor, t), event['action']
    if action:
        active += end-cursor
    columns = trace['columns']
    def peak(key):
        if key not in columns:
            return None
        i = columns.index(key)
        return max((abs(s[i]) for s in tail if s[i] is not None), default=None)
    return dict(duration_s=end-start, allowance_s=window, radius_m=radius,
                displacement_m=max(math.hypot(s[1]-x, s[2]-y) for s in tail),
                rotation_deg=math.degrees(sum(abs(math.remainder(b[3]-a[3], math.tau))
                                              for a,b in pairwise(tail))),
                intervention_s=active if action is not None else None,
                peaks=[peak(k) for k in ('nav_v', 'smooth_v', 'output_v', 'v')])


def diagnose(trace):
    """Report observations, not a causal attribution to a particular plugin."""
    if not trace.get('failures') or not trace.get('samples'):
        return None
    last = dict(zip(trace['columns'], trace['samples'][-1], strict=True))
    for layer in ('output', 'smooth', 'nav'):
        age = last.get(layer+'_age_s')
        if age is None or age > .2:
            return layer+' stale or missing'
    for prefix, label in (('nav_', 'controller'), ('smooth_', 'smoother'), ('output_', 'output'), ('', 'vehicle')):
        if last.get(prefix+'v') is None or last.get(prefix+'w') is None:
            continue
        if abs(last[prefix+'v']) <= .001 and abs(last[prefix+'w']) <= .001:
            return label+' near zero at last sample'
    return 'moving at last sample'


CONTROLLERS = {
    'dwb': 'dwb_core::DWBLocalPlanner',
    'rpp': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
    'mppi': 'nav2_mppi_controller::MPPIController',
    'graceful': 'nav2_graceful_controller::GracefulController',
    'nmpc': 'mrp_terminal::NmpcController',
}


def line_metrics(trace, model, start, end):
    """Measure the middle half of a *known* aisle in map coordinates before docking."""
    (x0, y0), (x1, y1) = start, end
    dx, dy = x1-x0, y1-y0
    length = math.hypot(dx, dy)
    tx, ty = dx/length, dy/length
    heading = math.atan2(ty, tx)
    from vehicle_core.model import wrap
    t, x, y, yaw, v, vy = (trace['columns'].index(k) for k in ('seconds','x','y','yaw','v','vy'))
    errors, lateral, course = [], [], []
    distance = aligned = reverse = stopped = 0.
    # Direction on the floor is independent of forward/reverse gear. Clip each
    # centre displacement at both section boundaries so repeated shuttling
    # cannot masquerade as a completed crossing.
    samples = trace['samples']
    previous = last_time = None
    entered = traversed = False
    against_path = 0.
    for b in samples:
        p = model.center(Pose(b[x], b[y], b[yaw]))
        along = ((p.x-x0)*tx + (p.y-y0)*ty)/length
        entered |= along <= .25
        traversed |= entered and along >= .75
        clipped = min(.75, max(.25, along)) * length
        if previous is not None:
            against_path += max(0., previous - clipped)
        previous = clipped
        dt = b[t] - last_time if last_time is not None else 0.
        last_time = b[t]
        if dt <= 0. or not .25 <= along <= .75:
            continue
        lateral.append(1000*abs((p.x-x0)*ty - (p.y-y0)*tx))
        speed = math.hypot(b[v], b[vy])
        if speed < .05:
            stopped += dt
            continue
        angle = abs(math.degrees(wrap(p.yaw-heading)))
        errors.append(angle)
        course.append(abs(math.degrees(wrap(p.yaw + math.atan2(b[vy], b[v])-heading))))
        distance += dt*speed
        if angle <= 5 and b[v] > 0:
            aligned += dt*speed
        if b[v] < 0:
            reverse += dt*speed
    def p95(values):
        return sorted(values)[math.ceil(len(values)*.95)-1] if values else None
    return dict(samples=len(errors), distance_m=distance, heading_p95_deg=p95(errors),
                heading_max_deg=max(errors, default=None), course_p95_deg=p95(course),
                cross_track_p95_mm=p95(lateral), stopped_s=stopped, reverse_m=reverse,
                traversed=traversed, against_path_m=against_path,
                forward_within_5deg=aligned/distance if distance else None)


def straight_plan_metrics(trace, model):
    """A turn has no single reference direction. Only summarize long straight paths."""
    plan = trace.get('plan')
    if not model.holonomic or not plan or len(plan) < 2:
        return None
    (x0, y0), (x1, y1) = plan[0], plan[-1]
    length = math.hypot(x1-x0, y1-y0)
    if length < 4. or sum(math.dist(a, b) for a, b in pairwise(plan)) > 1.05*length:
        return None
    if any(abs((x-x0)*(y1-y0) - (y-y0)*(x1-x0)) > .05*length for x, y in plan):
        return None
    yaw = math.atan2(y1-y0, x1-x0)
    a, b = model.center(Pose(x0, y0, yaw)), model.center(Pose(x1, y1, yaw))
    row = line_metrics(trace, model, (a.x, a.y), (b.x, b.y))
    return row if row['traversed'] and row['samples'] and row['distance_m'] >= .45*length else None


def runtime_evidence(trace, passed):
    """Use the active node readback and recorded commands, including on failed runs."""
    audit = trace.get('navigation_readback') or {}
    observed = audit.get('observed', {})
    plugin = observed.get('controller_server.FollowPath.plugin')
    planner = observed.get('planner_server.GridBased.plugin')
    cruise = observed.get('controller_server.FollowPath.cruise_plugin')
    options = trace['tuning']
    controller = trace['controller']
    model = trial_model(trace['model'], {}) if trace.get('model') else None
    expected = CONTROLLERS[controller]
    if options.get('terminal_range_m') and model:
        expected = (CONTROLLERS['nmpc'] if model.name == 'dual_steer' else
                    'mrp_terminal::OmniController' if model.holonomic else 'mrp_terminal::Controller')
    matched = bool(model and audit.get('status') == 'matched' and not any(
                   audit.get(k) for k in ('errors', 'missing', 'differences')) and plugin == expected and
                   planner == planner_parameters(model, trace, options)['plugin'])
    if expected.startswith('mrp_terminal::'):
        matched = matched and cruise == CONTROLLERS['mppi' if controller == 'nmpc' else controller]
    # Historical evidence only. New runs no longer launch a second controller.
    maneuver = observed.get('controller_server.Maneuver.plugin')
    if 'travel_changes' in trace:
        matched = matched and maneuver == expected
        if expected.startswith('mrp_terminal::'):
            matched = matched and observed.get('controller_server.Maneuver.cruise_plugin') == cruise
    confirmed = (passed and matched and trace.get('navigation_passed') is True and
                 trace.get('near_handoff') is None and trace.get('nav2_action_succeeded', True) is True and
                 trace.get('hold_s', 0) >= .5 and trace.get('takeover_m') is None and
                 not trace.get('clearance_failure') and not trace.get('failures'))
    navigation = native_arrival(trace.get('navigation_outcome'), confirmed and is_official_controller(plugin), options,
                                trace.get('arrival_profile'))
    strict = navigation and not trace.get('entry') and 'precision' not in trace
    axis_critic = any(name.startswith('MrpAxis') for name in observed.get('controller_server.FollowPath.critics', []))
    native = (strict and 'travel_changes' not in trace and 'grid_link' not in trace and not trace.get('peer_brakes')
              and not (trace.get('navigation_guard') or {}).get('limited') and not trace.get('approach_path')
              and 'pivot_chord' not in trace and 'controller_turn' not in trace
              and 'heading_correction' not in trace and not axis_critic
              and not trace.get('drive_response') and not (trace.get('direction_audit') or {}).get('rerouted') and not trace.get('speed_limited_steps') and not trace.get('final_segment_sampled') and
              not planner.startswith('mrp_terminal::') and is_official_controller(plugin))
    def costmap_values(scope):
        prefix = f'{scope}_costmap/{scope}_costmap.'
        return {k[len(prefix):]: v for k, v in observed.items() if k.startswith(prefix)} or None
    data = dict(path_points=len(trace.get('plan') or []), axis_critic=axis_critic,
                navigation_guard=trace.get('navigation_guard'),
                controller_turn=trace.get('controller_turn'),
                speed_limited_steps=trace.get('speed_limited_steps'),
                peak_lateral_mps=trace.get('peak_lateral_mps'),
                straight_plan=trace.get('straight_plan'), longest_step=trace.get('longest_step'),
                local_costmap_readback=costmap_values('local'),
                global_costmap_readback=costmap_values('global'), readback_checked=audit.get('checked'),
                readback_missing=audit.get('missing'), readback_differences=audit.get('differences'),
                readback_status=audit.get('status'), plugins_matched=matched,
                planner_plugin=planner, controller_plugin=plugin, cruise_plugin=cruise,
                strict_navigation_passed=navigation, strict_target_passed=strict, native_target_passed=native,
                final_segment_sampled=trace.get('final_segment_sampled', False))
    if trace.get('approach_path'):
        data['approach_run_in_m'] = trace['approach_path']['run_in_m']
    if 'heading_correction' in trace:
        data['heading_correction'] = trace['heading_correction']
    if trace.get('plan') and trace.get('goal'):
        # Both are in map coordinates at the Nav2 base reference, including station gates.
        endpoint = trace.get('planner_endpoint_m') or trace['plan'][-1][:2]
        data['planner_endpoint_error_m'] = math.dist(endpoint, trace['goal'][:2])
        if 'grid_link' in trace:
            data['grid_link'] = trace['grid_link']
        if 'pivot_chord' in trace:
            data['pivot_chord'] = trace['pivot_chord']
        if 'planner_endpoint_center_error_m' in trace:
            data['planner_endpoint_center_error_m'] = trace['planner_endpoint_center_error_m']
        if 'planner_endpoint_yaw_rad' in trace and len(trace['goal']) >= 3:
            data['planner_endpoint_yaw_error_rad'] = math.remainder(
                trace['planner_endpoint_yaw_rad'] - trace['goal'][2], math.tau)
    if expected == CONTROLLERS['nmpc']:
        end = trace['samples'][-1][0] if trace.get('samples') else -1
        modes = [sample[7] for sample in trace.get('steering', [])
                 if len(sample) == 8 and sample[7] in (0, 1, 2) and
                 all(isinstance(v, (int, float)) and math.isfinite(v) for v in sample) and
                 0 <= sample[0] <= end]
        data['steering_modes'] = dict(nmpc=modes.count(0), fine=modes.count(1), fallback=modes.count(2),
            takeovers=sum(mode == 2 and (i == 0 or modes[i-1] != 2) for i, mode in enumerate(modes)))
    if 'travel_changes' in trace:
        data.update(travel_changes=trace['travel_changes'], maneuver_plugin=maneuver)
    return data


def settled_failures(base_error, yaw_error, outcome, controller, checker, options, *, profile=None, final=False,
                     handoff=False):
    """Check the Nav2 base pose and the independent chassis-centre contract."""
    xy = options.get('goal_xy_m', checker['xy_goal_tolerance'])
    yaw = options.get('goal_yaw_rad', checker['yaw_goal_tolerance'])
    # With a reserve, Nav2 checks the path end more tightly than the original goal.
    base_xy = xy if options.get('path_xy_reserve_m') else min(xy, checker['xy_goal_tolerance'])
    base_yaw = yaw if options.get('path_yaw_reserve_rad') else min(yaw, checker['yaw_goal_tolerance'])
    failures = []
    if not (0 <= base_error <= base_xy and abs(yaw_error) <= base_yaw):
        failures.append('settled pose outside tolerance')
    centre, angle = outcome['center_error_m'], outcome['yaw_error_rad']
    point = final and profile in POINT_PROFILES
    # Explicit centre budgets and terminal controllers own an extra centre check.
    # A tiny Nav2 checker alone only constrains base_link for ordinary point jobs.
    budget = (controller == 'nmpc' or options.get('terminal_range_m')
              or (controller == 'rpp' and options.get('rpp_center_budget'))
              or (not handoff and not point and xy <= NATIVE_TARGET['goal_xy_m']))
    if budget and not 0 <= centre <= xy:
        failures.append('Centre outside requested navigation tolerance')
    if budget and not abs(angle) <= yaw:
        failures.append('Heading outside requested navigation tolerance')
    if final and not failures:
        if point and not within_target(centre, angle, profile):
            xy, yaw = arrival_limits(profile)
            failures.append(f'Project final centre or heading outside {xy*1000:.3g} mm / '
                            f'{math.degrees(yaw):.3g} degree target')
        elif not point and not (0 <= centre <= xy and abs(angle) <= yaw):
            failures.append('Final centre or heading outside configured tolerance')
    return failures


def handoff_failures(trace):
    """Recheck the same project stop before insertion and during offline replay."""
    near = trace.get('near_handoff') is not None
    if (trace.get('failures') or (not near and (trace.get('navigation_passed') is not True
            or trace.get('nav2_action_succeeded', True) is not True))
            or trace.get('takeover_m') is not None or trace.get('clearance_failure')
            or trace.get('arrival_profile')):
        return ['Navigation failed or incompatible with precision handoff']
    samples, cols = trace.get('samples') or [], trace.get('columns') or []
    commands = trace.get('commands') or {}
    if any(not commands.get(topic, 0) > 0 for topic in ('cmd_vel_nav', 'cmd_vel_smoothed', 'cmd_vel')):
        return ['Incomplete velocity chain before precision handoff']
    success, settle = trace.get('elapsed_s'), trace.get('settle_s')
    goal, at = trace.get('goal') or [], trace.get('at_cancel' if near else 'at_success') or {}
    if (not samples or len(goal) != 3 or cols[:6] != ['seconds', 'x', 'y', 'yaw', 'v', 'w']
            or 'vy' not in cols or trace.get('hold_s') != PROJECT_HOLD_S
            or any(type(t) not in (float, int) or not 0 <= t < math.inf for t in (success, settle))):
        return ['Missing project handoff or stop evidence']
    lateral = cols.index('vy')
    output = [cols.index(key) for key in ('output_v', 'output_w', 'output_vy') if key in cols]
    if (any(len(s) != len(cols) or not all(math.isfinite(s[i]) for i in (0, 1, 2, 3, 4, 5, lateral))
            for s in samples) or any(not 0 < b[0]-a[0] <= HEARTBEAT_S for a,b in pairwise(samples))):
        return ['Invalid project handoff samples or heartbeat']
    action = next((s for s in reversed(samples) if s[0] <= success), None)
    if (not action or success-action[0] > HEARTBEAT_S
            or action[1:4] != [at.get(k) for k in ('x', 'y', 'yaw')]):
        return ['Missing pose at navigation action return']
    last = samples[-1]
    stopped = [s for s in samples if s[0] >= success+settle-1e-8]
    if (not stopped or last[0]-stopped[0][0] < PROJECT_HOLD_S-1e-8
            or any(s[4] or s[5] or s[lateral] or any(s[k] != 0. for k in output)
                   or s[1:4] != last[1:4] for s in stopped)):
        return ['No sustained stop before precision handoff']
    if 'precision' in trace and trace['precision'].get('start_base') != last[1:4]:
        return ['Precision did not start at the settled navigation pose']
    if near:
        from tools.planar_handoff import check_request
        try:
            verify_path_endpoint(trace)
            check_request(trace, stopped)
        except (ValueError, TypeError, KeyError, IndexError, AttributeError) as exc:
            return [f'Invalid near handoff: {exc}']
        return []
    # Never let the final correction, coasting or a capture radius rescue a miss.
    for pose in (action, last):
        failures = settled_failures(math.dist(pose[1:3], goal[:2]), math.remainder(pose[3]-goal[2], math.tau),
                                    trace['navigation_outcome'], trace['controller'], trace['checker'],
                                    trace['tuning'], handoff=True)
        if failures:
            return failures
    return []


def acceptance_failure(trace, evidence, *, before_precision=False):
    """Apply project limits independently of any relaxed Nav2 goal checker."""
    modes = evidence.get('steering_modes')
    if modes is not None and not (modes['nmpc'] or modes['fine']):
        return 'Missing NMPC or fine-mode telemetry'
    if any(k in trace for k in ('planner_path', 'heading_correction', 'control_endpoint')):
        try:
            verify_path_endpoint(trace)
        except ValueError as exc:
            return str(exc)
    if before_precision:
        if not evidence['plugins_matched']:
            return 'Runtime planner/controller plugin readback missing or inconsistent'
        if trace['scene'] == 'project':
            return next(iter(handoff_failures(trace)), None)
        return None
    if trace['scene'] == 'project':
        final = trace.get('precision', trace.get('navigation_outcome')) or {}
        profile = trace.get('arrival_profile')
        if profile and ('precision' in trace or trace.get('entry') or trace.get('station')):
            return 'Invalid arrival profile for precision or station target'
        if (trace.get('entry') and 'precision' not in trace) or not within_target(
                final.get('center_error_m', 1.), final.get('yaw_error_rad', 1.), profile):
            xy, yaw = arrival_limits(profile)
            limits = f'{xy*1000:.3g} mm / {math.degrees(yaw):.3g} degree'
            return f'Project final centre or heading outside {limits} target'
    return None


def point_handoff(record):
    """A point pivot changes the handoff location. Station insertions retain strict arrival."""
    entry = record.get('entry')
    return not record.get('station') and (not entry or entry.get('strategy') in ('point_axis', 'corridor-v1', 'turn-v1'))


def hybrid_heading(packet, endpoint, goal):
    """Resolve only a half-bin yaw error at a single-vehicle Hybrid goal or gate."""
    settings = packet['settings']
    nav, options = settings['navigation'], settings['nav_tuning']
    if ('members' in packet or settings.get('planar_profile') != 'graceful-v1'
            or (nav['planner'], nav['controller']) != ('smac', 'graceful')
            or options.get('graceful_final_rotation') != 1 or options.get('hybrid_forward') != 1
            or options.get('angle_quantization_bins') != 360
            or options.get('path_yaw_reserve_rad') or options.get('path_xy_reserve_m')
            or any(packet.get(k) for k in ('controller_turn', 'link_grid_goal', 'straighten_pivot'))):
        return None
    x, y, z, w = endpoint
    yaw = math.atan2(2*w*z, 1-2*z*z)
    residual = abs(math.remainder(goal[2]-yaw, math.tau))
    # Use the explicit controller turn's 0.5 mm axle limit. Neither an approximate
    # fallback endpoint nor an arbitrary heading mismatch is quantization.
    if (not 1e-6 < residual <= math.radians(.5) + 1e-6
            or abs(math.remainder(yaw, math.radians(1.))) > 1e-6
            or math.hypot(x-goal[0], y-goal[1]) > .0005):
        return None
    return dict(planner_yaw_rad=yaw, control_yaw_rad=goal[2])


@lru_cache(maxsize=12)
def _lattice_headings(file):
    return tuple(json.loads((Path(__file__).resolve().parents[1]/file).read_text())['lattice_metadata']['heading_angles'])


def lattice_heading(field, packet, endpoint):
    """Use the requested gate yaw for a quantized holonomic lattice endpoint.

    Preserve the complete planner trajectory. Only the last controller
    orientation can change, and only after a swept check at that exact XY.
    """
    from tools.planar_guard import corner_radius, swept_free
    from vehicle_core.model import Pose, Twist, wrap
    from vehicle_core.nav_config import lattice_filepath
    settings = packet['settings']
    nav = settings['navigation']
    if (nav['planner'] != 'lattice' or nav['controller'] not in ('mppi', 'dwb')
            or not packet.get('precision_stop') or packet.get('station')
            or not packet.get('continuous') or (packet.get('entry') or {}).get('strategy') != 'normal'
            or field.model.name not in ('mecanum', 'orthogonal_omni') or field.margin < .1
            or settings['nav_tuning'].get('terminal_range_m')
            or any(packet.get(k) for k in ('members', 'direction_checks', 'controller_turn',
                                           'link_grid_goal', 'straighten_pivot', 'strict_handoff'))):
        return None
    goal = field.goal
    x, y, z, w = endpoint
    if math.hypot(x-goal[0], y-goal[1]) > .0005 or abs(math.hypot(z,w)-1) > 1e-6:
        return None
    yaw = math.atan2(2*w*z, 1-2*z*z)
    delta = wrap(goal[2]-yaw)
    if abs(delta) < 1e-6:
        return None
    file = lattice_filepath(field.model, field.map.resolution)
    angles = _lattice_headings(file)
    if (min(abs(wrap(yaw-a)) for a in angles) > 1e-6
            or abs(delta) > min(abs(wrap(goal[2]-a)) for a in angles) + 1e-6
            or not swept_free(field, Pose(x,y,yaw), Twist(w=delta), 1., corner_radius(field))):
        return None
    return dict(kind='lattice_gate', planner_yaw_rad=yaw, control_yaw_rad=goal[2])


def verify_path_endpoint(trace):
    """Compare the raw planner pose, actual FollowPath end and allowed changes."""
    raw, control = trace.get('planner_path') or [], trace.get('control_endpoint') or []
    plan = trace.get('plan') or []
    if (len(raw) < 2 or len(raw[-1]) != 4 or len(control) != 3 or not plan
            or plan[-1] != control[:2] or not all(map(math.isfinite, [*raw[-1], *control]))):
        raise ValueError('缺少规划或跟踪路径终点')
    x, y, z, w = raw[-1]
    yaw = math.atan2(2*w*z, 1-2*z*z)
    def same_angle(a, b):
        return isinstance(a, (int, float)) and abs(math.remainder(a-b, math.tau)) <= 1e-10
    if (trace.get('planner_endpoint_m') != [x, y] or abs(math.hypot(z, w)-1.) > 1e-5
            or not same_angle(trace.get('planner_endpoint_yaw_rad'), yaw)):
        raise ValueError('原始规划路径与终点记录不符')
    note = trace.get('heading_correction')
    if note and note.get('kind') == 'lattice_gate':
        if (trace.get('planner') != 'lattice' or trace.get('controller') not in ('dwb', 'mppi')
                or trace.get('model') not in ('mecanum', 'orthogonal_omni') or trace.get('station')
                or trace.get('native_target_passed') or trace.get('reservation') is not None
                or (trace.get('entry') or {}).get('strategy') != 'normal'
                or math.dist([x,y], trace['goal'][:2]) > .0005
                or not same_angle(note.get('planner_yaw_rad'), yaw)
                or not same_angle(note.get('control_yaw_rad'), trace['goal'][2])):
            raise ValueError('Lattice 航向修正与原接管点不符')
    elif note:
        observed = (trace.get('navigation_readback') or {}).get('observed', {})
        settings = dict(navigation=trace, nav_tuning=trace['tuning'], planar_profile=trace.get('planar_profile'))
        expected = hybrid_heading(dict(settings=settings), raw[-1], trace['goal'])
        if (not expected or any(trace.get(k) is not None for k in ('reservation', 'controller_turn', 'grid_link', 'pivot_chord'))
                or trace.get('native_target_passed') or not same_angle(note.get('planner_yaw_rad'), yaw)
                or not same_angle(note.get('control_yaw_rad'), expected['control_yaw_rad'])
                or observed.get('controller_server.FollowPath.prefer_final_rotation') is not True
                or observed.get('planner_server.GridBased.angle_quantization_bins') != 360):
            raise ValueError('末端航向修正与原始路径或预设不符')
    if 'grid_link' not in trace and control[:2] != [x, y]:
        raise ValueError('跟踪路径擅自移动了规划终点')
    target_yaw = trace['goal'][2] if note or trace.get('controller_turn') or 'grid_link' in trace else yaw
    if not same_angle(control[2], target_yaw):
        raise ValueError('跟踪终点航向与规划或修正记录不符')


def verify_graceful_arrival(trace, packet):
    """Remeasure the action pose, the zero-speed window and any separate insertion."""
    model = load_model(packet['vehicle'])
    entry = packet.get('entry')
    target = Pose(*(entry['gate'] if entry else packet['target']))
    base = model.base(target)
    if any(k in trace for k in ('planner_path', 'heading_correction', 'control_endpoint')):
        verify_path_endpoint(trace)
        if packet.get('incoming_plan') and trace['planner_path'] != packet['incoming_plan']['path']:
            raise ValueError('跟踪前的原始路径与退站前规划不符')
        if trace.get('heading_correction'):
            expected = hybrid_heading(packet, trace['planner_path'][-1], [base.x, base.y, base.yaw])
            if not expected or abs(math.remainder(trace['goal'][2]-base.yaw, math.tau)) > 1e-10:
                raise ValueError('末端航向修正与冻结任务不符')
    samples = trace['samples']
    navigation = trace.get('strict_navigation_passed', trace.get('native_target_passed'))
    precision = packet.get('precision_stop') and ('members' not in packet or packet.get('fleet_protocol') == 2)
    staged = (precision and
              (point_handoff(packet) or trace.get('arrival_contract') == 'independent-v1'))
    near = trace.get('near_handoff') is not None
    if near:
        navigation = staged and trace.get('plugins_matched') and not handoff_failures(trace)
    elif staged:
        navigation = trace.get('navigation_passed') and trace.get('plugins_matched')
    if (not samples or navigation is not True or trace.get('clearance_failure')
            or trace.get('entry') != entry or trace.get('execution') != 'planner_controller'):
        raise ValueError('缺少导航动作到位证据')

    def at_target(sample, goal=None):
        _, x, y, yaw = sample[:4]
        if staged and goal is None:
            # Validate the action against its declared base-frame handoff,
            # then independently check the final centre at full precision.
            tuning = packet['settings']['nav_tuning']
            return (math.hypot(x-base.x, y-base.y) <= tuning.get('goal_xy_m', NATIVE_TARGET['goal_xy_m'])
                    and abs(math.remainder(yaw-base.yaw, math.tau)) <= tuning.get('goal_yaw_rad', NATIVE_TARGET['goal_yaw_rad']))
        goal = goal or target
        centre = model.center(Pose(x, y, yaw))
        return within_target(math.hypot(centre.x-goal.x, centre.y-goal.y),
                             math.remainder(yaw-goal.yaw, math.tau), packet.get('arrival_profile'))

    if entry or precision:
        dock = trace.get('precision') or {}
        final = dock.get('final_base', [])
        if (dock.get('passed') is not True or not dock.get('hold_s', 0) >= .5
                or len(final) != 3 or not at_target([0, *final], Pose(*packet['target']))
                or (entry and dock.get('gate_error_m') is None)):
            raise ValueError('缺少工位终点车身中心、朝向或停稳证据')
    elif 'precision' in trace:
        raise ValueError('预演追加了未请求的精停')

    if near:
        return  # The cancellation pose and stationary window were checked above.

    # elapsed_s and samples share the timer origin. Do not let coasting rescue a miss.
    success = trace['elapsed_s']
    action = next((s for s in reversed(samples) if s[0] <= success), None)
    if (action is None or not at_target(action) or success-action[0] > .25
            or action[3] != trace['at_success'].get('yaw', action[3])
            or action[1:3] != [trace['at_success']['x'], trace['at_success']['y']]):
        raise ValueError('导航动作返回时车身中心或航向未达标')
    end = samples[-1][0]
    columns = trace.get('columns', [])
    lateral = columns.index('vy') if 'vy' in columns else -1
    for sample in reversed(samples):
        stamp, _, _, _, v, w = sample[:6]
        if stamp < success or not 0 <= end - stamp <= .25 or v or w or sample[lateral] or not at_target(sample):
            break
        end = stamp
        if samples[-1][0] - stamp >= .5:
            return
    raise ValueError('原始轨迹不能证明车身中心与朝向连续停稳 0.5 秒')


def result(path, code, scene, planner, controller, tuning, *, model=None, precision=False):
    row = dict(scene=scene, planner=planner, controller=controller, tuning=tuning,
               trace=path.name, exit_code=code, passed=False)
    if scene == 'project':
        # Only a verifier with the frozen map and vehicle may issue the verdict.
        row['platform_passed'] = None
    try:
        trace = json.loads(path.read_text())
        if any(trace[k] != row[k] for k in ('scene', 'planner', 'controller', 'tuning')):
            raise ValueError('Trace does not match requested configuration')
        failures = list(trace['failures'])
        if trace.get('arrival_profile'):
            row['arrival_profile'] = trace['arrival_profile']
        if trace.get('takeover_m') is not None:
            failures.append('Cancelled navigation is not an arrival')
        near = trace.get('near_handoff') is not None
        if near:
            row['near_handoff'] = trace['near_handoff']
            if not (precision and scene == 'project' and trace.get('arrival_contract') == 'independent-v1'):
                failures.append('Near handoff requires project precision mode')
        elif (trace.get('navigation_passed') is not True or trace.get('nav2_action_succeeded', True) is not True) and not (
                failures and (trace.get('direction_audit') or {}).get('failure') in failures):
            failures.append('Navigation success not confirmed')
        if not precision and 'precision' in trace:
            failures.append('Unexpected post-navigation correction stage')
        if model and trace.get('model') != model:
            failures.append('Trace does not match requested chassis')
        limit_xy = tuning.get('goal_xy_m', NATIVE_TARGET['goal_xy_m'])
        limit_yaw = tuning.get('goal_yaw_rad', NATIVE_TARGET['goal_yaw_rad'] if model or controller == 'nmpc' else .12)
        if not failures and tuning.get('terminal_range_m'):
            evidence = trace.get('navigation_outcome') or {}
            if (evidence.get('terminal_active') is not True or
                    not 0 <= evidence.get('center_error_m', 1.) <= limit_xy or
                    not abs(evidence.get('yaw_error_rad', 1.)) <= limit_yaw or
                    # Only the forward differential controller promises a monotone approach.
                    # Holonomic staging can back up. Insertion remains corridor-checked.
                    (model not in ('mecanum', 'orthogonal_omni', 'dual_steer') and
                     (not 0 <= evidence.get('overshoot_m', 1.) <= 1e-9 or
                      not 0 <= evidence.get('reverse_m', 1.) <= 1e-9))):
                failures.append('Missing or invalid direct navigation evidence')
        independent = scene == 'project' and trace.get('arrival_contract') == 'independent-v1'
        if not failures and precision:
            dock = trace.get('precision') or {}
            # New project traces use acceptance_failure for the final centre.
            # Only legacy traces and lab fixtures also applied the handoff limits.
            if (dock.get('passed') is not True
                    or not dock.get('hold_s', 0) >= .5
                    or (not independent and (not 0 <= dock.get('center_error_m', 1) <= limit_xy
                                             or not abs(dock.get('yaw_error_rad', 1)) <= limit_yaw))):
                failures.append('Missing or invalid precision evidence')
        if not failures and (trace.get('hold_s') != .5 or not trace['samples']):
            failures.append('Incomplete stop or pose outside matrix tolerance')
        if not failures and independent and precision:
            failures.extend(handoff_failures(trace))
        elif not failures and scene == 'project' and (independent or point_handoff(trace)) and (
                precision or trace.get('arrival_profile') in POINT_PROFILES):
            last = trace['samples'][-1]
            goal = trace.get('goal') or []
            if len(last) < 4 or len(goal) != 3:
                raise ValueError('Missing base pose at navigation handoff')
            base_error = math.hypot(last[1]-goal[0], last[2]-goal[1])
            yaw_error = math.remainder(last[3]-goal[2], math.tau)
            checker = trace.get('checker') or dict(xy_goal_tolerance=limit_xy, yaw_goal_tolerance=limit_yaw)
            failures.extend(settled_failures(base_error, yaw_error, trace['navigation_outcome'],
                                             controller, checker, tuning, profile=trace.get('arrival_profile'),
                                             final=not precision, handoff=independent and precision))
        elif not failures:
            # Fixtures, stations and frozen pre-profile traces keep their original checks.
            if not 0 <= trace['final_error_m'] <= limit_xy or not abs(trace['yaw_error_rad']) <= limit_yaw:
                failures.append('Incomplete stop or pose outside matrix tolerance')
            elif controller == 'nmpc' or (scene == 'project' and not precision):
                pose = trace.get('navigation_outcome') or {}
                if (not 0 <= pose.get('center_error_m', 1) <= limit_xy
                        or not abs(pose.get('yaw_error_rad', 1)) <= limit_yaw):
                    failures.append('Final centre or heading outside configured tolerance')
        if code and not failures:
            failures.append('Process failed after trace')
        if trace.get('drive_response'):
            row['drive_response'] = trace['drive_response']
        if trace.get('direction_audit'):
            row['direction_audit'] = trace['direction_audit']
        row.update(runtime_evidence(trace, not failures))
        if (model or trace.get('model') or 'navigation_readback' in trace) and not row['plugins_matched']:
            failures.append('Runtime planner/controller plugin readback missing or inconsistent')
        if not failures and (reason := acceptance_failure(trace, row)):
            failures.append(reason)
        if scene == 'project' and controller == 'graceful' and not failures:
            staged = precision and (independent or point_handoff(trace))
            if (not staged and not row['strict_navigation_passed']) or (trace.get('entry') and not precision):
                failures.append('Graceful strict navigation target not confirmed')
        row['native_target_passed'] = row['native_target_passed'] and trace.get('native_target_passed') is True
        samples = trace.get('samples', [])
        if len(samples) > 1 and samples[-1][0] > samples[0][0]:
            row['measured_hz'] = (len(samples)-1) / (samples[-1][0]-samples[0][0])
            row['max_sample_gap_ms'] = 1000 * max(b[0]-a[0] for a,b in pairwise(samples))
        row['nav2_action_succeeded'] = not near and bool(trace.get('at_success')) and trace.get('nav2_action_succeeded', True) is True
        if trace.get('departure_plan'):
            planned = trace['departure_plan']
            row['planned_next'] = dict(label=planned['next']['label'], points=len(planned['path']))
        sweep = trace.get('rejected_corridor') or (trace.get('departure_plan') or {}).get('corridor')
        if sweep:
            row['corridor'] = dict(rejected=bool(trace.get('rejected_corridor')),
                                   rerouted=sweep.get('rerouted') is True and not trace.get('rejected_corridor'),
                                   original_points=len(sweep.get('original', [])),
                                   candidate_points=len(sweep.get('candidate', [])))
        if trace.get('used_preplan'):
            row['used_preplan'] = True
        row.update(navigation_outcome=trace.get('navigation_outcome'), model=trace.get('model'), navigation_passed=trace.get('navigation_passed',not failures),
                   departure={k:v for k,v in trace.get('departure',{}).items() if k!='samples'} or None,
                   precision={k:v for k,v in trace.get('precision',{}).items() if k not in ('samples', 'hold_samples', 'curve_steps')}, passed=not failures, failures=failures, observation=diagnose(trace), progress=progress_evidence(trace),
                   monitor_events=trace.get('monitor_events', []), final_error_m=trace['final_error_m'],
                   yaw_error_rad=trace['yaw_error_rad'], elapsed_s=trace.get('elapsed_s'), coast_m=trace.get('coast_m'),
                   scan_stats=trace.get('scan_stats'), traffic=trace.get('traffic', []),
                   feedback_period_s=trace.get('feedback_period_s'), low_rtf=trace.get('low_rtf'),
                   execution=trace.get('execution'), hold_s=trace.get('hold_s'), takeover_m=trace.get('takeover_m'),
                   peak_speed_mps=max((math.hypot(sample[4], sample[13] if len(sample) > 13 else 0.)
                                       for sample in samples if len(sample) > 4), default=None))
    except (KeyError, TypeError, ValueError, IndexError, OSError) as exc:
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
    parser.add_argument('--planner', choices=['navfn', 'smac', 'smac2d', 'lattice'])
    parser.add_argument('--controller', choices=['dwb', 'mppi', 'rpp', 'graceful', 'nmpc'])
    parser.add_argument('--model',choices=['differential','mecanum','orthogonal_omni','dual_steer','carter'],default='differential')
    parser.add_argument('--tolerance',type=float,choices=[.1,.075,.05,.03,.02,.01],default=.05)
    parser.add_argument('--native', choices=['baseline','probe'], help='Native Nav2 only; fixed 10 micrometre and 0.01 degree target')
    parser.add_argument('--precision',action='store_true')
    args = parser.parse_args()
    if args.native and args.precision:
        parser.error('Native comparison forbids post-action correction')
    planners = (args.planner,) if args.planner else DEFAULT_PLANNERS
    controllers = [c for c in CONTROLLERS if args.controller in (None, c)
                   and (c != 'rpp' or args.model in ('carter', 'differential'))
                   and (c != 'graceful' or args.model != 'carter')
                   and (c != 'nmpc' or (args.model == 'dual_steer' and not args.native))
                   and (args.native != 'probe' or c in NATIVE_PROBES)]
    cases = [(s, p, c) for s in FIELDS if args.scene in (None, s)
             for p in planners for c in controllers]
    if not cases:
        parser.error('Unsupported chassis, planner, controller or native comparison')
    args.directory.mkdir()
    rows = []
    for n in range(args.repeat):
        for scene, planner, controller in cases:
            tuning = candidate(planner, controller,args.model,args.tolerance)
            if args.native:
                tuning = dict(NATIVE_TARGET)
                if args.native == 'probe':
                    if (args.model, planner, controller) == ('differential', 'lattice', 'mppi'):
                        tuning.update(mppi_goal_weight=35., mppi_goal_angle_weight=7.,
                                      mppi_goal_angle_distance=.08, mppi_temperature=.16,
                                      mppi_time_steps=56, mppi_iterations=2, mppi_cost_weight=.5)
                    else:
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
