"""Independent checks of frozen Studio navigation, motion and arrival records."""
from itertools import pairwise
import math

from tools.planar_field import HEARTBEAT_S, PROJECT_HOLD_S, MOTION_FIELDS, STANDARD_CLEARANCE_M
from tools.planar_matrix import handoff_failures, verify_graceful_arrival
from vehicle_core.course import DT
from vehicle_core.direction import DirectionCheck, first_conflict
from vehicle_core.model import Pose, STOP, Twist, load_model, wrap
from vehicle_core.nav_config import POINT_ARRIVAL, POINT_PROFILES, arrival_limits, lattice_filepath, navigation_identity, within_target


def verify_fleet_readback(trace, member, model):
    """Rebuild the launched nodes from observed values, never today's presets."""
    audit = trace.get('navigation_readback')
    if not isinstance(audit, dict):
        raise ValueError('缺少车队 Nav2 读回')
    keys, observed = audit.get('generated_keys'), audit.get('observed')
    if (audit.get('status') != 'matched' or any(audit.get(k) for k in ('errors', 'missing', 'differences'))
            or not isinstance(keys, list) or not keys or not isinstance(observed, dict)
            or audit.get('checked') != len(keys) or not all(isinstance(k, str) and k in observed for k in keys)
            or len(set(keys)) != len(keys) or trace.get('tuning') != member['settings']['nav_tuning']):
        raise ValueError('车队 Nav2 读回缺失、重复或与调参不符')
    groups, checker = {}, {}
    for key in keys:
        node, _, field = key.partition('.')
        if not node or not field or isinstance(observed[key], dict):
            raise ValueError('车队 Nav2 读回字段无效')
        groups.setdefault(node, {'ros__parameters': {}})['ros__parameters'][field] = observed[key]
        if key.startswith('controller_server.goal_checker.'):
            checker[field.removeprefix('goal_checker.')] = observed[key]
    tree = member.get('navigation_tree')
    if tree and (trace.get('execution') != 'navigate_to_pose' or trace.get('tree_sha256') != tree):
        raise ValueError('行为树与任务快照不符')
    expected = {k: v for k, v in member['navigation_identity'].items()
                if tree or k not in ('bt_navigator', 'smoother_server', 'behavior_server')}
    if 'planner_server' not in groups or not checker or checker != trace.get('checker'):
        raise ValueError('车队到位判据与 Nav2 读回不符')
    path = groups['planner_server']['ros__parameters'].get('GridBased.lattice_filepath')
    if path is not None and path not in [lattice_filepath(model, mm/1000) for mm in (10, 25, 50)]:
        raise ValueError('车队读回的运动基元路径无效')
    if navigation_identity(model, groups, trace['namespace']) != expected:
        raise ValueError('车队 Nav2 实际读回与冻结配置不符')


def verify_graceful(trace, packet, passed):
    """Check the actual plugins and independently remeasure the stationary centre."""
    audit = trace.get('navigation_readback', {})
    observed = audit.get('observed', {})
    settings = packet['settings']
    from vehicle_core.nav_config import planner_parameters
    expected = planner_parameters(load_model(packet['vehicle']), settings.get('navigation', {'planner':'smac', 'controller':'graceful'}), settings['nav_tuning'])
    if (trace.get('planar_profile') != settings['planar_profile'] or audit.get('status') != 'matched'
            or observed.get('controller_server.FollowPath.plugin') != 'nav2_graceful_controller::GracefulController'
            or observed.get('planner_server.GridBased.plugin') != expected['plugin']
            or ('minimum_turning_radius' in expected and
                observed.get('planner_server.GridBased.minimum_turning_radius') != expected['minimum_turning_radius'])):
        raise ValueError('Graceful 预演参数与 Nav2 实际读回不符')
    if packet.get('controller_turn') or packet.get('point_alignment') in ('corridor-v1', 'turn-v1'):
        # Check the control changes that make a different entry heading safe
        # against actual node values, including runs aborted before handoff.
        tuning = settings['nav_tuning']
        required = {
            'goal_checker.xy_goal_tolerance': tuning['goal_xy_m'],
            'goal_checker.yaw_goal_tolerance': tuning['goal_yaw_rad'],
            'FollowPath.prefer_final_rotation': True,
            'FollowPath.slowdown_radius': tuning['graceful_slowdown_m'],
        }
        if any(observed.get('controller_server.'+name) != value for name, value in required.items()):
            raise ValueError('进场方案的减速、末端转向或到位容差与 Nav2 实际读回不符')
    if not passed:
        return
    verify_graceful_arrival(trace, packet)


def navigation_stop(trace):
    """Return the last drive-base pose only after proving the full stationary window."""
    samples = trace.get('samples') or []
    columns = trace.get('columns') or []
    near = trace.get('near_handoff') is not None
    if near and (failures := handoff_failures(trace)):
        raise ValueError(failures[0])
    if not samples or (not near and not trace.get('at_success')) or not all(
            key in columns for key in ('seconds', 'x', 'y', 'yaw', 'v', 'vy', 'w')):
        raise ValueError('缺少导航动作或停稳采样证据')
    t, x, y, yaw, *vel = [columns.index(key) for key in ('seconds', 'x', 'y', 'yaw', 'v', 'vy', 'w')]
    if (any(len(s) != len(columns) or not all(math.isfinite(s[k]) for k in (t, x, y, yaw, *vel)) for s in samples)
            or any(not 0 < b[t]-a[t] <= HEARTBEAT_S for a, b in pairwise(samples))):
        raise ValueError('停稳采样缺失、时序无效或心跳超限')
    if not all(type(trace.get(k)) in (int, float) and math.isfinite(trace[k]) and trace[k] >= 0
               for k in ('elapsed_s', 'settle_s')):
        raise ValueError('导航停稳时间无效')
    start = trace['elapsed_s'] + trace['settle_s']
    stopped = [s for s in samples if s[t] >= start - 1e-8]
    if (not stopped or stopped[-1][t] - stopped[0][t] < PROJECT_HOLD_S - 1e-8 or
            any(any(s[k] for k in vel) or any(s[k] != stopped[0][k] for k in (x, y, yaw)) for s in stopped)):
        raise ValueError('导航实际停稳时间不足或位姿仍在变化')
    return [samples[-1][k] for k in (x, y, yaw)]


def point_stop_comparison(trace, packet, model):
    """Explain a stricter navigation rejection without regrading the run."""
    if (trace.get('navigation_passed') is not False or not trace.get('at_success')
            or not trace.get('plan') or trace.get('precision') or packet.get('entry')
            or packet.get('station') or packet.get('continuous') or 'members' in packet
            or not any(reason in ('settled pose outside tolerance', 'Centre outside requested navigation tolerance',
                                  'Heading outside requested navigation tolerance',
                                  'Final centre or heading outside configured tolerance')
                       for reason in trace.get('failures', []))):
        return None
    try:
        base = Pose(*navigation_stop(trace))
    except ValueError:
        return None
    centre, target = model.center(base), Pose(*packet['target'])
    distance = math.hypot(centre.x-target.x, centre.y-target.y)
    yaw = abs(wrap(centre.yaw-target.yaw))
    if not within_target(distance, yaw, packet.get('arrival_profile')):
        return None
    tuning = packet['settings']['nav_tuning']
    return dict(center_error_m=distance, yaw_error_rad=yaw,
                requested_xy_m=tuning.get('goal_xy_m'), requested_yaw_rad=tuning.get('goal_yaw_rad'))


def verify_arrival_samples(trace, packet, model):
    """Recompute stop duration and final body centre, independent of the reported verdict."""
    end = navigation_stop(trace)
    fine = trace.get('precision')
    required = packet.get('precision_stop')
    if required is None:
        required = bool(packet.get('station') or packet.get('entry'))
    if bool(fine) != required:
        raise ValueError('实际精停阶段与项目设置不符')
    if trace.get('near_handoff') is not None:
        from tools.planar_handoff import verify_map
        if not fine:
            raise ValueError('近点交接缺少精停')
        verify_map(trace, packet, model)
    if fine:
        from vehicle_core.course import check_capture
        gate = (packet.get('entry') or {}).get('gate', packet['target'])
        actual = model.center(Pose(*end))
        check_capture(packet, bool(packet.get('entry')), math.hypot(actual.x-gate[0], actual.y-gate[1]),
                      wrap(actual.yaw-gate[2]))
        if fine.get('start_base') != end:
            raise ValueError('精停起点与导航停稳位姿不符')
        end = fine.get('final_base')
        tail = fine.get('hold_samples') or []
        ticks = math.ceil(PROJECT_HOLD_S / DT)
        if (fine.get('passed') is not True or fine.get('failure') or not end
                or not fine.get('samples') or end != fine['samples'][-1][:3]
                or len(tail) != ticks + 1 or not math.isclose(fine.get('hold_s', 0), ticks * DT)
                or any(not isinstance(s, list) or len(s) != 7 or type(s[0]) is not int or s[0] < 0
                       or s[0] != tail[0][0] + i or s[1:4] != end
                       or not all(type(v) in (int, float) and math.isfinite(v) for v in s[1:])
                       or any(s[4:]) for i, s in enumerate(tail))
                or not math.isclose(tail[-1][0] * DT, fine.get('elapsed_s', -1.), abs_tol=1e-10)):
            raise ValueError('精停末帧与最终位姿不符或停稳证据不足')
    measured, target = model.center(Pose(*end)), Pose(*packet['target'])
    distance = math.hypot(measured.x-target.x, measured.y-target.y)
    angle = wrap(measured.yaw-target.yaw)
    outcome = fine or trace.get('navigation_outcome') or {}
    profile = packet.get('arrival_profile')
    if profile != trace.get('arrival_profile') or (profile and (
            required or packet.get('station') or packet.get('entry') or 'members' in packet)):
        raise ValueError('到位验收标准与任务不符')
    if (not within_target(distance, angle, profile)
            or not math.isclose(distance, outcome.get('center_error_m', -1.), abs_tol=1e-10)
            or not math.isclose(abs(angle), abs(outcome.get('yaw_error_rad', 10.)), abs_tol=1e-10)):
        raise ValueError('按原始目标复算的车身中心或航向超差，或与报告不一致')
    return distance, abs(angle)


def project_verdict(row, trace, packet, *, fleet=False):
    """Keep task compatibility separate from the common, independently checked verdict.

    Fleet callers have already checked joint motion, identities and reservations.
    Never promote an old summary or an action success on its own.
    """
    passed = row['passed'] is True and not row['failures'] and row['exit_code'] == 0
    if fleet:
        measurement = verify_arrival_samples(trace, packet, load_model(packet['vehicle'])) if passed else None
    else:
        measurement = verify_project_trace(trace, packet, passed)
    profile = packet.get('arrival_profile')
    limits = arrival_limits(profile)
    audit = dict(version=1, xy_m=limits[0], yaw_rad=limits[1], hold_s=PROJECT_HOLD_S,
                 static_m=STANDARD_CLEARANCE_M, heartbeat_s=HEARTBEAT_S)
    row.update(task_passed=passed, platform_passed=False, acceptance=audit)
    if packet.get('arrival_profile') in POINT_PROFILES:
        row['point_comparison_passed'] = passed
        if packet['arrival_profile'] == POINT_ARRIVAL:
            xy, yaw = arrival_limits(POINT_ARRIVAL)
            audit.update(point_passed=False, point_profile=POINT_ARRIVAL, point_xy_m=xy, point_yaw_rad=yaw)
    if not passed:
        audit['reason'] = '任务未完成或执行失败'
        return
    distance, angle = measurement
    audit.update(center_error_m=distance, yaw_error_rad=angle)
    gap = (trace.get('longest_step') or {}).get('gap_ms')
    static = trace.get('static_clearance_m')
    if (trace.get('arrival_contract') != 'independent-v1' or trace.get('failures')
            or row.get('plugins_matched') is not True or trace.get('clearance_failure')
            or type(static) not in (float, int) or not STANDARD_CLEARANCE_M <= static < math.inf
            or static != packet['settings']['clearance_m']['static']
            or type(gap) not in (float, int) or not 0 < gap <= 1000*HEARTBEAT_S):
        audit['reason'] = '缺少统一验收证据或净距、心跳不符合要求'
        return
    if fleet:
        from tools.nav2_planar import stopped_span
        if stopped_span(fleet_samples(trace)) < PROJECT_HOLD_S:
            audit['reason'] = '车队共同时间轴停稳不足 0.5 秒'
            return
    observed = (trace.get('navigation_readback') or {}).get('observed') or {}
    frame = next((v for k, v in observed.items() if k.endswith('.robot_base_frame')), None)
    namespace = trace.get('namespace') if fleet else (frame or '').split('/')[0]
    if not namespace:
        raise ValueError('缺少 Nav2 实际底盘坐标系读回')
    verify_fleet_readback(dict(trace, namespace=namespace), packet, load_model(packet['vehicle']))
    if packet.get('arrival_profile') == POINT_ARRIVAL:
        # A point pass requires the same safety evidence as precision.
        audit.update(point_passed=within_target(distance, angle, POINT_ARRIVAL),
                     point_profile=POINT_ARRIVAL)
    if profile not in (None, POINT_ARRIVAL) or not within_target(distance, angle, profile):
        audit['reason'] = '原目标车身中心或航向未达当前任务标准'
        return
    row['platform_passed'] = True


def verify_directions(trace, packet, model):
    audit = trace['direction_audit']
    rules = packet['direction_checks']
    plan = trace.get('plan') or []
    if len(plan) != audit['samples']['plan'] or first_conflict(rules, plan):
        raise ValueError('单向区规划点数不符或重算发现逆向')
    if audit.get('tracking_requested') is not True:
        raise ValueError('单向区缺少路径跟踪请求证据')
    if bool(audit.get('requested')) != bool(packet.get('direction_detour')):
        raise ValueError('单向区绕行设置不一致')
    selected = [a for a in audit.get('attempts', []) if a.get('accepted')]
    if (bool(audit.get('rerouted')) != bool(selected) or (selected and (
            len(selected) != 1 or not packet.get('direction_detour') or not audit.get('original_violation')
            or len(selected[0].get('via', [])) != 2
            or first_conflict(rules, trace.get('original_plan') or []) != audit['original_violation']))):
        raise ValueError('单向区缺少原路径拦截或绕行记录')
    check = DirectionCheck(rules)
    def visit(base):
        center = model.center(Pose(*base))
        if error := check.visit('motion', center.x, center.y):
            raise ValueError(error)
    visit(trace['start_base'])
    for s in trace['samples']:
        visit(s[1:4])
    for stage in ('precision', 'departure'):
        for s in trace.get(stage, {}).get('samples', []):
            visit(s[:3])
    if audit['samples']['motion'] < check.count['motion']:
        raise ValueError('单向区车身中心采样证据不足')


def verify_start_pose(actual, expected):
    # Independently computed sin/cos/atan2 can differ by an ulp across ROS and Studio.
    # This comparison concerns snapshot identity, not the arrival tolerance.
    if (not isinstance(actual, list) or len(actual) != 3 or len(expected) != 3
            or not all(type(v) in (int, float) and math.isfinite(v) for v in (*actual, *expected))
            or math.hypot(actual[0]-expected[0], actual[1]-expected[1]) > 1e-12
            or abs(wrap(actual[2]-expected[2])) > 1e-12):
        raise ValueError('预演起点不符')


def blocked_final_turn(trace, packet):
    """Look for a definite static conflict on both arcs about the final base.

    This is post-run geometry, never a collision-free certificate or a change
    to the verdict. The chassis centre can move during a base_link rotation.
    """
    from tools.planar_project import ProjectField
    from vehicle_core.nav_config import POINT_XY_M
    if (packet.get('entry') or packet.get('station') or 'members' in packet or trace.get('precision')
            or not trace.get('plan') or not trace.get('samples') or not trace.get('columns')):
        return None
    final = dict(zip(trace['columns'], trace['samples'][-1], strict=True))
    x, y, yaw = (final[k] for k in ('x', 'y', 'yaw'))
    model = load_model(packet['vehicle'])
    target = model.base(Pose(*packet['target']))
    delta = wrap(target.yaw - yaw)
    if not (math.hypot(x-target.x, y-target.y) <= POINT_XY_M and abs(delta) > 1e-6):
        return None
    field = ProjectField(packet, model)
    if not field.pose_free(Pose(x, y, yaw)):
        return None
    def conflict(turn):
        steps = math.ceil(abs(turn) / math.radians(1))
        for i in range(1, steps + 1):
            step = turn * i / steps
            if not field.pose_free(Pose(x, y, yaw + step)):
                return abs(math.degrees(step))
        return None
    cw = conflict(delta if delta < 0 else delta - math.tau)
    if cw is None:
        return None
    ccw = conflict(delta if delta > 0 else delta + math.tau)
    if ccw is not None:
        return dict(clockwise_deg=cw, counterclockwise_deg=ccw, clearance_m=field.margin)
    return None


def verify_grid_link(trace, packet, model, passed):
    """Recheck the original planner tail and the reference sent to FollowPath."""
    pivot = packet.get('straighten_pivot', False)
    if pivot:
        if (pivot != 'sharp-v1' or (packet.get('entry') or {}).get('strategy') != 'point_axis' or not packet.get('precision_stop')
                or packet.get('link_grid_goal') or 'grid_link' in trace):
            raise ValueError('接管前路径拉直与任务不符')
    elif 'pivot_chord' in trace:
        raise ValueError('未请求拉直接管前路径')
    if not pivot and not packet.get('link_grid_goal'):
        if 'grid_link' in trace:
            raise ValueError('未请求栅格末段补线')
        return
    from tools.planar_project import ProjectField, grid_link, pivot_chord
    link = trace.get('pivot_chord' if pivot else 'grid_link')
    if (not isinstance(link, dict) or packet.get('station') or 'members' in packet
            or (not pivot and (packet.get('arrival_profile') not in POINT_PROFILES
                               or packet.get('precision_stop') or packet.get('entry')))):
        raise ValueError('栅格末段补线与任务不符')
    if not passed and 'length_m' not in link and not (pivot and trace.get('plan')):
        return
    plan = trace.get('plan') or []
    tail = link.get('original_tail')
    index = link.get('index')
    end = link.get('endpoint')
    if (not isinstance(tail, list) or not tail or not isinstance(end, list) or len(end) != 3
            or type(index) is not int or not 1 <= index < len(plan)
            or plan[index] != tail[0] or tail[-1] != end[:2] or trace.get('planner_endpoint_m') != end[:2]
            or trace.get('planner_endpoint_yaw_rad') != end[2]
            or any(not isinstance(p, list) or len(p) != 2 or
                   not all(type(v) in (int, float) and math.isfinite(v) for v in p)
                   for p in [end[:2], *tail, *plan[index:]])
            or type(end[2]) not in (int, float) or not math.isfinite(end[2])
            or (not pivot and type(link.get('length_m')) not in (int, float))):
        raise ValueError('缺少栅格末段原始路径证据')
    field = ProjectField(packet, model)
    if sum(math.dist(a, b) for a, b in pairwise(tail)) > 4 * field.map.resolution + 1e-10:
        raise ValueError('栅格末段原始路径长度超过四格')
    length = pivot_chord(field, end, tail) if pivot else grid_link(field, end, tail[0])
    if length is None:
        # An unsafe chord must preserve every original vertex in order. Graceful
        # may only add a sample along an existing segment.
        actual = plan[index:]
        if ('length_m' in link or actual[-1] != tail[-1]
                or not math.isclose(sum(math.dist(a,b) for a,b in pairwise(actual)),
                                    sum(math.dist(a,b) for a,b in pairwise(tail)), abs_tol=1e-10)):
            raise ValueError('接管前路径未保留原始折线')
        vertices = iter(actual)
        if not all(p in vertices for p in tail):
            raise ValueError('接管前路径缺少原始顶点')
        return
    # Graceful may add a collinear sample, preserving the same segment.
    if (type(link.get('length_m')) not in (int, float) or not math.isclose(length, link['length_m'], abs_tol=1e-10)
            or math.dist(plan[-1], end[:2] if pivot else field.goal[:2]) > 1e-10
            or not math.isclose(sum(math.dist(a, b) for a, b in pairwise(plan[index:])), length, abs_tol=1e-10)):
        raise ValueError('栅格末段补线与原始目标或路径不符')


def verify_controller_turn(trace, packet, model, passed):
    """Verify a planning-only heading and the original yaw sent to Graceful."""
    from tools.planar_project import ProjectField, check_turn_endpoint
    from .point_goals import approach_gate
    turn, recorded = packet.get('controller_turn'), trace.get('controller_turn')
    if turn is None:
        if recorded is not None:
            raise ValueError('未请求控制器原地转向')
        return
    settings = packet['settings']
    nav, options = settings['navigation'], settings['nav_tuning']
    mode = {'turn-v1': 'turn', 'corridor-v1': 'corridor'}.get(turn.get('strategy'))
    if (not mode or packet.get('arrival_profile') not in POINT_PROFILES or 'members' in packet
            or any(packet.get(k) for k in ('precision_stop', 'entry', 'station', 'continuous',
                                           'link_grid_goal', 'point_alignment', 'depart'))
            or (model.name, nav['planner'], nav['controller']) != ('differential', 'smac', 'graceful')
            or settings.get('planar_profile') != 'graceful-v1' or 'precision' in trace
            or options.get('graceful_final_rotation') != 1 or options.get('hybrid_forward') != 1
            or options.get('angle_quantization_bins') != 360):
        raise ValueError('控制器原地转向与任务不符')
    field = ProjectField(packet, model)
    expected = approach_gate(mode, field.map, model, field.destination, field.margin, Pose(*packet['start']), False)
    if turn != expected:
        raise ValueError('控制器进场方向与冻结地图不符')
    verify_start_pose(trace.get('goal'), field.goal)
    if not passed and not recorded:
        return
    endpoint = (recorded or {}).get('endpoint')
    if (not endpoint or not trace.get('plan') or trace['plan'][-1][:2] != endpoint[:2]
            or trace.get('planner_endpoint_m') != endpoint[:2] or trace.get('planner_endpoint_yaw_rad') != endpoint[2]
            or recorded.get('requested_yaw_rad') != turn['gate'][2] or trace.get('native_target_passed')):
        raise ValueError('缺少原始规划方向或路径末端已移动')
    if passed or 'control_yaw_rad' in recorded:
        check_turn_endpoint(endpoint, field.goal, turn['gate'][2])
        yaw = recorded.get('control_yaw_rad')
        if not isinstance(yaw, (int, float)) or not abs(wrap(yaw-field.goal[2])) <= 1e-10:
            raise ValueError('控制器未收到原目标航向')


def verify_smooth_approach(fine, packet, model):
    """Reintegrate measured 60 Hz twists, independently of the curve generator."""
    from tools.planar_project import ProjectField
    from vehicle_core.drive import Actuation, FINE_XY_M, GATE_YAW_RAD, motion_step
    from vehicle_core.model import STOP, Twist

    entry = packet.get('entry')
    steps = fine.get('curve_steps') or []
    insert = fine.get('insert_from')
    setup = fine.get('approach_from', 0)
    samples = fine.get('samples') or []
    hold = math.ceil(PROJECT_HOLD_S / DT)
    if (model.name != 'differential' or fine.get('joined_insertion') or not fine.get('corrected')
            or not steps or type(insert) is not int or type(setup) is not int or not 0 <= setup < insert <= len(steps)
            or (setup and (not entry or packet.get('point_alignment') != 'auto-axis-v2'))
            or bool(entry) != (insert < len(steps)) or len(samples) != math.ceil((len(steps)+hold)/5)
            or not math.isclose((len(steps)+hold)*DT, fine.get('elapsed_s', -1.))):
        raise ValueError('连续对正的速度记录、阶段或时长不符')
    field = ProjectField(packet, model)
    target = field.destination
    pose = Pose(*fine['start_base'])
    center = model.center(pose)
    if entry:
        if (not (entry.get('strategy') == 'normal' or
                 (field.auto_axis and entry.get('strategy') == 'point_axis'))
                or entry['lateral_m'] or entry['back_m'] <= 0
                or not math.isclose(fine.get('gate_error_m', -1.),
                                    math.dist((center.x, center.y), entry['gate'][:2]), abs_tol=1e-10)):
            raise ValueError('连续对正的接管方式或初始接管误差不符')
    elif field.station or fine.get('gate_error_m') is not None:
        raise ValueError('连续对正与接管点不符')
    state = Actuation.stopped(model)
    distance = math.hypot(center.x-target.x, center.y-target.y)
    run_in = min(.04, distance/4)
    if field.auto_axis:
        run_in = min(run_in, model.fine_speed**2/(2*model.linear_accel)+5*DT*model.fine_speed)
    initial = peak = distance
    outward = 0.
    previous_sign = 0
    reversals = 0
    reverse = 0.
    radius = max(math.hypot(abs(x)+field.margin, abs(y)+field.margin) for x,y in model.footprint)
    for i, row in enumerate(steps + [[0., 0.]]*hold):
        if (not isinstance(row, list) or len(row) != 2
                or not all(type(x) in (int, float) and math.isfinite(x) for x in row)):
            raise ValueError('连续对正的速度记录无效')
        cmd = Twist(*row)
        if i < setup and (cmd.v > 0 or cmd.w or (i == setup-1 and cmd != STOP)):
            raise ValueError('连续对正前退让轨迹不符')
        straight = entry and i >= insert
        if straight:
            rel = target.inverse().compose(center)
            if i == insert and 'insertion_start' in fine:
                try:
                    verify_start_pose(fine['insertion_start'], [pose.x, pose.y, pose.yaw])
                except ValueError as exc:
                    raise ValueError('连续对正的直行起点不符') from exc
            if (cmd.w or state.twist.w or cmd.v < 0 or abs(rel.y) > FINE_XY_M
                    or abs(rel.yaw) > GATE_YAW_RAD or rel.x > FINE_XY_M or
                    (i == insert and not run_in-1e-10 <= -rel.x <= entry['back_m']+1e-10)):
                raise ValueError('连续对正未保留末段直线入位')
        previous = state.twist
        reverse += DT * max(0., -(cmd.v+previous.v)/2)
        sweep = DT * (max(previous.speed, cmd.speed)+radius*max(abs(previous.w), abs(cmd.w)))
        if not field.map.footprint_free(center, model, field.margin+sweep):
            raise ValueError('连续对正的车身扫掠净距不足')
        pose, state, _ = motion_step(model, pose, state, cmd, DT)
        if cmd.v:
            sign = 1 if cmd.v > 0 else -1
            reversals += int(sign * previous_sign < 0)
            previous_sign = sign
        if (state.twist != cmd or abs(cmd.v) > model.fine_speed or reversals > 1 or (entry and i >= setup and cmd.v < 0)
                or abs(cmd.w) > .35 or (i == len(steps)-1 and cmd != STOP)):
            raise ValueError('连续对正速度、加速度或运动方向不符')
        center = model.center(pose)
        remaining = math.hypot(center.x-target.x, center.y-target.y)
        peak = max(peak, remaining)
        if i >= setup:
            outward += max(0., remaining-distance)
        elif reverse > min(field.map.resolution, initial/4)+1e-10:
            raise ValueError('连续对正前退让距离过长')
        if outward > FINE_XY_M + 1e-10:
            raise ValueError('连续对正使中心远离目标')
        distance = remaining
        if i % 5 == 0:
            sample = samples[i//5]
            if (not isinstance(sample, list) or len(sample) != 4
                    or sample[3] != ('adjust' if i < setup else 'insert' if straight else 'curve')
                    or not all(type(x) in (int, float) and math.isfinite(x) for x in sample[:3])
                    or math.dist(sample[:2], (pose.x, pose.y)) > 1e-9
                    or abs(wrap(sample[2]-pose.yaw)) > 1e-9):
                raise ValueError('连续对正速度积分与实测轨迹不符')
    if 'reverse_m' in fine and not math.isclose(reverse, fine['reverse_m'], abs_tol=1e-9):
        raise ValueError('连续对正的倒行距离不符')
    if ('peak_distance_m' in fine or 'start_distance_m' in fine) and (
            not math.isclose(peak, fine.get('peak_distance_m', -1.), abs_tol=1e-9) or
            not math.isclose(initial, fine.get('start_distance_m', -1.), abs_tol=1e-9)):
        raise ValueError('连续对正的初始距离或最远距离不符')


def verify_point_alignment(trace, packet, model, passed):
    """Rebuild the pivot from the frozen map and verify the measured straight stroke."""
    entry = packet.get('entry')
    fine = trace.get('precision') or {}
    if passed:
        if fine.get('smooth_approach'):
            if (entry and entry.get('strategy') == 'normal' and not packet.get('station')
                    and not (trace.get('near_handoff') or {}).get('free_stroke')):
                raise ValueError('自由工位接续缺少近点交接证据')
            verify_smooth_approach(fine, packet, model)
        elif 'curve_steps' in fine or any(s and s[-1] == 'curve' for s in fine.get('samples', [])):
            raise ValueError('连续对正记录缺少对应的精停方式')
    if 'point_alignment' not in packet:
        if entry and entry.get('strategy') in ('point_axis', 'corridor-v1', 'turn-v1'):
            raise ValueError('未请求提前对正')
        return
    from .point_goals import point_entry, supports_point_entry
    from tools.planar_project import ProjectField
    from vehicle_core.drive import FINE_XY_M, GATE_YAW_RAD
    navigation = packet['settings']['navigation']
    if packet['point_alignment'] in ('corridor-v1', 'turn-v1'):
        from .point_goals import corridor_entry, turn_entry
        options = packet['settings']['nav_tuning']
        if (not packet.get('precision_stop') or packet.get('station') or packet.get('continuous')
                or packet.get('arrival_profile') or 'members' in packet or packet.get('depart')
                or (model.name, navigation['planner'], navigation['controller']) != ('differential', 'smac', 'graceful')
                or packet['settings'].get('planar_profile') != 'graceful-v1'
                or options.get('angle_quantization_bins') != 360 or options.get('hybrid_forward') != 1
                or options.get('graceful_final_rotation') != 1):
            raise ValueError('通道进场与任务不符')
        field = ProjectField(packet, model)
        choose = turn_entry if packet['point_alignment'] == 'turn-v1' else corridor_entry
        expected = choose(field.map, model, field.destination, field.margin, Pose(*packet['start']))
        if not expected or entry != expected or trace.get('entry') != expected:
            raise ValueError('通道进场与地图、起点或原目标不符')
        if passed:
            verify_start_pose(trace.get('goal'), field.goal)
            fine = trace.get('precision') or {}
            center = model.center(Pose(*fine['start_base']))
            error = math.dist((center.x, center.y), entry['gate'][:2])
            if not math.isclose(error, fine.get('gate_error_m', -1.), abs_tol=1e-10):
                raise ValueError('通道进场接管误差不符')
        return
    automatic = packet['point_alignment'] in ('auto-axis-v1', 'auto-axis-v2')
    if (not packet.get('precision_stop') or packet.get('station') or packet.get('continuous')
            or packet.get('arrival_profile') or 'members' in packet
            or packet.get('depart') or packet.get('link_grid_goal') or packet.get('hybrid_approach')
            or (automatic and (packet.get('straighten_pivot') or 'pivot_handoff_m' in packet))
            or (not automatic and not supports_point_entry(model.name, navigation['planner'], navigation['controller'],
                                                          straighten=bool(packet.get('straighten_pivot'))))):
        raise ValueError('提前对正与任务不符')
    field = ProjectField(packet, model)
    goal = field.destination
    handoff = packet.get('pivot_handoff_m', 0.)
    if 'pivot_handoff_m' in packet and handoff != packet['settings']['nav_tuning'].get('goal_xy_m'):
        raise ValueError('提前对正转身预留与导航交接范围不符')
    if automatic:
        from .point_goals import precision_entry
        from vehicle_core.nav_config import GOAL_XY_M
        radius = packet['settings']['nav_tuning'].get('goal_xy_m', GOAL_XY_M)
        expected = precision_entry(field.map, model, goal, field.margin, Pose(*packet['start']), radius,
                                   legacy=packet['point_alignment'] == 'auto-axis-v1')
        if not expected:
            raise ValueError('自动接管点与地图净距不符')
        status = packet['point_alignment']
    else:
        status, expected = point_entry(field.map, model, goal, field.margin, Pose(*packet['start']), handoff_m=handoff)
    if status != packet['point_alignment'] or entry != expected or trace.get('entry') != entry:
        raise ValueError('提前对正接管点与原始目标或地图不符')
    if not entry or not passed:
        return
    verify_start_pose(trace.get('goal'), field.goal)
    if fine.get('smooth_approach'):
        return
    samples = fine.get('samples') or []
    back = entry['back_m']
    sign = 1 if back > 0 else -1
    phase = 'insert' if back > 0 else 'reverse_insert'
    if not samples or any(not isinstance(s, list) or len(s) != 4 or not all(
            type(v) in (int, float) and math.isfinite(v) for v in s[:3]) for s in samples):
        raise ValueError('缺少提前对正轨迹')
    first = next((i for i, s in enumerate(samples) if s[3] == phase), None)
    joined = fine.get('joined_insertion', False)
    if first is None or (first == 0) != joined or fine.get('corrected') is not True or any(s[3] != phase for s in samples[first:]):
        raise ValueError('缺少提前对正直线入位证据')
    if joined:
        from tools.planar_field import aligned_insertion
        if not aligned_insertion(field, model, Pose(*fine['start_base'])):
            raise ValueError('未对正就直接入位')
    gate = model.center(Pose(*(fine['start_base'] if joined else samples[first-1][:3])))
    error = math.dist((gate.x, gate.y), entry['gate'][:2])
    if ((not joined and error > FINE_XY_M) or abs(wrap(gate.yaw-goal.yaw)) > GATE_YAW_RAD
            or not math.isclose(error, fine.get('gate_error_m', -1.), abs_tol=1e-10)):
        raise ValueError('提前对正接管位姿不符')
    remaining = (math.dist((gate.x, gate.y), (goal.x, goal.y)) if joined else abs(back)) + FINE_XY_M
    # The trace retains every fifth 60 Hz actuator step, including the terminal hold.
    for s in samples[first:]:
        rel = goal.inverse().compose(model.center(Pose(*s[:3])))
        distance = -rel.x * sign
        if (abs(rel.y) > .002 or abs(rel.yaw) > .0006 or distance < -.002
                or not -1e-10 <= remaining-distance <= 5*DT*model.fine_speed + 2*FINE_XY_M):
            raise ValueError('提前对正入位方向、步长或轨迹偏离目标轴线')
        remaining = distance
    if abs(remaining) > FINE_XY_M:
        raise ValueError('提前对正未到达原目标')


def gate_destination_error(trace, packet, model):
    """At a failed handoff the navigation outcome measures the gate, not the destination."""
    if not packet.get('entry') or not trace.get('samples') or not trace.get('plan'):
        return None
    if ((trace.get('direction_audit') or {}).get('violation') or {}).get('stage') == 'plan':
        return None
    x, y, yaw = trace['samples'][-1][1:4]
    center = model.center(Pose(x, y, yaw))
    target = Pose(*packet['target'])
    return dict(center_error_m=math.hypot(center.x-target.x, center.y-target.y),
                yaw_error_rad=wrap(center.yaw-target.yaw))


def verify_guard(trace, packet, model, passed):
    """Keep pre-guard archives readable. Rebuild changed paths from the frozen map."""
    stats = trace.get('navigation_guard')
    approach = trace.get('approach_path')
    if stats is None and approach is None:
        return
    if (not isinstance(stats, dict) or stats.get('version') not in (1, 2)
            or any(type(stats.get(k)) is not int for k in ('checks', 'limited', 'brakes'))
            or type(stats.get('held', 0)) is not int or stats.get('held', 0) < 0
            or type(stats.get('pivot_steps', 0)) is not int or stats.get('pivot_steps', 0) < 0
            or type(stats.get('axis_steps', 0)) is not int or stats.get('axis_steps', 0) < 0
            or (stats.get('axis_steps') and (not model.holonomic or model.steering))
            or not 0 <= stats['brakes'] <= stats['limited'] - sum(stats.get(k, 0) for k in ('held', 'pivot_steps', 'axis_steps'))
            or stats['limited'] > stats['checks'] or stats['checks'] < len(trace.get('samples', []))
            or bool(stats['limited']) != bool(stats.get('first'))
            or (passed and stats.get('blocked'))
            or ((stats['limited'] or approach) and trace.get('native_target_passed'))):
        raise ValueError('导航制动检查记录与实际运动或到位来源不符')
    if approach is None:
        return
    from tools.planar_guard import approach_path
    from tools.planar_project import ProjectField
    nav = packet['settings']['navigation']
    plan = trace.get('plan') or []
    index = approach.get('index') if isinstance(approach, dict) else None
    tail = approach.get('original_tail') if isinstance(approach, dict) else None
    if (nav['controller'] != 'graceful' or nav['planner'] not in ('navfn', 'smac2d')
            or packet.get('incoming_plan') or packet.get('controller_turn') or packet.get('link_grid_goal')
            or type(index) is not int or not 0 < index < len(plan) or not isinstance(tail, list)
            or not tail or tail[0] != plan[index] or tail[-1] != plan[-1]
            or any(not isinstance(p, list) or len(p) != 2 or not all(map(math.isfinite, p)) for p in tail)):
        raise ValueError('进场改线缺少原始规划尾段或目标不符')
    field = ProjectField(packet, model)
    rebuilt = approach_path(field, plan[:index] + tail, packet['settings']['nav_tuning'].get('graceful_max_m', 1.))
    if (not rebuilt or rebuilt[1] != approach
            or abs(wrap(trace['planner_endpoint_yaw_rad']-field.goal[2])) > 1e-8):
        raise ValueError('进场转向扫掠与冻结地图不符')
    expected = plan[:index+1] + rebuilt[0]
    if not same_tracking_path(trace, expected, packet['settings'].get('planar_profile')):
        raise ValueError('实际跟踪路径与进场扫掠检查不符')


def verify_project_trace(trace, packet, passed):
    """Use the same snapshot, physical limits and destination checks in Studio and batch runs."""
    if not packet.get('navigation_identity') or packet['navigation_identity'] != trace.get('navigation_identity'):
        raise ValueError('缺少或不匹配的车辆与导航配置核验记录，请同步二维工具')
    if packet.get('direction_checks'):
        audit = trace.get('direction_audit') or {}
        rules = packet['direction_checks']
        counts = audit.get('samples') or {}
        if audit.get('rules') != rules or (passed and (audit.get('failure') or audit.get('violation') or
                any(counts.get(k, 0) < 2 or len(audit.get('against_m', {}).get(k, [])) != len(rules)
                    or any(not 0 <= v <= 1e-8 for v in audit['against_m'][k]) for k in ('plan','motion')))):
            raise ValueError('单向区检查记录与项目不符，或缺少规划、执行证据')
    if trace.get('project_key') != packet['key']:
        raise ValueError('Project snapshot mismatch')
    if (trace.get('station') != packet['station'] or trace.get('entry') != packet.get('entry')
            or trace.get('destination') != packet['target']):
        raise ValueError('预演接管点或工位与当前任务不符，请同步二维工具')
    if trace.get('static_clearance_m') != packet['settings']['clearance_m']['static']:
        raise ValueError('预演未按项目静态净距检查，请同步二维工具')
    response = trace.get('drive_response') or {}
    model = load_model(packet['vehicle'])
    verify_guard(trace, packet, model, passed)
    if (trace.get('heading_correction') or {}).get('kind') == 'lattice_gate':
        from tools.planar_matrix import lattice_heading, verify_path_endpoint
        from tools.planar_project import ProjectField
        verify_path_endpoint(trace)
        recalculated = lattice_heading(ProjectField(packet, model), packet, trace['planner_path'][-1])
        if not recalculated or any(not abs(recalculated[k]-trace['heading_correction'][k]) <= 1e-12
                                   for k in ('planner_yaw_rad', 'control_yaw_rad')):
            raise ValueError('Lattice 末端航向不属于最近运动基元或转向扫掠受限')
    verify_grid_link(trace, packet, model, passed)
    verify_controller_turn(trace, packet, model, passed)
    verify_point_alignment(trace, packet, model, passed)
    if response.get('tau_ms', 0) != packet.get('drive_rise_ms', 0) or (
            passed and packet.get('drive_rise_ms') and not (
                response.get('model') == 'projected_rise_v1' and
                math.isclose(response.get('radius_m', 0), max(math.hypot(*p) for p in model.footprint)) and
                response.get('steps', 0) >= len(trace['samples']) > 0 and
                0 < response.get('affected', 0) <= response['steps'] and
                0 < response.get('min_scale', 1.) < 1.)):
        raise ValueError('驱动建速扰动与项目不一致或缺少实际生效证据')
    if trace.get('disturbance') != packet['disturbance']:
        raise ValueError('雷达压力测试设置与运行记录不一致')
    if trace.get('motion') != {k: getattr(model, k) for k in MOTION_FIELDS}:
        raise ValueError('实际底盘运动参数与批次不一致，请同步二维工具版本')
    if packet['settings'].get('planar_profile'):
        verify_graceful(trace, packet, passed)
    if packet.get('start_steers') is not None and trace.get('start_steers') != packet['start_steers']:
        raise ValueError('连续任务未继承上一段的停稳舵角')
    if passed or trace.get('start_base') is not None:
        origin = model.base(Pose(*packet['start']))
        verify_start_pose(trace.get('start_base'), packet.get('base', [origin.x, origin.y, origin.yaw]))
    if passed:
        measurement = verify_arrival_samples(trace, packet, model)
        if packet.get('direction_checks'):
            verify_directions(trace, packet, model)
    if packet.get('depart') and passed:
        departure = trace.get('departure') or {}
        from tools.planar_corridor import applies
        from tools.planar_project import check_departure_plan
        if ('departure_sweep_version' in trace and (trace['departure_sweep_version'] != 1 or
                (applies(packet, packet['next_stop']['index']) and
                 'corridor' not in (trace.get('departure_plan') or {})))):
            raise ValueError('缺少退站前车身扫掠证据')
        check_departure_plan(trace.get('departure_plan'), packet, model, departure)
        samples = departure.get('samples') or []
        from itertools import groupby
        phases = ['exit', 'turn', 'depart']
        align = trace['departure_plan'].get('corridor', {}).get('alignment')
        if align:
            from tools.planar_field import departure_trial
            from tools.planar_project import ProjectField
            rebuilt = departure_trial(ProjectField(packet, model), model, trace['precision'], alignment=align)
            # libm can round the same trigonometric operation one ulp apart
            # on the ROS worker and audit host. Do not relax any pose limit.
            if (not rebuilt['passed'] or len(rebuilt['samples']) != len(samples)
                    or rebuilt['final_steers'] != departure['final_steers']
                    or rebuilt['elapsed_s'] != departure['elapsed_s']
                    or not abs(rebuilt['reverse_m']-departure['reverse_m']) <= 1e-10
                    or any(a[3:] != b[3:] or not math.dist(a[:3], b[:3]) <= 1e-10
                           for a, b in zip(rebuilt['samples'], samples))):
                raise ValueError('无法复现退站与绕行起步转向')
            phases.append('align')
        if (not departure.get('passed') or not samples or not departure.get('reverse_m', 0) > 0
                or not all(isinstance(r, list) and len(r) >= 4 for r in samples)
                or samples[0][:3] != trace['precision']['final_base']
                or samples[-1][:3] != departure.get('final_base')
                or len(departure.get('final_steers', [])) != len(trace['precision']['final_steers'])
                or [phase for phase, _ in groupby(r[3] for r in samples)] != phases):
            raise ValueError('缺少连续任务退站、转向或倒车离开证据')
    if passed and packet.get('incoming_plan'):
        verify_incoming_path(trace, packet['incoming_plan'], packet['settings'].get('planar_profile'))
    return measurement if passed else None


def same_tracking_path(trace, expected, profile):
    actual = trace.get('plan') or []
    if (profile == 'graceful-v1' and trace.get('final_segment_sampled') and
            len(actual) == len(expected) + 1):
        index = next((i for i, point in enumerate(expected) if actual[i] != point), len(expected))
        if 0 < index < len(expected):
            a, p, b = actual[index-1:index+2]
            if math.isclose(math.dist(a, p) + math.dist(p, b), math.dist(a, b), rel_tol=0., abs_tol=1e-12):
                actual = actual[:index] + actual[index+1:]
    return actual == expected


def verify_incoming_path(trace, incoming, profile):
    expected = [point[:2] for point in incoming['path']]
    if (not trace.get('used_preplan') or trace.get('start_base') != incoming['start']
            or not same_tracking_path(trace, expected, profile)):
        raise ValueError('下一站未使用退站前规划的路线')


def fleet_samples(trace):
    return trace['samples'] + trace.get('fleet_precision_samples', [])


def verify_fleet_precision(trace, required):
    frames = trace.get('fleet_precision_samples')
    fine = trace.get('precision')
    if (not isinstance(frames, list) or (not required and (frames or fine))
            or (required and not trace.get('failures') and not fine)):
        raise ValueError('车队精停开关与运行记录不符')
    if not fine or not fine.get('passed'):
        return
    if 'channel_hold_ticks' in trace:
        from tools.nav2_planar import stopped_span
        count = trace['channel_hold_ticks']
        if (type(count) is not int or not 0 <= count < len(frames)
                or stopped_span(frames) < PROJECT_HOLD_S
                or (count and any(s[1:4] != fine['final_base'] or any(s[i] for i in (4,5,13))
                                  for s in frames[-count:]))):
            raise ValueError('车队共同时间缺少完整停稳窗口')
        if count:
            frames = frames[:-count]
    tail = fine.get('hold_samples') or []
    if (not frames or not tail or not math.isclose(len(frames)*DT, fine.get('elapsed_s', -1))
            or frames[-1][1:4] != fine.get('final_base') or tail[-1][0] != len(frames)
            or [s[1:4] for s in frames[::5]] != [s[:3] for s in fine.get('samples', ())]
            or bool(fine.get('corrected')) != any(any(s[i] for i in (4,5,13)) for s in frames)):
        raise ValueError('精停时长、末帧或修正动作与共同轨迹不符')
    actual = [trace['samples'][-1], *frames]
    for sample in tail:
        if not 0 <= sample[0] < len(actual):
            raise ValueError('精停停稳帧越界')
        s = actual[sample[0]]
        if sample[1:] != [*s[1:6], s[13]]:
            raise ValueError('停稳证据与共同轨迹不符')


def verify_fleet_ticks(members):
    # Earlier arrivals finish recording first, but their clocks must be exact prefixes.
    timelines = [[sample[0] for sample in fleet_samples(m)] for m in members]
    longest = max(timelines, key=len)
    if (any(not t or t != longest[:len(t)] for t in timelines)
            or not 0 < longest[0] <= HEARTBEAT_S
            or any(not 0 < b-a <= HEARTBEAT_S for a,b in pairwise(longest))):
        raise ValueError('车队轨迹缺失或未按同一仿真时钟采样')


def verify_fleet_wait(trace, model):
    """Only the designated pullout can precede a car's corridor start."""
    name = trace['robot']
    samples = fleet_samples(trace)
    events = {e['event']: e['seconds'] for e in trace['traffic']}
    start = events.get('start', math.inf)
    release = events.get('clear')
    bay = trace['reservation']['bay']
    if 'arrived' in events and not 0 <= events['arrived'] - samples[-1][0] <= HEARTBEAT_S:
        raise ValueError(f'{name}: 到达放行时间与停稳轨迹不符')
    if bay is not None:
        if release is None:
            return  # An interrupted pullout has not released any peers.
        stopped = [s for s in samples if s[0] <= release]
        if not stopped or release - stopped[-1][0] > HEARTBEAT_S:
            raise ValueError(f'{name}: 退让位放行时缺少停稳证据')
        last = stopped[-1]
        center = model.center(Pose(*last[1:4]))
        checker = trace['checker']
        if (math.hypot(center.x-bay[0], center.y-bay[1]) > min(.1, checker['xy_goal_tolerance'])
                or abs(wrap(center.yaw-bay[2])) > checker['yaw_goal_tolerance']):
            raise ValueError(f'{name}: 退让位放行位置与预约不符')
        first = next((s for s in reversed(stopped) if last[0] - s[0] >= PROJECT_HOLD_S - 1e-8), None)
        if first is None:
            raise ValueError(f'{name}: 退让位停稳时间不足')
        since, parked = first[0], last[1:4]
    else:
        since, parked = 0., trace['start_base']
    if any(any(s[i] for i in (4, 5, 13)) or any(abs(a-b) > 1e-8 for a,b in zip(s[1:4], parked))
           for s in samples if since <= s[0] < start):
        raise ValueError(f'{name}: 未获放行或停稳期间车辆发生运动')


def verify_fleet_motion(traces, models, margin):
    """Replay relative sweeps from the common clock, including early parked cars."""
    from vehicle_core.drive import increment
    from vehicle_core.traffic import check_sweeps
    from tools.planar_peer_guard import check_peer_braking
    previous, radii = {}, {}
    samples = {t['robot']: fleet_samples(t) for t in traces}
    for trace, model in zip(traces, models, strict=True):
        name = trace['robot']
        columns = trace['columns']
        if columns[:6] != ['seconds', 'x', 'y', 'yaw', 'v', 'w'] or columns[13:14] != ['vy']:
            raise ValueError(f'{name}: 车队运动采样列不完整')
        if any(len(s) != len(columns) or not all(math.isfinite(s[k]) for k in (0,1,2,3,4,5,13))
               for s in samples[name]):
            raise ValueError(f'{name}: 车队运动采样无效')
        previous[name] = (Pose(*trace['start_base']), STOP)
        radii[name] = max(math.hypot(x,y) for x,y in model.footprint)
        verify_fleet_wait(trace, model)
    last = 0.
    for i, row in enumerate(max(samples.values(), key=len)):
        elapsed = row[0] - last
        last = row[0]
        moves = {}
        for trace, model in zip(traces, models, strict=True):
            name = trace['robot']
            before, old = previous[name]
            if i >= len(samples[name]):
                moves[name] = model.envelope_pose(before), 0.
                continue
            dt = DT if i >= len(trace['samples']) else elapsed
            s = samples[name][i]
            pose, new = Pose(*s[1:4]), Twist(s[4], s[5], s[13])
            motion = new if model.steering else Twist.from_vector(
                tuple((a+b)/2 for a,b in zip(old.vector, new.vector, strict=True)))
            predicted = increment(before, motion, dt)
            reach = dt * (max(old.speed,new.speed) + radii[name]*max(abs(old.w),abs(new.w)))
            if ((not model.holonomic and abs(new.vy) > 1e-6)
                    or math.hypot(pose.x-predicted.x, pose.y-predicted.y) > 1e-8
                    or abs(wrap(pose.yaw-predicted.yaw)) > 1e-8):
                raise ValueError(f'{name}: 车队位姿与运动采样不符')
            moves[name] = model.envelope_pose(before), reach
            previous[name] = pose, new
        check_sweeps(moves, margin)
        if 'peer_brakes' in traces[0]:
            check_peer_braking({t['robot']: (m, *previous[t['robot']])
                                for t, m in zip(traces, models, strict=True)}, margin)


def verify_reservations(traces, plan):
    """Recheck hand-offs on the common clock, including partially failed batches."""
    from math import isfinite
    releases = {}
    for trace in traces:
        name = trace['robot']
        rule = plan[name]
        expected = (['clear'] if rule['bay'] else []) + ['start', 'arrived']
        events = trace['traffic']
        kinds = [e['event'] for e in events]
        arrived = trace['navigation_passed'] and not trace.get('failures')
        if trace.get('near_handoff') is not None and not trace.get('failures'):
            # Cancellation alone never releases the route. Full fleet motion,
            # time, readback and frozen-map verification remain mandatory.
            arrived = bool(trace.get('precision', {}).get('passed') and
                           trace.get('fleet_precision_samples') and not handoff_failures(trace))
        if (trace['reservation'] != rule or kinds != expected[:len(kinds)] or
                arrived != (kinds == expected)):
            raise ValueError(f'{name}: reservation sequence mismatch')
        last = 0.
        for event in events:
            stamp = event['seconds']
            if not isfinite(stamp) or stamp < last:
                raise ValueError(f'{name}: invalid reservation time')
            last = releases[name+':'+event['event']] = stamp
    for name, rule in plan.items():
        start = releases.get(name+':start')
        if start is not None and any(token not in releases or releases[token] > start for token in rule['after']):
            raise ValueError(f'{name}: started without corridor release')
