"""Isolated Jazzy planar regression. Ideal odometry; no real hardware or Isaac."""
import argparse
import json
import math
import os
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import uuid

from tools.check_nav2_jazzy import check
from tools.planar_field import STANDARD_CLEARANCE_M, FIELDS, navigation_outcome, precision_trial, trial_model, MOTION_FIELDS
from vehicle_core.drive import Actuation, motion_step
from vehicle_core.model import Pose, Twist as Demand
from vehicle_core.model import MODELS
from vehicle_core.nav_config import travel_policy, nav_parameters, parameter_yaml, native_arrival, NATIVE_TARGET


def sample_final_segment(poses, radius):
    """Preserve the exact endpoint and polyline; no motion or goal substitution.

    Jazzy Graceful switches to rotation on *integrated remaining path length*.
    When pruning leaves only the final point that length is zero. Keep a point
    just over one checker radius upstream so pruning occurs inside the radius.
    """
    from copy import deepcopy
    a, b = poses[-2:]
    p, q = a.pose.position, b.pose.position
    distance = math.hypot(p.x-q.x, p.y-q.y)
    gap = radius * 1.2
    if distance <= gap:
        return False
    sample = deepcopy(b)
    sample.pose.position.x = q.x + (p.x-q.x)*gap/distance
    sample.pose.position.y = q.y + (p.y-q.y)*gap/distance
    poses.insert(-1, sample)
    return True


def configure_travel(case):
    # The selector is consumed by adaptive.xml, not by a standalone FollowPath goal.
    if case.project and travel_policy(case.model, case.settings) == 'adaptive':
        case.settings['travel_policy'] = 'adaptive'
        case.behavior_tree = True


def feedback_period(case):
    # Resolve high-rate commands with two odometry ticks per controller interval.
    hz = nav_parameters(case)['controller_server']['ros__parameters']['controller_frequency']
    return min(.02, .5/hz)


def exercise(node, case, call):
    import rclpy
    robot = participant(node, case, call)
    advance, publish, activate = next(robot)
    def step():
        advance(time.monotonic())
        publish(node.get_clock().now().to_msg(), [])
    node.create_timer(feedback_period(case), step)
    activate()
    for _ in robot:
        try:
            rclpy.spin_once(node, timeout_sec=.02)
        except (ValueError, RuntimeError, TimeoutError) as exc:
            robot.throw(exc)


def participant(node, case, call):
    """Same ROS I/O and action state machine in single-vehicle and fleet worlds."""
    if case.project:
        from tools.planar_project import ProjectField
        field = ProjectField(case.project, case.model)
    else:
        from dataclasses import replace
        field = replace(FIELDS[case.scene], margin=case.settings['clearance_m']['static'])
    from tools.planar_project import ScanChannel
    channel = ScanChannel(case.project.get('disturbance') if case.project else None)
    gx, gy, heading = field.goal
    target_base = Pose(*field.goal)
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped, Twist
    from lifecycle_msgs.msg import Transition
    from lifecycle_msgs.srv import ChangeState
    from nav_msgs.msg import OccupancyGrid, Odometry
    from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
    from rclpy.action import ActionClient
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage

    tf = node.create_publisher(TFMessage, 'tf', 50)
    odom = node.create_publisher(Odometry, 'odom', 10)
    scan = node.create_publisher(LaserScan, 'scan', 10)
    grid = node.create_publisher(OccupancyGrid, 'map', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    world = OccupancyGrid()
    world.header.frame_id = 'map'
    world.info.width = world.info.height = 200
    world.info.resolution = .05
    world.info.origin.position.x = world.info.origin.position.y = -5.
    if case.project:
        world.info.width, world.info.height = field.map.width, field.map.height
        world.info.resolution = float(field.map.resolution)
        world.info.origin.position.x, world.info.origin.position.y = map(float, field.map.origin[:2])
    world.data = field.grid()
    grid.publish(world)
    base, frame = case.frame('base_link'), case.frame('odom')
    x = y = yaw = peak = lateral = 0.
    if case.project:
        x, y, yaw = field.start.x, field.start.y, field.start.yaw
    state = Actuation.stopped(case.model)
    previous = time.monotonic()
    last_preview = previous
    travel = 0.
    trace = []
    hits = 0
    command = Twist()
    last = 0.
    stages = {}
    received = {}
    events = []
    tracking_since = None
    def track_terminal(msg):
        nonlocal tracking_since
        if tracking_since is None and msg.header.frame_id == frame:
            tracking_since = time.monotonic()
    if case.settings['nav_tuning'].get('terminal_range_m'):
        node.create_subscription(PoseStamped, 'terminal_tracking_pose', track_terminal, 10)
    steering = []
    def track_steer(msg):
        steering.append((time.monotonic(), *[float(v) for v in msg.data[:7]]))
    from std_msgs.msg import Float64MultiArray
    node.create_subscription(Float64MultiArray, 'terminal_steer_targets', track_steer, 10)
    from nav2_msgs.msg import CollisionMonitorState
    node.create_subscription(CollisionMonitorState, 'collision_monitor_state',
        lambda msg: events.append((time.monotonic(), msg.action_type, msg.polygon_name)), 10)
    counts = dict.fromkeys(('cmd_vel_nav', 'cmd_vel_smoothed', 'cmd_vel'), 0)

    def receive(msg, *, topic):
        nonlocal command, last
        received[topic] = time.monotonic()
        counts[topic] += 1
        stages[topic] = (msg.twist.linear.x, msg.twist.angular.z)
        if topic == 'cmd_vel':
            command = msg.twist
            last = time.monotonic()

    from functools import partial
    for topic in counts:
        node.create_subscription(TwistStamped, topic, partial(receive, topic=topic), 10)

    selector = None
    changes = []
    def deliver_scan(msg):
        scan.publish(msg)
        if selector is not None:
            stamp = time.monotonic_ns()
            old = selector.controller
            if selector.update(stamp, Pose(x,y,yaw), state.twist.speed, case.model, msg.ranges) != old:
                choose()

    last_scan = -math.inf
    def advance(now):
        nonlocal x, y, yaw, previous, peak, lateral, travel, state
        dt = now - previous
        previous = now
        if dt > .25:
            raise RuntimeError('Simulator missed heartbeat')
        vel = command if now-last < .2 else Twist()
        demand = Demand(vel.linear.x, vel.angular.z, vel.linear.y)
        if selector is not None:
            demand = selector.bound(demand)
        if getattr(case, "parked", False) and any(demand.vector):
            raise RuntimeError("Motion requested after verified stop")
        if not all(map(math.isfinite, demand.vector)) or (not case.model.holonomic and abs(demand.vy) > 1e-6):
            raise ValueError('Invalid body command')
        before = Pose(x,y,yaw)
        pose_after, state, envelope = motion_step(case.model, Pose(x,y,yaw), state, demand, dt)
        x, y, yaw = pose_after.x, pose_after.y, pose_after.yaw
        v, w, vy = state.twist.v, state.twist.w, state.twist.vy
        peak = max(peak, abs(v))
        travel += state.twist.speed*dt
        lateral = max(lateral, abs(y))
        trace.append((now, x, y, yaw, v, w, *stages.get('cmd_vel_nav',(None,None)),
                      *stages.get('cmd_vel_smoothed',(None,None)),
                      *(now-received[k] if k in received else None for k in counts), vy))
        return before, pose_after, envelope

    def publish(stamp, peers):
        nonlocal last_scan, hits, last_preview
        now = previous
        v, w, vy = state.twist.v, state.twist.w, state.twist.vy
        if case.output and now-last_preview > .25:
            last_preview = now
            # Bound only the live overlay. Full-resolution samples remain in the evidence.
            stride = max(5, math.ceil(len(trace)/800))
            tmp = case.output.with_suffix('.tmp')
            tmp.write_text(json.dumps(dict(scene=case.scene, goal=field.goal, boxes=field.boxes,
                footprint=case.model.footprint, xy=[[r[1],r[2]] for r in trace[::stride]] + [[x,y]], speed=state.twist.speed, yaw=yaw,
                distance=field.errors(x,y,yaw)[0], monitor=events[-1][1:] if events else None,
                plan=[[p.pose.position.x,p.pose.position.y] for p in path.poses] if path else [])))
            tmp.replace(case.output.with_suffix('.live.json'))
        if field.collision(case.model.footprint, x, y, yaw):
            if not case.project and not FIELDS[case.scene].collision(case.model.footprint, x, y, yaw):
                raise RuntimeError(f'Static clearance below {field.margin} m at {x}, {y}, {yaw}')
            if case.project and field.clearance_failure:
                raise RuntimeError(f'Static clearance below {field.margin} m at {x}, {y}, {yaw}')
            raise RuntimeError(f'Footprint contact at {x}, {y}, {yaw}')
        origin = TransformStamped(child_frame_id=frame)
        origin.header.frame_id, origin.header.stamp = 'map', stamp
        pose = TransformStamped(child_frame_id=base)
        pose.header.frame_id, pose.header.stamp = frame, stamp
        pose.transform.translation.x, pose.transform.translation.y = x, y
        pose.transform.rotation.z, pose.transform.rotation.w = math.sin(yaw/2), math.cos(yaw/2)
        tf.publish(TFMessage(transforms=[origin, pose]))
        msg = Odometry(header=pose.header, child_frame_id=base)
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation = pose.transform.rotation
        msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.angular.z = v, vy, w
        odom.publish(msg)
        # Project lidar is 10 Hz; integrating motion and publishing odometry remain 50 Hz.
        channel.drain(now, deliver_scan)
        if now-last_scan < (.099 if case.project else .019):
            return
        last_scan = now
        ranges = field.ranges(x, y, yaw)
        if peers:
            from vehicle_core.traffic import planning_ranges
            gaps = case.settings['clearance_m']
            extra = max(0., gaps['vehicle'] - gaps['static'])
            peers = [(pose, w+extra, h+extra) for pose,w,h in peers]
            merged = planning_ranges(ranges, Pose(x,y,yaw), peers)
            case.peer_beams += sum(a < b for a,b in zip(merged, ranges))
            ranges = merged
        hits += sum(map(math.isfinite, ranges))
        rays = LaserScan(angle_min=-math.pi, angle_max=math.pi-math.pi/180, angle_increment=math.pi/180,
                         range_min=.03, range_max=12., ranges=ranges)
        rays.header.frame_id, rays.header.stamp = base, stamp
        channel.push(now, rays, deliver_scan)

    path = None
    use_tree = getattr(case, 'behavior_tree', False)
    adaptive = case.settings.get('travel_policy') == 'adaptive'
    if adaptive:
        from std_msgs.msg import String
        from vehicle_core.travel import TravelSelector
        choice = node.create_publisher(String, 'travel_controller', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        def choose():
            choice.publish(String(data=selector.controller))
            changes.append(dict(seconds=time.monotonic()-begin, controller=selector.controller,
                                reason=selector.reason))
    if use_tree:
        from nav_msgs.msg import Path as RosPath
        def record_plan(msg):
            nonlocal path
            if msg.header.frame_id == 'map' and msg.poses:
                path = msg
                if selector is not None:
                    selector.plan(time.monotonic_ns(), [(p.pose.position.x, p.pose.position.y) for p in msg.poses])
        node.create_subscription(RosPath, 'plan', record_plan, 10)

    def activate():
        servers = ['collision_monitor', 'velocity_smoother', 'controller_server', 'planner_server']
        if use_tree:
            servers.extend(['behavior_server', 'smoother_server', 'bt_navigator'])
        for name in servers:
            req = ChangeState.Request(transition=Transition(id=Transition.TRANSITION_ACTIVATE))
            if not call(name+'/change_state', ChangeState, req).success:
                raise RuntimeError('Failed to activate '+name)

    yield advance, publish, activate

    def run(action, name, goal):
        client = ActionClient(node, action, name)
        def wait(test, seconds):
            deadline = time.monotonic()+seconds
            while not test():
                if time.monotonic() > deadline:
                    raise TimeoutError(f'{name}: {counts}, x={x}')
                yield
        try:
            yield from wait(client.server_is_ready, 4)
            sent = client.send_goal_async(goal)
            yield from wait(sent.done, 4)
            if not sent.result().accepted:
                raise RuntimeError(name+' rejected')
            result = sent.result().get_result_async()
            yield from wait(result.done, 110 if case.project or case.settings['nav_tuning'].get('rpp_center_budget') else 45)
            reply = result.result()
            if reply.status != GoalStatus.STATUS_SUCCEEDED or reply.result.error_code:
                raise RuntimeError(f'{name}: {reply.result.error_code} {reply.result.error_msg} {counts} x={x}')
            return reply.result
        finally:
            client.destroy()

    target = PoseStamped()
    target.header.frame_id = 'map'
    target.pose.position.x, target.pose.position.y = gx, gy
    target.pose.orientation.z, target.pose.orientation.w = math.sin(heading/2), math.cos(heading/2)
    begin = getattr(case, 'begin', time.monotonic())
    path = None
    reservation = getattr(case, 'reservation', None)
    traffic = []
    sampled = False

    def save(report):
        if case.output:
            report['native_target_passed'] = native_arrival(report.get('navigation_outcome'),
                report['navigation_passed'] and not getattr(field, 'entry', None)
                and case.navigation_readback.get('status') == 'matched', case.settings['nav_tuning'])
            if case.settings.get('planar_profile'):
                report.update(planar_profile=case.settings['planar_profile'], final_segment_sampled=sampled,
                              planner_endpoint_m=[path.poses[-1].pose.position.x, path.poses[-1].pose.position.y]
                              if path and path.poses else None)
            report['execution'] = 'navigate_to_pose' if use_tree else 'planner_controller'
            if adaptive:
                report.update(travel_changes=changes, peak_lateral_mps=max((abs(s[-1]) for s in trace), default=0.))
            report['navigation_readback'] = case.navigation_readback
            if reservation is not None:
                report.update(reservation=reservation, traffic=traffic)
            report['peer_beams'] = getattr(case, 'peer_beams', 0)
            report['feedback_period_s'] = getattr(case, 'world_period', feedback_period(case))
            report['checker'] = nav_parameters(case)['controller_server']['ros__parameters']['goal_checker']
            report['motion'] = {key: getattr(case.model, key) for key in MOTION_FIELDS}
            report['low_rtf'] = case.settings['low_rtf']
            report['static_clearance_m'] = field.margin
            if case.project:
                report['station'] = field.station
                report['clearance_failure'] = field.clearance_failure
                report.update(disturbance=channel.profile, scan_stats=channel.stats, project_key=case.project['key'], entry=field.entry, destination=case.project['target'], start_base=[field.start.x,field.start.y,field.start.yaw])
            report.update(plan=[[p.pose.position.x,p.pose.position.y] for p in (path.poses if path else [])],
                          boxes=field.boxes, columns=['seconds','x','y','yaw','v','w','nav_v','nav_w','smooth_v','smooth_w',
                          'nav_age_s','smooth_age_s','output_age_s','vy'], model=case.model.name, footprint=case.model.footprint,
                          monitor_events=[dict(seconds=t-begin, action=a, polygon=p) for t,a,p in events],
                          steering_columns=['seconds','actual_steer_1','actual_steer_2','target_steer_1','target_steer_2','wheel_speed_1','wheel_speed_2','mode'],
                          steering=[[t-begin,*rest] for t,*rest in steering if t>=begin],
                          samples=[[t-begin,*rest] for t,*rest in trace if t>=begin])
            if reservation is not None:
                # Serializing a finished car must not block the other cars’ shared heartbeat.
                case.fleet_trace = report
            else:
                with case.output.open('x') as out:
                    json.dump(report, out, allow_nan=False)

    def navigate(destination):
        nonlocal path, tracking_since, sampled, selector
        if adaptive:
            selector = TravelSelector()
            choose()
        tracking_since = None
        sampled = False
        if use_tree:
            from vehicle_core.course import navigation_tree
            tree = Path(__file__).resolve().parents[1] / 'configs' / 'nav2' / navigation_tree(case.settings)
            goal = NavigateToPose.Goal(pose=destination, behavior_tree=str(tree.resolve(strict=True)))
            yield from run(NavigateToPose, 'navigate_to_pose', goal)
        else:
            goal = ComputePathToPose.Goal(goal=destination, planner_id='GridBased')
            path = (yield from run(ComputePathToPose, 'compute_path_to_pose', goal)).path
            if len(path.poses) < 2 or path.header.frame_id != 'map':
                raise RuntimeError('Invalid path')
            if case.settings.get('planar_profile'):
                server = nav_parameters(case)['controller_server']['ros__parameters']
                sampled = sample_final_segment(path.poses, server['goal_checker']['xy_goal_tolerance'])
            yield from run(FollowPath, 'follow_path', FollowPath.Goal(path=path, controller_id='FollowPath', goal_checker_id='goal_checker'))
        success = time.monotonic()
        at_success = dict(x=x, y=y, speed=state.twist.speed, angular=state.twist.w, distance_m=travel)
        if success-last > .2:
            raise RuntimeError('Stale final command at action success')
        # A command timeout alone is not a stop. Require an explicit zero and
        # a continuous window of stationary simulated odometry samples.
        deadline = time.monotonic()+4.
        quiet = None
        while time.monotonic() < deadline:
            yield
            sample = trace[-1]
            if (sample[0] >= success and command.linear.x == command.linear.y == command.angular.z == 0.
                    and sample[4] == sample[-1] == sample[5] == 0.):
                if quiet is None:
                    quiet = sample[0]
                if sample[0]-quiet >= case.hold:
                    break
            else:
                quiet = None
        else:
            raise RuntimeError('No sustained stop after action success')
        return success, at_success, quiet

    def release(event):
        stamp = time.monotonic() - begin
        case.released[case.robot+':'+event] = stamp
        traffic.append(dict(event=event, seconds=stamp))

    try:
        if reservation is not None:
            if reservation['bay'] is not None:
                bay = Pose(*reservation['bay'])
                dest = case.model.base(bay)
                refuge = PoseStamped(header=target.header)
                refuge.pose.position.x, refuge.pose.position.y = dest.x, dest.y
                refuge.pose.orientation.z, refuge.pose.orientation.w = math.sin(dest.yaw/2), math.cos(dest.yaw/2)
                yield from navigate(refuge)
                center = case.model.center(Pose(x,y,yaw))
                # reserve() leaves 100 mm of extra corridor clearance at the bay.
                # This is not a final goal and must never borrow a docking capture radius.
                checker = nav_parameters(case)['controller_server']['ros__parameters']['goal_checker']
                if (math.hypot(center.x-bay.x, center.y-bay.y) > min(.1, checker['xy_goal_tolerance'])
                        or abs(math.remainder(center.yaw-bay.yaw, math.tau)) > checker['yaw_goal_tolerance']):
                    raise RuntimeError('Pullout not reached; corridor still reserved')
                case.parked = True
                release('clear')
            while not all(token in case.released for token in reservation['after']):
                if time.monotonic()-begin > 110:
                    raise TimeoutError('Traffic reservation timeout')
                yield
            if reservation['after']:
                # A departing peer can leave sparse laser cells behind. Only refresh
                # the global planning grid; local avoidance and monitor stay live.
                from nav2_msgs.srv import ClearEntireCostmap
                call('global_costmap/clear_entirely_global_costmap', ClearEntireCostmap,
                     ClearEntireCostmap.Request())
                scans = channel.stats['published']
                deadline = time.monotonic()+4.
                while channel.stats['published'] < scans+3:
                    if time.monotonic() > deadline:
                        raise TimeoutError('No fresh scans after corridor release')
                    yield
                hz = nav_parameters(case)['global_costmap']['global_costmap']['ros__parameters']['update_frequency']
                refreshed = time.monotonic()+2/hz
                while time.monotonic() < refreshed:
                    yield
            case.parked = False
            release('start')
        success, at_success, quiet = yield from navigate(target)
    except (RuntimeError, TimeoutError, ValueError) as exc:
        distance, angle = field.errors(x,y,yaw)
        save(dict(case.settings['navigation'], scene=case.scene, goal=field.goal, tuning=case.settings['nav_tuning'],
                  navigation_passed=False, navigation_outcome=navigation_outcome(case.model, target_base, trace, tracking_since) if trace else None,
                  final_error_m=distance, yaw_error_rad=angle, final_x=x, final_y=y, failures=[str(exc)]))
        raise
    error, yaw_error = field.errors(x,y,yaw)
    goal = nav_parameters(case)['controller_server']['ros__parameters']['goal_checker']
    failures = []
    if not all(counts.values()) or not 0 < peak <= case.model.forward+1e-6:
        failures.append('velocity chain')
    if field.boxes and not hits:
        failures.append('no obstacle returns')
    if error > goal['xy_goal_tolerance'] or abs(yaw_error) > goal['yaw_goal_tolerance']:
        failures.append('settled pose outside tolerance')
    report = dict(case.settings['navigation'], scene=case.scene, tuning=case.settings['nav_tuning'],
                  goal=field.goal, checker=goal, path_points=len(path.poses) if path else 0, commands=counts, scan_hits=hits,
                  at_success=at_success, final_x=x, final_y=y, peak_mps=peak, final_error_m=error,
                  yaw_error_rad=yaw_error, elapsed_s=success-begin, coast_m=travel-at_success['distance_m'],
                  settle_s=quiet-success, hold_s=case.hold, travel_m=travel, failures=failures)
    report['motion'] = {key: getattr(case.model, key) for key in MOTION_FIELDS}
    outcome = navigation_outcome(case.model, target_base, trace, tracking_since)
    report['navigation_outcome'] = outcome
    requested_xy = case.settings['nav_tuning'].get('goal_xy_m', goal['xy_goal_tolerance'])
    requested_yaw = case.settings['nav_tuning'].get('goal_yaw_rad', goal['yaw_goal_tolerance'])
    options = case.settings['nav_tuning']
    check_center = (requested_xy <= NATIVE_TARGET['goal_xy_m'] or options.get('terminal_range_m')
                    or (options.get('rpp_center_budget') and case.settings['navigation']['controller'] == 'rpp'))
    if check_center and outcome['center_error_m'] > requested_xy:
        failures.append('Centre outside requested navigation tolerance')
    if case.settings['nav_tuning'].get('terminal_range_m'):
        if not outcome['terminal_active']:
            failures.append('Missing terminal tracking evidence')
        elif outcome['overshoot_m'] > 1e-9 or outcome['reverse_m'] > 1e-9:
            failures.append('Forward approach crossed target or reversed')
    report['navigation_passed'] = not failures
    if (case.project and not case.precision and not failures
            and (outcome['center_error_m'] > requested_xy or abs(outcome['yaw_error_rad']) > requested_yaw)):
        failures.append('Final centre or heading outside configured tolerance')
    case.parked = not failures
    if reservation is not None and not failures:
        release('arrived')
    report['low_rtf'] = case.settings['low_rtf']
    if not failures and case.precision:
        report['precision'] = precision_trial(field, case.model, Pose(x,y,yaw), hold=case.hold, initial=state,
            allow_side=case.settings['nav_tuning'].get('travel_mode') != 2,
            tolerance=(requested_xy, requested_yaw))
        if not report['precision']['passed']:
            failures.append(report['precision']['failure'])
    print(json.dumps(report, allow_nan=False), flush=True)
    save(report)
    if failures:
        raise RuntimeError('; '.join(failures))


def main():
    import rclpy
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--planner', choices=['navfn','smac','smac2d','lattice'], default='navfn')
    parser.add_argument('--controller', choices=['dwb','mppi','rpp','graceful','nmpc'], default='dwb')
    parser.add_argument('--tuning', type=json.loads, default={}, help='JSON navigation overrides for this run only')
    parser.add_argument('--scene', choices=(*FIELDS,'project'), default='straight')
    parser.add_argument('--hold', type=float, default=.25, help='Post-action zero velocity duration, seconds')
    parser.add_argument('--output', type=Path, help='New JSON path for plan and sampled trajectory')
    parser.add_argument('--model', choices=[*MODELS,'carter'], default='differential')
    parser.add_argument('--behavior-tree', action='store_true', help='Compare the production replanning tree on a single non-holonomic chassis')
    parser.add_argument('--precision', action='store_true')
    parser.add_argument('--low-rtf', action='store_true')
    parser.add_argument('--motion', type=json.loads, default={})
    parser.add_argument('--project-file',type=Path)
    args = parser.parse_args()
    file = vars(args).pop('project_file')
    project = json.loads(file.read_text()) if file else None
    if bool(project) != (args.scene == 'project'):
        parser.error('Project field and scene must match')
    name = vars(args).pop('model')
    model = trial_model(name, vars(args).pop('motion'))
    if project:
        from vehicle_core.model import load_model
        model = load_model(project['vehicle'])
    behavior_tree = vars(args).pop('behavior_tree')
    if args.controller == 'graceful' and not project:
        parser.error('Graceful requires a point-to-point project')
    if project:
        for member in project.get('members', [project]):
            settings = member['settings']
            graceful = settings['navigation']['controller'] == 'graceful'
            if graceful != (settings.get('planar_profile') == 'graceful-v1') or (graceful and (
                    behavior_tree or args.precision or member.get('station') or member.get('entry') or args.hold < .5)):
                parser.error('Graceful requires a point-to-point project profile and 0.5 s hold')
    if behavior_tree and (model.holonomic or (project and 'members' in project)):
        parser.error('Tree comparison requires one non-holonomic chassis')
    precision = vars(args).pop('precision')
    slow = vars(args).pop('low_rtf')
    scene, hold, output = (vars(args).pop(k) for k in ('scene','hold','output'))
    if not .1 <= hold <= 2 or (output and output.exists()):
        parser.error('Require 0.1–2 s hold and a new output path')
    tuning = vars(args).pop('tuning')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    rclpy.init(args=[])
    try:
        with tempfile.TemporaryDirectory() as root:
            ns = 'planar_'+uuid.uuid4().hex[:10]
            if project and 'members' in project:
                from tools.planar_fleet import run_fleet
                run_fleet(project, Path(root), ns, hold, output, participant)
                return
            case = SimpleNamespace(behavior_tree=behavior_tree, project=project, scene=scene, hold=hold, output=output, model=model, precision=precision, settings={'low_rtf':slow, 'navigation':vars(args), 'nav_tuning':tuning},
                                   frame=lambda name: ns+'/'+name)
            if project:
                case.settings.update(project['settings'])
                configure_travel(case)
            else:
                case.settings['clearance_m'] = {'static': STANDARD_CLEARANCE_M}
            params = nav_parameters(case)
            (Path(root)/'nav2.yaml').write_text(parameter_yaml(params))
            path = Path(root)/'params.yaml'
            path.write_text(parameter_yaml({ns:params}))
            if not check(path, '/'+ns, case, exercise=exercise):
                raise RuntimeError('Configuration audit failed')
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
