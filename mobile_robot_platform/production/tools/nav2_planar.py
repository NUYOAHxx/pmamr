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
from tools.planar_field import (HEARTBEAT_S, PROJECT_HOLD_S, STANDARD_CLEARANCE_M, FIELDS,
                                navigation_outcome, precision_trial, trial_model, MOTION_FIELDS)
from vehicle_core.drive import Actuation, motion_step
from tools.planar_guard import NavigationGuard
from tools import planar_handoff as handoff
from tools.planar_stop_settling import station_brake_enabled, station_demand
from vehicle_core.model import Pose, Twist as Demand
from vehicle_core.model import MODELS
from vehicle_core.nav_config import (arrival_limits, check_navigation_identity, effective_travel_policy,
                                     nav_parameters, parameter_yaml)
from tools.planar_matrix import (acceptance_failure, hybrid_heading, runtime_evidence, settled_failures,
                                 straight_plan_metrics, verify_graceful_arrival)


class ActionFailure(RuntimeError):
    def __init__(self, name, code, status, detail):
        super().__init__(f'{name}: {code} status={status} {detail}')
        self.name, self.code, self.status = name, code, status


PROJECT_ACTION_LIMIT_S = 230.  # 260 s worker limit less shutdown and trace headroom.


def tracking_budget(settings):
    """Allow a late progress reset on a long Graceful project leg."""
    if settings['navigation']['controller'] == 'graceful':
        return min(PROJECT_ACTION_LIMIT_S, 110. + settings['nav_tuning'].get('progress_timeout_s', 0.))
    return 110.


def action_timeout(case, name, elapsed):
    settings = case.settings
    slow = settings['nav_tuning'].get('rpp_center_budget') or settings['navigation']['controller'] == 'graceful'
    if not case.project or settings['navigation']['controller'] != 'graceful':
        return 110. if case.project or slow else 45.
    # Count startup, planning and fleet waits against the same project budget.
    remaining = PROJECT_ACTION_LIMIT_S - elapsed
    if remaining <= 0:
        raise TimeoutError('Project tracking budget exhausted')
    return min(tracking_budget(settings) if name == 'follow_path' else 110., remaining)


def wait_for_follow(handle, result, timeout, begin, probe, note, *, clock=time.monotonic, race=None):
    """Cancel only our executing goal. Neither an ACK nor status alone is a verdict."""
    started = clock()
    deadline = started + timeout
    cancel = None
    while True:
        now = clock()
        if now >= deadline:
            raise TimeoutError('follow_path: timeout waiting for action or confirmed cancellation')
        if result.done():
            reply = result.result()
            if cancel is None:
                return reply
            note.update(status=reply.status, error_code=reply.result.error_code)
            if reply.status == 4 and not reply.result.error_code:
                # Natural success won the race. Only the original checker may accept it.
                if race is not None:
                    race.update(request_s=note['request_s'], result_s=now-begin,
                                goal_id=note['goal_id'], status=reply.status, error_code=reply.result.error_code)
                note.clear()
                return reply
            if reply.status != 5 or reply.result.error_code:
                return reply  # run() propagates the original Nav2 failure.
            if cancel.done():
                ack = cancel.result()
                if ack.return_code or not any(g.goal_id == handle.goal_id for g in ack.goals_canceling):
                    raise RuntimeError('FollowPath cancellation was not acknowledged for this goal')
                note.update(cancel_confirmed=True, canceled_goal_id=bytes(handle.goal_id.uuid).hex())
                return reply
        elif cancel is None and handle.status == 2:  # GoalStatus.STATUS_EXECUTING
            info = probe(started)
            if info:
                now = clock()
                if now >= deadline:
                    raise TimeoutError('follow_path: timeout before cancellation')
                if not result.done() and handle.status == 2 and now-begin-info['sample_s'] <= HEARTBEAT_S:
                    note.update(info, version=1, request_s=now-begin, tracking_s=started-begin,
                                deadline_s=deadline-begin, goal_id=bytes(handle.goal_id.uuid).hex(),
                                cancel_confirmed=False, passed=False)
                    cancel = handle.cancel_goal_async()
                    deadline = min(deadline, now+2.)
        # A rejection can precede an already completed success or abort.
        # Wait for that result within the original (and cancellation) deadlines.
        yield


def stopped_span(frames):
    """Elapsed common-world time at the last stationary pose, including both endpoints."""
    if not frames:
        return 0.
    last = frames[-1]
    first = last[0]
    for row in reversed(frames):
        if (row[1:4] != last[1:4] or any(row[i] for i in (4, 5, 13))
                or not 0 <= first-row[0] <= HEARTBEAT_S):
            break
        first = row[0]
    return last[0]-first


def planner_points(path):
    """Freeze the selected planner output before any FollowPath-only edits."""
    points = []
    for item in path.poses:
        p, q = item.pose.position, item.pose.orientation
        point = [p.x, p.y, q.z, q.w]
        if (not all(map(math.isfinite, point)) or abs(math.hypot(q.z, q.w)-1.) > 1e-5
                or q.x or q.y):
            raise ValueError('Invalid planar path pose')
        points.append(point)
    return points


def incoming_points(packet, model, start, steers):
    """Bind the route to this visit independently of the plan's own next field."""
    from tools.planar_project import check_departure_plan
    incoming = packet['incoming_plan']
    visit = incoming.get('next')
    index = visit.get('index') if isinstance(visit, dict) else None
    if (not packet.get('continuous') or type(index) is not int
            or not 0 < index < min(len(packet['stops']), len(packet['entries']))
            or packet['stops'][index][1] != packet['target']
            or packet['entries'][index] != packet.get('entry')):
        raise ValueError('预规划与下一站不符')
    entry = packet.get('entry')
    following = dict(index=index, label=packet['stops'][index][0],
                     center=entry['gate'] if entry else packet['target'])
    from tools.planar_corridor import applies
    if applies(packet, index) and 'corridor' not in incoming:
        raise ValueError('预规划缺少车身扫掠检查，禁止跟踪下一段')
    check_departure_plan(incoming, dict(packet, next_stop=following), model,
                         dict(passed=True, final_base=[start.x, start.y, start.yaw], final_steers=steers))
    return incoming['path']


def sample_final_segment(poses, radius):
    """Preserve the exact endpoint and polyline; no motion or goal substitution.

    Jazzy Graceful switches to rotation on *integrated remaining path length*.
    When pruning leaves only the final point that length is zero. Keep a point
    just over one checker radius upstream so pruning occurs inside the radius.
    """
    from copy import deepcopy
    # Lattice may end with an in-place turn or two nearly coincident poses.
    # Walk back along the actual segments, preserving their vertices and turns.
    gap = radius * 1.2
    for i in range(len(poses) - 1, 0, -1):
        p, q = poses[i-1].pose.position, poses[i].pose.position
        distance = math.hypot(p.x-q.x, p.y-q.y)
        if math.isclose(distance, gap, abs_tol=1e-12):
            return False
        if distance < gap:
            gap -= distance
            continue
        sample = deepcopy(poses[i])
        sample.pose.position.x = q.x + (p.x-q.x)*gap/distance
        sample.pose.position.y = q.y + (p.y-q.y)*gap/distance
        poses.insert(i, sample)
        return True
    return False


def configure_travel(case):
    case.settings['travel_policy'] = effective_travel_policy(case.model, case.settings)


TELEMETRY_HZ = 60

def feedback_period(case):
    # 60 Hz simulation and telemetry keeps odometry, live pose and UI frames aligned.
    return 1.0 / TELEMETRY_HZ


def thread_clock():
    """Linux scheduler counters are optional for offline/other-platform tests."""
    try:
        with open('/proc/thread-self/schedstat') as stream:
            run, wait, _ = map(int, stream.read().split())
        return run/1e6, wait/1e6
    except (OSError, ValueError):
        return time.thread_time()*1000., None


def live_maneuver(model, submit, running, *, clock=time.monotonic, sleep=time.sleep):
    """Play the independent GT controller at its fixed integration rate.

    No extra motion or ROS callbacks. Offline trials omit this observer entirely.
    """
    from vehicle_core.course import DT
    from vehicle_core.model import wrap
    from tools.planar_field import ManeuverHeartbeat
    start = previous = clock()
    tick = 0

    def display(stage, phase, pose, twist, target):
        nonlocal previous, tick
        tick += 1
        remaining = start + tick * DT - clock()
        if remaining > 0:
            sleep(remaining)
        if not running():
            raise InterruptedError('Planar maneuver cancelled')
        now = clock()
        if now - previous > HEARTBEAT_S:
            raise ManeuverHeartbeat(f'Simulator missed heartbeat: {(now-previous)*1000:.1f} ms > '
                               f'{HEARTBEAT_S*1000:g} ms, {stage} step={tick}')
        previous = now
        center = model.center(pose)
        distance = math.hypot(center.x-target.x, center.y-target.y)
        submit(dict(stage=stage, phase=phase, maneuver_s=tick*DT,
                    x=pose.x, y=pose.y, yaw=pose.yaw, vx=twist.v, vy=twist.vy,
                    angular=twist.w, speed=twist.speed, distance=distance,
                    center_error_m=distance, yaw_error_rad=wrap(center.yaw-target.yaw),
                    monitor=None, terminal_seen=False, gate=False))
    return display


def exercise(node, case, call):
    from rclpy.executors import SingleThreadedExecutor
    robot = participant(node, case, call)
    advance, publish, activate = next(robot)
    def step():
        advance(time.monotonic())
        publish(node.get_clock().now().to_msg(), [])
    node.create_timer(feedback_period(case), step)
    activate()
    # Keep the wait set attached throughout tracking. rclpy.spin_once(node)
    # otherwise adds and removes the same node for every message and timer.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        for _ in robot:
            try:
                executor.spin_once(timeout_sec=.02)
            except (ValueError, RuntimeError, TimeoutError) as exc:
                robot.throw(exc)
    finally:
        executor.remove_node(node)
        executor.shutdown()


def participant(node, case, call):
    """Same ROS I/O and action state machine in single-vehicle and fleet worlds."""
    if case.project:
        from tools.planar_project import ProjectField
        field = ProjectField(case.project, case.model)
    else:
        from dataclasses import replace
        field = replace(FIELDS[case.scene], margin=case.settings['clearance_m']['static'])
    from tools.planar_project import ScanChannel
    from tools.drive_response import DriveRise
    rise = DriveRise((case.project or {}).get('drive_rise_ms', 0),
                     max(math.hypot(*p) for p in case.model.footprint))
    channel = ScanChannel(case.project.get('disturbance') if case.project else None)
    gx, gy, heading = field.goal
    target_base = Pose(*field.goal)
    target_center = case.model.center(target_base)

    def center_distance(x, y, yaw):
        center = case.model.center(Pose(x, y, yaw))
        return math.hypot(center.x-target_center.x, center.y-target_center.y)
    phase = 'initializing'
    planning_exit = False
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped, Twist
    from lifecycle_msgs.msg import Transition
    from lifecycle_msgs.srv import ChangeState
    from nav_msgs.msg import OccupancyGrid, Odometry
    from nav2_msgs.action import ComputePathToPose, ComputePathThroughPoses, FollowPath, NavigateToPose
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
    if case.project and 'start_steers' in case.project:
        from dataclasses import replace
        steers = tuple(case.project['start_steers'])
        if len(steers) != len(state.steers) or not all(math.isfinite(v) for v in steers):
            raise ValueError('invalid steering handoff')
        if case.model.steering and any(not w.steer_min <= v <= w.steer_max
                                       for w, v in zip(case.model.wheels, steers, strict=True)):
            raise ValueError('steering handoff outside limits')
        state = replace(state, steers=steers)
    start_steers = list(state.steers)
    from functools import partial
    preview_path = None
    preview_points = []
    plan_revision = 0
    # Fleet live views use only poses. Keep full paths and scan evidence in traces.
    # Unattended runs still record the path, motion, scans and safety checks.
    stream_live = bool(case.output) and not getattr(case, 'trace_only', False)
    stream_plan = getattr(case, 'reservation', None) is None
    # In this simulator map -> odom is identity (see publish). Keep the
    # published rolling origin, including its grid-cell quantization.
    if case.project and stream_live and stream_plan:
        from nav_msgs.msg import OccupancyGrid
        import struct
        def capture(msg, scope):
            info, origin = msg.info, msg.info.origin
            if msg.header.frame_id != ('map' if scope == 'global' else frame):
                return
            if not msg.data or len(msg.data) != info.width * info.height:
                return
            q = origin.orientation
            meta = struct.pack('!IIdddd', info.width, info.height, info.resolution,
                               origin.position.x, origin.position.y, 2*math.atan2(q.z, q.w))
            case.display.submit(scope, (meta, msg.data))
        for scope in ('global', 'local'):
            node.create_subscription(OccupancyGrid, scope + '_costmap/costmap',
                                     partial(capture, scope=scope), 1)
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
    if case.settings['nav_tuning'].get('terminal_range_m') or case.settings['navigation']['controller'] == 'nmpc':
        node.create_subscription(PoseStamped, 'terminal_tracking_pose', track_terminal, 10)
    steering = []
    def track_steer(msg):
        if len(msg.data) == 7 and all(map(math.isfinite, msg.data)) and msg.data[6] in (0, 1, 2):
            steering.append((time.monotonic(), *msg.data))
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

    for topic in counts:
        node.create_subscription(TwistStamped, topic, partial(receive, topic=topic), 10)

    selector = None
    def deliver_scan(msg):
        scan.publish(msg)
        if selector is not None:
            selector.update(time.monotonic_ns(), Pose(x,y,yaw), state.twist.speed, case.model,
                            msg.ranges, direction=math.atan2(state.twist.vy, state.twist.v))

    last_scan = -math.inf
    longest = {}
    previous_cpu = None
    costs = {}
    guard = NavigationGuard(field) if case.project else None
    fine_frames = []
    near = {}
    cancel_race = {}
    fine_step = None
    fine_active = False
    station_checker = None
    brake_counts = dict(follow_path=0, settling=0)

    def advance(now):
        nonlocal previous, previous_cpu
        if planning_exit:
            previous = now
            return
        dt = now - previous
        previous = now
        cpu = thread_clock()
        if dt * 1000 > longest.get('gap_ms', 0.) and previous_cpu is not None:
            # Run queue wait excludes blocking I/O. The unaccounted time may
            # include DDS, disk, VM suspension or timer sleep. Do not label it CPU load.
            wait = None if cpu[1] is None or previous_cpu[1] is None else max(0., cpu[1]-previous_cpu[1])
            # Align stalls across isolated workers without comparing unrelated step numbers.
            longest.update(step=len(trace), phase=phase, gap_ms=dt*1000.,
                           end_monotonic_s=now, end_unix_ns=time.time_ns(),
                           thread_cpu_ms=max(0., cpu[0]-previous_cpu[0]), runnable_wait_ms=wait,
                           stages_ms={**costs, 'between_steps': max(0., dt*1000.-sum(costs.values()))})
        costs.clear()
        previous_cpu = cpu
        if dt > HEARTBEAT_S:
            raise RuntimeError(f'Simulator missed heartbeat: {dt*1000:.1f} ms > {HEARTBEAT_S*1000:g} ms, step={len(trace)}')
        before = Pose(x,y,yaw)
        if fine_active:
            from tools.planar_fleet import Proposal
            from vehicle_core.course import DT
            after, candidate, bound, _ = fine_step
            if not guard.safe(before, state, DT, (after, candidate, bound)):
                raise RuntimeError('精停制动扫掠无法保证静态净距，已中止本步')
            return Proposal(before, after, bound, candidate.twist, partial(commit, now, DT, after, candidate))
        vel = command if now-last < .2 else Twist()
        demand = Demand(vel.linear.x, vel.angular.z, vel.linear.y)
        if selector is not None:
            demand = selector.bound(demand)
        if getattr(case, "parked", False) and any(demand.vector):
            raise RuntimeError("Motion requested while parked or awaiting corridor release")
        if not all(map(math.isfinite, demand.vector)) or (not case.model.holonomic and abs(demand.vy) > 1e-6):
            raise ValueError('Invalid body command')
        if station_checker is not None:
            limited = station_demand(phase, demand, state.twist, case.model,
                                     field.errors(x, y, yaw), station_checker)
            if limited != demand:
                brake_counts[phase] += 1
                demand = limited
        # Brake through the actuator and both guards. Keep recording the real
        # ROS outputs; a synthetic zero cannot establish a stopped handoff.
        demand = rise.apply(Demand() if near else demand, dt)
        pose_after, candidate, envelope = (guard.step(before, state, demand, dt) if guard else
                                           motion_step(case.model, before, state, demand, dt))
        if getattr(case, 'reservation', None) is not None:
            # The shared world first validates every vehicle against every peer.
            from tools.planar_fleet import Proposal
            def brake():
                stopped = motion_step(case.model, before, state, Demand(), dt)
                if not guard.safe(before, state, dt, stopped):
                    raise RuntimeError('联合制动无法保证静态净距')
                after, next_state, bound = stopped
                return Proposal(before, after, bound, next_state.twist, partial(commit, now, dt, after, next_state))
            return Proposal(before, pose_after, envelope, candidate.twist,
                            partial(commit, now, dt, pose_after, candidate), brake if envelope else None)
        commit(now, dt, pose_after, candidate)

    def commit(now, dt, pose_after, candidate):
        nonlocal x, y, yaw, peak, lateral, travel, state, fine_step
        state = candidate
        x, y, yaw = pose_after.x, pose_after.y, pose_after.yaw
        v, w, vy = state.twist.v, state.twist.w, state.twist.vy
        if fine_active:
            fine_frames.append([now-begin, x, y, yaw, v, w, *([None]*7), vy, None, None, center_distance(x,y,yaw), None])
            fine_step = None
            return
        peak = max(peak, abs(v))
        travel += state.twist.speed*dt
        lateral = max(lateral, abs(y))
        trace.append((now, x, y, yaw, v, w, *stages.get('cmd_vel_nav',(None,None)),
                      *stages.get('cmd_vel_smoothed',(None,None)),
                      *(now-received[k] if k in received else None for k in counts), vy,
                      *stages.get('cmd_vel', (None, None)), command.linear.y))
        costs['motion'] = (time.monotonic()-now)*1000.

    def send_frame(frame):
        live = dict(scene=case.scene, model=case.model.name, controller=case.settings['navigation']['controller'],
                    footprint=case.model.footprint, boxes=field.boxes, goal=field.goal, **frame)
        if stream_plan:
            live['plan_revision'] = plan_revision
            case.display.submit('live', (live, preview_points))
        else:
            case.live_pose = dict(live, plan=[])

    def publish(stamp, peers):
        nonlocal last_scan, hits, preview_path, preview_points, plan_revision
        tick = time.monotonic()
        now = previous
        v, w, vy = state.twist.v, state.twist.w, state.twist.vy
        if stream_live and not planning_exit:
            if stream_plan and path is not preview_path:
                preview_path = path
                preview_points = [[p.pose.position.x,p.pose.position.y] for p in path.poses] if path else []
                plan_revision += 1
            # The worker forwards each revision once. Never encode the entire path at 60 Hz.
            distance = center_distance(x, y, yaw)
            send_frame(dict(stage='precision' if fine_active else 'navigation', phase=phase, terminal_seen=tracking_since is not None,
                            gate=bool(getattr(field, 'entry', None)), vx=v, vy=vy, angular=w,
                            center_error_m=distance, yaw_error_rad=field.errors(x,y,yaw)[1],
                            x=x, y=y, speed=state.twist.speed, yaw=yaw, distance=distance,
                            monitor=events[-1][1:] if events else None))
        costs['live'] = (time.monotonic()-tick)*1000.
        tick = time.monotonic()
        if not planning_exit and field.collision(case.model.footprint, x, y, yaw):
            if case.project and field.direction and field.direction.failure:
                raise RuntimeError(field.direction.failure)
            if not case.project and not FIELDS[case.scene].collision(case.model.footprint, x, y, yaw):
                raise RuntimeError(f'Static clearance must exceed {field.margin} m at {x}, {y}, {yaw}')
            if case.project and field.clearance_failure:
                raise RuntimeError(f'Static clearance must exceed {field.margin} m at {x}, {y}, {yaw}')
            raise RuntimeError(f'Footprint contact at {x}, {y}, {yaw}')
        costs['footprint'] = (time.monotonic()-tick)*1000.
        tick = time.monotonic()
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
        costs['odometry'] = (time.monotonic()-tick)*1000.
        tick = time.monotonic()
        # Project lidar is 10 Hz; integrating motion and publishing odometry remain 60 Hz.
        channel.drain(now, deliver_scan)
        if now-last_scan < (.099 if case.project else .019):
            costs['scan'] = (time.monotonic()-tick)*1000.
            return
        last_scan = now
        ranges = field.ranges(x, y, yaw)
        if peers:
            from vehicle_core.traffic import planning_ranges
            gaps = case.settings['clearance_m']
            extra = max(0., gaps['vehicle'] - gaps['static'])
            peers = [(pose, w+extra, h+extra) for pose,w,h in peers]
            merged = planning_ranges(ranges, Pose(x,y,yaw), peers)
            case.peer_beams += sum(a < b for a,b in zip(merged, ranges, strict=True))
            ranges = merged
        hits += sum(map(math.isfinite, ranges))
        rays = LaserScan(angle_min=-math.pi, angle_max=math.pi-math.pi/180, angle_increment=math.pi/180,
                         range_min=.03, range_max=12., ranges=ranges)
        rays.header.frame_id, rays.header.stamp = base, stamp
        channel.push(now, rays, deliver_scan)
        costs['scan'] = (time.monotonic()-tick)*1000.

    path = None
    use_tree = getattr(case, 'behavior_tree', False)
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

    # Subscription setup precedes the simulation timer. Start measuring
    # heartbeat intervals only once the participant is ready to advance.
    previous_cpu = thread_clock()
    previous = time.monotonic()
    yield advance, publish, activate

    def run(action, name, goal, probe=None):
        nonlocal phase
        phase = name
        client = ActionClient(node, action, name)
        def wait(test, seconds):
            deadline = time.monotonic()+seconds
            while not test():
                if time.monotonic() > deadline:
                    raise TimeoutError(f'{name}: timeout after {seconds:g} s waiting for {test.__name__} {counts}, x={x}')
                yield
        try:
            yield from wait(client.server_is_ready, 4)
            timeout = action_timeout(case, name, time.monotonic()-worker_start)
            sent = client.send_goal_async(goal)
            yield from wait(sent.done, 4)
            if not sent.result().accepted:
                raise RuntimeError(name+' rejected')
            handle = sent.result()
            result = handle.get_result_async()
            if probe:
                reply = yield from wait_for_follow(handle, result, timeout, begin, probe, near, race=cancel_race)
                if near.get('cancel_confirmed') and reply.status == GoalStatus.STATUS_CANCELED:
                    return reply.result
            else:
                yield from wait(result.done, timeout)
                reply = result.result()
            if reply.status != GoalStatus.STATUS_SUCCEEDED or reply.result.error_code:
                detail = reply.result.error_msg or ('no Nav2 error detail' if not reply.result.error_code else '')
                raise ActionFailure(name, reply.result.error_code, reply.status, f'{detail} {counts} x={x}')
            return reply.result
        finally:
            client.destroy()

    target = PoseStamped()
    target.header.frame_id = 'map'
    target.pose.position.x, target.pose.position.y = gx, gy
    target.pose.orientation.z, target.pose.orientation.w = math.sin(heading/2), math.cos(heading/2)
    begin = getattr(case, 'begin', time.monotonic())
    worker_start = getattr(case, 'worker_start', begin)
    path = None
    reservation = getattr(case, 'reservation', None)
    peer_budget = max((tracking_budget(m['settings']) for m in (case.project or {}).get('members', [])),
                      default=110.)
    raw_path = correction = None
    traffic = []
    detour = dict(requested=bool((case.project or {}).get('direction_detour')), attempts=[],
                  rerouted=False, tracking_requested=False)
    original_plan = []
    turn = (case.project or {}).get('controller_turn')
    turn_evidence = None
    approach = None
    if turn is not None and (case.precision or use_tree or reservation or field.entry or field.station
            or case.model.name != 'differential' or turn.get('strategy') not in ('corridor-v1', 'turn-v1')
            or case.settings['navigation'].get('planner') != 'smac'
            or case.settings['navigation'].get('controller') != 'graceful'
            or case.settings['nav_tuning'].get('graceful_final_rotation') != 1
            or case.project.get('link_grid_goal') or case.project.get('straighten_pivot')):
        raise ValueError('进场后的原地转向仅适用于关闭精停的差速 Smac Hybrid + Graceful 单点预演')
    rule = (case.project or {}).get('straighten_pivot')
    if rule is not None and (rule != 'sharp-v1' or not field.entry or field.entry.get('strategy') != 'point_axis'):
        raise ValueError('接管前路径规则不适用，请重新生成预演')
    pivot = rule == 'sharp-v1'
    link = {} if pivot or (case.project or {}).get('link_grid_goal') else None
    sampled = False
    incoming = (case.project or {}).get('incoming_plan')

    def stamped(values):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x, pose.pose.position.y = map(float, values[:2])
        if len(values) == 3:
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(values[2]/2), math.cos(values[2]/2)
        else:
            pose.pose.orientation.z, pose.pose.orientation.w = values[2:]
        return pose

    corridor = {}
    def plan_departure(fine):
        nonlocal planning_exit, x, y, yaw, state, selector, plan_revision, preview_points
        from copy import copy, deepcopy
        from tools.planar_field import departure_trial
        from tools.planar_project import check_departure_plan
        if use_tree or not case.project.get('next_stop'):
            raise ValueError('连续退站需要下一站和独立规划器')
        planning_exit = True
        selector = None
        x, y, yaw = fine['final_base']
        state = Actuation.stopped(case.model)
        if stream_live:
            send_frame(dict(stage='precision', phase='planning_exit', x=x, y=y, yaw=yaw,
                            vx=0., vy=0., angular=0., speed=0., distance=fine['center_error_m'],
                            center_error_m=fine['center_error_m'], yaw_error_rad=fine['yaw_error_rad']))
        probe = copy(field)
        probe.direction = deepcopy(field.direction)
        predicted = departure_trial(probe, case.model, fine, case.hold)
        if not predicted['passed']:
            raise ValueError('退站试算失败 · ' + (probe.direction.failure if probe.direction and probe.direction.failure
                                         else predicted['failure']))
        following = case.project['next_stop']
        goal = case.model.base(Pose(*following['center']))
        plan = dict(key=case.project['key'], next=following, start=predicted['final_base'],
                    steers=predicted['final_steers'], goal=[goal.x, goal.y, goal.yaw],
                    planner=case.settings['navigation']['planner'])
        request = ComputePathToPose.Goal(start=stamped(plan['start']), use_start=True,
                                         goal=stamped(plan['goal']), planner_id='GridBased')
        route = (yield from run(ComputePathToPose, 'compute_path_to_pose', request)).path
        if len(route.poses) < 2 or route.header.frame_id != 'map':
            raise ValueError('下一段路径坐标系不符')
        if detour['requested'] and field.direction:
            plan['detour'] = dict(requested=True, attempts=[], rerouted=False)
            plan['original_plan'] = []
            route = yield from legal_path(route, request.goal, plan['detour'], plan['original_plan'], plan['start'])
        plan['path'] = planner_points(route)
        from tools.planar_corridor import applies, assess, barrier, restricted
        next_index = following.get('index')
        if applies(case.project, next_index):
            from tools.planar_project import ProjectField
            # The temporary mask is confined to this planning request. It
            # never carries forward to the next departure's search.
            original_field = ProjectField(case.project, case.model)
            points = [p[:2] for p in plan['path']]
            conflict = assess(original_field, points, plan['start'], plan['goal'])
            corridor.update(version=1, rerouted=False)
            plan['corridor'] = corridor
            if conflict is not None:
                block = barrier(original_field, points, conflict, plan['start'], plan['goal'])
                corridor.update(original=points, barrier=block)
                if not block:
                    raise ValueError('路径扫掠受限且无安全的临时禁行区')
                alternate = restricted(original_field, block['avoid'])
                if not alternate.pose_free(Pose(*plan['start'])) or not alternate.pose_free(goal):
                    raise ValueError('临时禁行区影响出口或目标')
                world.data = alternate.grid()
                world.header.stamp = node.get_clock().now().to_msg()
                grid.publish(world)
                hz = nav_parameters(case)['global_costmap']['global_costmap']['ros__parameters']['update_frequency']
                ready = time.monotonic() + 2/hz
                while time.monotonic() < ready:
                    yield
                try:
                    candidate = (yield from run(ComputePathToPose, 'compute_path_to_pose', request)).path
                except ActionFailure as exc:
                    from tools.planar_corridor import launch_turn
                    if (exc.name != 'compute_path_to_pose' or exc.status != GoalStatus.STATUS_ABORTED
                            or exc.code != ComputePathToPose.Result.NO_VALID_PATH):
                        raise
                    angle = launch_turn(alternate, case.project, plan['start'], plan['goal'])
                    if angle is None:
                        raise
                    align = dict(origin=plan['start'], turn=angle, code=exc.code, status=exc.status)
                    corridor['alignment'] = align
                    predicted = departure_trial(probe, case.model, fine, case.hold, alignment=align)
                    if not predicted['passed']:
                        raise ValueError('绕行起步转向试算失败 · ' + predicted['failure'])
                    plan.update(start=predicted['final_base'], steers=predicted['final_steers'])
                    request.start = stamped(plan['start'])
                    candidate = (yield from run(ComputePathToPose, 'compute_path_to_pose', request)).path
                if candidate.header.frame_id != 'map' or len(candidate.poses) < 2:
                    raise ValueError('临时绕行未返回有效地图路径')
                plan['path'] = planner_points(candidate)
                corridor['candidate'] = [p[:2] for p in plan['path']]
                if assess(alternate, corridor['candidate'], plan['start'], plan['goal']) is not None:
                    raise ValueError('临时绕行后车身扫掠仍受限')
                corridor['rerouted'] = True
            from tools.planar_corridor import align_to_route, center_bends
            centered = None
            if case.project.get('center_bends') == 'trial-v1':
                centered = center_bends(alternate if conflict is not None else original_field,
                                        case.project, plan['path'], plan['start'], plan['goal'])
            if centered:
                corridor['before_centering'] = plan['path']
                plan['path'] = centered
            align = align_to_route(alternate if conflict is not None else original_field,
                                   case.project, plan['start'], plan['path'])
            if align:
                trial = departure_trial(probe, case.model, fine, case.hold, alignment=align)
                # A steering realignment must leave the axle at the identical exit.
                if (trial['passed'] and trial['final_base'][:2] == plan['start'][:2]
                        and abs(math.remainder(trial['final_base'][2]-plan['start'][2]-align['turn'],
                                               math.tau)) <= .0006):
                    predicted = trial
                    plan.update(start=trial['final_base'], steers=trial['final_steers'])
                    corridor['alignment'] = align
        check_departure_plan(plan, case.project, case.model, predicted)
        preview_points = [sample[:2] for sample in predicted['samples']] + [point[:2] for point in plan['path']]
        plan_revision += 1
        return plan

    def record_navigation(report):
        if cancel_race:
            report['cancel_race'] = dict(cancel_race)
        if near:
            report.update(near_handoff=near, nav2_action_succeeded=False, navigation_passed=False)
        if case.settings.get('planar_profile'):
            report.update(planar_profile=case.settings['planar_profile'], final_segment_sampled=sampled,
                          planner_endpoint_m=[path.poses[-1].pose.position.x, path.poses[-1].pose.position.y]
                          if path and path.poses else None)
        if rise.ms:
            report['drive_response'] = rise.evidence()
        report['live_streamed'] = stream_live
        if incoming and raw_path:
            report['used_preplan'] = True
        report['execution'] = 'navigate_to_pose' if use_tree else 'planner_controller'
        if use_tree:
            report['tree_sha256'] = case.tree_sha256
        report['travel_policy'] = case.settings.get('travel_policy')
        report['speed_limited_steps'] = selector.limited_commands if selector else 0
        report['longest_step'] = dict(longest)
        report['navigation_readback'] = case.navigation_readback
        report['navigation_identity'] = getattr(case, 'navigation_identity', None)
        report['peak_lateral_mps'] = max((abs(s[13]) for s in trace), default=0.)
        if reservation is not None:
            report.update(reservation=reservation, traffic=traffic, routes=case.routes.records[case.robot],
                          peer_brakes=case.peer_brakes, fleet_precision_samples=fine_frames)
        report['feedback_period_s'] = getattr(case, 'world_period', feedback_period(case))
        report['checker'] = nav_parameters(case)['controller_server']['ros__parameters']['goal_checker']
        report['motion'] = {key: getattr(case.model, key) for key in MOTION_FIELDS}
        report['low_rtf'] = case.settings['low_rtf']
        report['static_clearance_m'] = field.margin
        if guard:
            report['navigation_guard'] = guard.stats
        if approach:
            report['approach_path'] = approach
        if case.project:
            report['arrival_contract'] = 'independent-v1'
            if case.project.get('depart'):
                report['departure_sweep_version'] = 1
            report['station'] = field.station
            report['clearance_failure'] = field.clearance_failure
            if case.project.get('arrival_profile'):
                report['arrival_profile'] = case.project['arrival_profile']
            report.update(start_steers=start_steers, disturbance=channel.profile, scan_stats=channel.stats, project_key=case.project['key'], entry=field.entry, destination=case.project['target'], start_base=[field.start.x,field.start.y,field.start.yaw])
        if turn_evidence is not None:
            report['controller_turn'] = turn_evidence
        if link is not None:
            report['pivot_chord' if pivot else 'grid_link'] = link
        if path and path.poses:
            q = path.poses[-1].pose.orientation
            report['planner_endpoint_yaw_rad'] = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
            point = path.poses[-1].pose.position
            if raw_path:
                report['control_endpoint'] = [point.x, point.y, report['planner_endpoint_yaw_rad']]
                report['planner_path'] = raw_path
                px, py, z, w = raw_path[-1]
                report['planner_endpoint_yaw_rad'] = math.atan2(2*w*z, 1-2*z*z)
                report['planner_endpoint_m'] = [px, py]
                if correction:
                    report['heading_correction'] = correction
            else:
                px, py = point.x, point.y
            report['planner_endpoint_center_error_m'] = center_distance(
                px, py, report['planner_endpoint_yaw_rad'])
        report.update(plan=[[p.pose.position.x,p.pose.position.y] for p in (path.poses if path else [])],
                      boxes=field.boxes, columns=['seconds','x','y','yaw','v','w','nav_v','nav_w','smooth_v','smooth_w',
                      'nav_age_s','smooth_age_s','output_age_s','vy','output_v','output_w','center_error_m','output_vy'], model=case.model.name, footprint=case.model.footprint,
                      monitor_events=[dict(seconds=t-begin, action=a, polygon=p) for t,a,p in events],
                      steering_columns=['seconds','estimated_steer_1','estimated_steer_2','target_steer_1','target_steer_2','wheel_speed_1','wheel_speed_2','mode'],
                      steering=[[t-begin,*rest] for t,*rest in steering if t>=begin],
                      samples=[[t-begin,*rest[:-1],center_distance(*rest[:3]),rest[-1]] for t,*rest in trace if t>=begin])
        report['straight_plan'] = straight_plan_metrics(report, case.model)

    def validate_arrival(report):
        if station_checker is not None:
            report['platform_mppi_brake_steps'] = brake_counts.copy()
        if 'samples' not in report:
            record_navigation(report)
        if case.project and field.direction:
            report['direction_audit'] = field.direction.evidence() | detour
            if original_plan:
                report['original_plan'] = original_plan
        if case.project:
            report['clearance_failure'] = field.clearance_failure
        report['peer_beams'] = getattr(case, 'peer_beams', 0)
        report.update(runtime_evidence(report, not report['failures']))
        if not report['failures'] and not report['plugins_matched']:
            report['failures'].append('Runtime planner/controller plugin readback missing or inconsistent')
            report['navigation_passed'] = False
        if not report['failures'] and (reason := acceptance_failure(report, report)):
            report['failures'].append(reason)
            if 'precision' not in report or report.get('steering_modes'):
                report['navigation_passed'] = False
        if case.project and case.settings.get('planar_profile') and not report['failures']:
            try:
                verify_graceful_arrival(report, case.project)
            except ValueError as exc:
                report['failures'].append(str(exc))
                report.update(navigation_passed=False, strict_navigation_passed=False,
                              strict_target_passed=False, native_target_passed=False)

    def save(report):
        validate_arrival(report)
        if reservation is not None:
            # Serializing a finished car must not block the other cars’ shared heartbeat.
            case.fleet_trace = report
        elif case.output:
            with case.output.open('x') as out:
                json.dump(report, out, allow_nan=False)

    def legal_path(original, destination, audit, rejected, start=None):
        # Replan through hints on either side of the first conflict. No collision
        # checks, goal poses or tolerances are replaced by the waypoint search.
        from vehicle_core.direction import bypasses, first_conflict
        rules = field.direction.rules

        def conflict(plan):
            points = ((p.pose.position.x, p.pose.position.y) for p in plan.poses)
            return first_conflict(rules, points)

        blocked = conflict(original)
        if not blocked:
            return original
        audit['original_violation'] = blocked
        dest = destination.pose.position
        origin = start[:2] if start is not None else (x, y)
        for via in bypasses(rules[blocked['zone']-1], origin, (dest.x, dest.y), case.model,
                            field.margin, field.map.resolution, field.pose_free):
            trial = dict(via=[[p.x, p.y, p.yaw] for p in via])
            audit['attempts'].append(trial)
            waypoints = []
            for p in via:
                waypoint = PoseStamped(header=destination.header)
                waypoint.pose.position.x, waypoint.pose.position.y = p.x, p.y
                waypoint.pose.orientation.z, waypoint.pose.orientation.w = math.sin(p.yaw/2), math.cos(p.yaw/2)
                waypoints.append(waypoint)
            request = ComputePathThroughPoses.Goal(goals=[*waypoints, destination], planner_id='GridBased')
            if start is not None:
                request.use_start = True
                request.start = stamped(start)
            try:
                reply = yield from run(ComputePathThroughPoses, 'compute_path_through_poses', request)
            except ActionFailure as exc:
                # Only an occupied waypoint or an infeasible path justifies
                # trying the opposite side. Propagate every other exception.
                result_type = ComputePathThroughPoses.Result
                if (exc.name != 'compute_path_through_poses' or exc.status != GoalStatus.STATUS_ABORTED
                        or exc.code not in (result_type.GOAL_OCCUPIED, result_type.NO_VALID_PATH)):
                    raise
                trial['error'] = str(exc)
                continue
            route = reply.path
            if len(route.poses) < 2 or route.header.frame_id != 'map':
                raise RuntimeError('Invalid detour path')
            if violation := conflict(route):
                trial['violation'] = violation
                continue
            trial['accepted'] = True
            rejected.extend([p.pose.position.x, p.pose.position.y] for p in original.poses)
            audit['rerouted'] = True
            return route
        # Preserve the original rejection evidence. The common verifier below
        # rejects this plan before any FollowPath action can be sent.
        return original

    def navigate(destination):
        nonlocal path, tracking_since, sampled, selector, phase, turn_evidence, approach
        nonlocal raw_path, correction, station_checker
        station_checker = None
        path = raw_path = correction = None
        if case.project:
            from vehicle_core.travel import TravelLimiter
            selector = TravelLimiter(scan_at_base=True)
        tracking_since = None
        sampled = False
        if use_tree:
            if case.project and field.direction:
                raise ValueError('单向区检查需要在跟踪前检查完整路径，不支持行为树内部重规划')
            goal = NavigateToPose.Goal(pose=destination, behavior_tree=str(case.tree_path))
            yield from run(NavigateToPose, 'navigate_to_pose', goal)
        else:
            planning_goal = destination
            if turn is not None:
                from copy import deepcopy
                planning_goal = deepcopy(destination)
                approach_yaw = turn['gate'][2]
                q = planning_goal.pose.orientation
                q.z, q.w = math.sin(approach_yaw/2), math.cos(approach_yaw/2)
            if incoming is not None:
                from nav_msgs.msg import Path as RosPath
                points = incoming_points(case.project, case.model, field.start, start_steers)
                path = RosPath(poses=[stamped(point) for point in points])
                detour.update(incoming.get('detour', {}))
                original_plan.extend(incoming.get('original_plan', []))
                path.header.frame_id = 'map'
                path.header.stamp = node.get_clock().now().to_msg()
            else:
                goal = ComputePathToPose.Goal(goal=planning_goal, planner_id='GridBased')
                path = (yield from run(ComputePathToPose, 'compute_path_to_pose', goal)).path
            if len(path.poses) < 2 or path.header.frame_id != 'map':
                raise RuntimeError('Invalid path')
            if not incoming and detour['requested'] and field.direction:
                path = yield from legal_path(path, planning_goal, detour, original_plan)
            if case.project:
                raw_path = planner_points(path)
            if turn is not None:
                from tools.planar_project import check_turn_endpoint
                end_pose = path.poses[-1].pose
                q = end_pose.orientation
                endpoint = [end_pose.position.x, end_pose.position.y, math.atan2(2*q.w*q.z, 1-2*q.z*q.z)]
                turn_evidence = dict(endpoint=endpoint, requested_yaw_rad=approach_yaw)
                check_turn_endpoint(endpoint, field.goal, approach_yaw)
                # Keep every XY coordinate. Give the original yaw to Graceful,
                # whose own collision-checked in-place rotation completes FollowPath.
                end_pose.orientation = destination.pose.orientation
                q = end_pose.orientation
                turn_evidence['control_yaw_rad'] = math.atan2(2*q.w*q.z, 1-2*q.z*q.z)
            if link is not None:
                from tools.planar_project import grid_link, pivot_chord
                last_pose = path.poses[-1].pose
                q = last_pose.orientation
                angle = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                link['endpoint'] = [last_pose.position.x, last_pose.position.y, angle]
                index = len(path.poses)-1
                # Bound removed path length too, including curves and switchbacks.
                remaining = 4 * field.map.resolution
                if pivot:
                    remaining = min(.1, remaining)
                while index > 1:
                    here = path.poses[index].pose.position
                    prev = path.poses[index-1].pose.position
                    step = math.hypot(prev.x-here.x, prev.y-here.y)
                    if step > remaining:
                        break
                    remaining -= step
                    index -= 1
                tail = [[p.pose.position.x, p.pose.position.y] for p in path.poses[index:]]
                link.update(index=index, original_tail=tail)
                anchor_pose = path.poses[index]
                if pivot:
                    length = pivot_chord(field, link['endpoint'], tail)
                    if length is not None:
                        link['length_m'] = length
                        del path.poses[index+1:-1]
                else:
                    link['length_m'] = grid_link(field, link['endpoint'], tail[0])
                    del path.poses[index+1:]
                    if link['length_m'] > 0:
                        path.poses.append(destination)
                    else:
                        path.poses[index] = destination
            if (case.project and not incoming and link is None and turn is None and not reservation
                    and case.settings['navigation']['planner'] in ('navfn', 'smac2d')
                    and case.settings['navigation']['controller'] == 'graceful'):
                from tools.planar_guard import approach_path
                points = [[p.pose.position.x,p.pose.position.y] for p in path.poses]
                q = path.poses[-1].pose.orientation
                yaw_end = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
                result = None
                if abs(math.remainder(yaw_end - field.goal[2], math.tau)) < 1e-8:
                    result = approach_path(field, points, case.settings['nav_tuning'].get('graceful_max_m', 1.))
                if result:
                    tail, approach = result
                    i = approach['index']
                    del path.poses[i+1:-1]
                    angle = approach['approach_rad']
                    for xy in tail[:-1]:
                        if xy == approach['join']:
                            angle = field.goal[2]
                        path.poses.insert(-1, stamped([*xy, angle]))
            if case.settings.get('planar_profile'):
                server = nav_parameters(case)['controller_server']['ros__parameters']
                sampled = sample_final_segment(path.poses, server['goal_checker']['xy_goal_tolerance'])
                if sampled and link is not None and path.poses[link['index']] is not anchor_pose:
                    # A very short last segment puts the extra sample before the anchor.
                    link['index'] += 1
            if raw_path and destination is target and reservation is None:
                from tools.planar_matrix import lattice_heading
                correction = (hybrid_heading(case.project, raw_path[-1], field.goal)
                              or lattice_heading(field, case.project, raw_path[-1]))
                if correction:
                    # The raw plan, including the incoming quaternion and the
                    # orientation of any interpolated sample, stays unchanged.
                    path.poses[-1].pose.orientation = destination.pose.orientation
            if case.project and field.direction:
                for p in path.poses:
                    if violation := field.direction.visit('plan', p.pose.position.x, p.pose.position.y):
                        raise RuntimeError(violation)
            if reservation is not None:
                phase = 'waiting'
                kind = 'goal' if destination is target else 'bay'
                requested = time.monotonic()
                case.routes.request(case.robot, kind, [[p.pose.position.x, p.pose.position.y] for p in path.poses],
                                    requested-begin)
                while not case.routes.grant(case.robot, case.released, time.monotonic()-begin):
                    if time.monotonic()-requested > max(180., peer_budget):
                        raise TimeoutError('实际路线冲突，等待放行超时')
                    yield
                case.parked = False
                if kind == 'goal':
                    release('start', case.routes.records[case.robot][-1]['granted_s'])
            if selector is not None:
                selector.plan(time.monotonic_ns(), [(p.pose.position.x, p.pose.position.y) for p in path.poses], fixed=True)
            detour['tracking_requested'] = True
            # A pullout's commands and NMPC modes cannot prove the next leg ran.
            prior_counts = counts.copy()
            tracking_since = None
            steering.clear()
            probe = None
            if destination is target and station_brake_enabled(case, field):
                station_checker = nav_parameters(case)['controller_server']['ros__parameters']['goal_checker']
            if (destination is target and case.project and case.precision
                    and not case.project.get('strict_handoff')
                    and (reservation is None or (case.project.get('fleet_protocol') == 2
                         and case.robot in case.routes.active))
                    and case.project.get('precision_stop') is True and not case.project.get('arrival_profile')
                    and handoff.eligible(field.station, field.entry, case.settings['navigation']['controller'],
                                         case.settings['nav_tuning'])):
                plan = [[p.pose.position.x, p.pose.position.y] for p in path.poses]
                checker = nav_parameters(case)['controller_server']['ros__parameters']['goal_checker']
                checked = -math.inf
                def probe(started):
                    nonlocal checked
                    if (not trace or trace[-1][0] < checked+.05 or (events and events[-1][1])
                            or any(counts[k] == prior_counts[k] for k in counts)):
                        return
                    checked = trace[-1][0]
                    info = handoff.candidate(case.model, field.goal, plan, trace, started, checker)
                    if info and handoff.reachable(field, Pose(x,y,yaw), state.twist,
                                                  case.settings['travel_policy'] != 'no_strafe'):
                        return dict(info, sample_s=checked-begin, center_offset=[case.model.center_x, case.model.center_y])
            yield from run(FollowPath, 'follow_path', FollowPath.Goal(
                path=path, controller_id='FollowPath', goal_checker_id='goal_checker'), probe)
        phase = 'settling'
        success = time.monotonic()
        at_success = dict(x=x, y=y, yaw=yaw, speed=state.twist.speed, angular=state.twist.w, distance_m=travel)
        if success-last > .2:
            raise RuntimeError('Stale final command at action return')
        # A command timeout alone is not a stop. Require an explicit zero and
        # a continuous window of stationary simulated odometry samples.
        deadline = time.monotonic()+4.
        quiet = None
        while time.monotonic() < deadline:
            yield
            if not trace:
                continue
            sample = trace[-1]
            if (sample[0] >= success and command.linear.x == command.linear.y == command.angular.z == 0.
                    and (not near or (sample[12] is not None and sample[0]-sample[12] >= begin+near['request_s']))
                    and sample[14] == sample[15] == sample[16] == 0.
                    and sample[4] == sample[13] == sample[5] == 0.):
                if quiet is None:
                    quiet = sample[0]
                if sample[0]-quiet >= case.hold:
                    break
            else:
                quiet = None
        else:
            raise RuntimeError('No sustained stop after action return')
        if not use_tree and any(counts[k] == prior_counts[k] for k in counts):
            raise RuntimeError('Incomplete velocity chain for FollowPath')
        return success, at_success, quiet

    def release(event, stamp=None):
        if stamp is None:
            stamp = time.monotonic() - begin
            case.routes.release(case.robot, Pose(x, y, yaw), stamp)
        case.released[case.robot+':'+event] = stamp
        traffic.append(dict(event=event, seconds=stamp))

    if reservation is not None and reservation.get('hold'):
        # A tour can leave a participant parked for the entire leg. Keep its
        # real scans, guard, odometry and shared-world proposals, but no action.
        others = [n for n, rule in case.routes.rules.items() if not rule.get('hold')]
        if (not case.project.get('fleet_tour') or not others or reservation['bay'] or reservation['after']
                or case.project['target'] != case.project['start']):
            raise ValueError('Invalid tour parking reservation')
        case.routes.initial.discard(case.robot)
        phase = 'parked'
        try:
            while not all(name+':arrived' in case.released for name in others):
                yield
        finally:
            report = dict(case.settings['navigation'], scene=case.scene, tuning=case.settings['nav_tuning'],
                          failures=[], navigation_passed=False, peer_beams=case.peer_beams)
            record_navigation(report)
            report.update(execution='parked', final_steers=list(state.steers))
            case.fleet_trace = report
        return

    try:
        if incoming is not None and (not isinstance(incoming, dict) or use_tree or reservation is not None
                                     or turn is not None or link is not None):
            raise ValueError('预规划仅支持单车连续路线，不能替换避让点或进场路径')
        if reservation is not None:
            if reservation['bay'] is not None:
                bay = Pose(*reservation['bay'])
                dest = case.model.base(bay)
                refuge = PoseStamped(header=target.header)
                refuge.pose.position.x, refuge.pose.position.y = dest.x, dest.y
                refuge.pose.orientation.z, refuge.pose.orientation.w = math.sin(dest.yaw/2), math.cos(dest.yaw/2)
                yield from navigate(refuge)
                phase = 'waiting'
                center = case.model.center(Pose(x,y,yaw))
                # reserve() leaves 100 mm of extra corridor clearance at the bay.
                # This is not a final goal and must never borrow a docking capture radius.
                checker = nav_parameters(case)['controller_server']['ros__parameters']['goal_checker']
                if (math.hypot(center.x-bay.x, center.y-bay.y) > min(.1, checker['xy_goal_tolerance'])
                        or abs(math.remainder(center.yaw-bay.yaw, math.tau)) > checker['yaw_goal_tolerance']):
                    raise RuntimeError('Pullout not reached; corridor still reserved')
                case.parked = True
                release('clear')
            while case.routes.exchange and not all(token in case.released for token in reservation['after']):
                if time.monotonic()-begin > peer_budget:
                    raise TimeoutError('Traffic reservation timeout')
                yield
            if case.routes.exchange and reservation['after']:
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
        success, at_success, quiet = yield from navigate(target)
        if near:
            phase = 'checking_handoff'
            near.update(stopped_m=center_distance(x,y,yaw), settled_steers=list(state.steers))
            if near['stopped_m'] > handoff.FINE_CAPTURE_M:
                raise RuntimeError('近点交接制动后超过捕获范围')
            if (case.model.name == 'differential' and case.project.get('continuous')
                    and not field.station and (field.entry or {}).get('strategy') == 'normal'):
                field.join_free_stroke = True
                near['free_stroke'] = True
            expected = yield from handoff.preview(field, Pose(x,y,yaw), state,
                                                   case.settings['travel_policy'] != 'no_strafe')
            near.update(preview_peak_m=expected['peak_distance_m'], passed=True)
    except (RuntimeError, TimeoutError, ValueError) as exc:
        _, angle = field.errors(x,y,yaw)
        distance = center_distance(x, y, yaw)
        denial = {}
        if (reservation is not None and case.project.get('fleet_tour', {}).get('supply_stage')
                and case.parked and not traffic and isinstance(exc, ValueError)
                and str(exc).startswith('实际路线互锁')):
            # No FollowPath was admitted. Keep both participants and guards
            # ticking so an independent review can prove a stationary refusal.
            denied = time.monotonic()
            first = len(trace)
            while len(trace) == first or trace[-1][0] - trace[first][0] < case.hold:
                if time.monotonic() - denied > case.hold + 2.:
                    raise TimeoutError('互锁后未取得连续停稳采样') from exc
                yield
            denial = dict(denied_s=denied-begin, final_steers=list(state.steers),
                          tracking_requested=detour['tracking_requested'], commands=counts.copy())
        save(dict(case.settings['navigation'], scene=case.scene, goal=field.goal, tuning=case.settings['nav_tuning'],
                  navigation_passed=False, navigation_outcome=navigation_outcome(case.model, target_base, trace, tracking_since) if trace else None,
                  final_error_m=distance, yaw_error_rad=angle, final_x=x, final_y=y, failures=[str(exc)], **denial))
        raise
    base_error, yaw_error = field.errors(x,y,yaw)
    error = center_distance(x, y, yaw)
    goal = nav_parameters(case)['controller_server']['ros__parameters']['goal_checker']
    failures = []
    if not all(counts.values()) or not trace or any(
            not (-case.model.reverse-1e-6 <= s[4] <= case.model.forward+1e-6
                 and abs(s[13]) <= case.model.lateral+1e-6 and abs(s[5]) <= case.model.yaw_rate+1e-6)
            for s in trace):
        failures.append('velocity chain')
    if field.boxes and not hits:
        failures.append('no obstacle returns')
    options = case.settings['nav_tuning']
    report = dict(case.settings['navigation'], scene=case.scene, tuning=case.settings['nav_tuning'],
                  goal=field.goal, checker=goal, path_points=len(path.poses) if path else 0, commands=counts, scan_hits=hits,
                  at_success=at_success, final_x=x, final_y=y, peak_mps=peak, final_error_m=error,
                  yaw_error_rad=yaw_error, elapsed_s=success-begin, coast_m=travel-at_success['distance_m'],
                  settle_s=quiet-success, hold_s=case.hold, travel_m=travel, failures=failures)
    outcome = navigation_outcome(case.model, target_base, trace, tracking_since)
    report['navigation_outcome'] = outcome
    report['nav2_action_succeeded'] = not near
    if case.project and case.precision:
        from vehicle_core.course import check_capture
        try:
            check_capture({'precision_stop': True}, 0, outcome['center_error_m'], outcome['yaw_error_rad'])
        except ValueError as exc:
            failures.append(str(exc))
    if near:
        report['at_cancel'] = report.pop('at_success')
    else:
        failures.extend(settled_failures(
            base_error, yaw_error, outcome, case.settings['navigation']['controller'], goal, options,
            profile=(case.project or {}).get('arrival_profile'), final=bool(case.project and not case.precision),
            handoff=bool(case.project and case.precision)))
    if case.settings['nav_tuning'].get('terminal_range_m'):
        if not outcome['terminal_active']:
            failures.append('Missing terminal tracking evidence')
        # Overshoot and reverse distance remain in navigation_outcome for audit.
    report['navigation_passed'] = not failures and not near
    if case.precision and not failures:
        record_navigation(report)
        reason = acceptance_failure(report, runtime_evidence(report, True), before_precision=True)
        if reason:
            failures.append(reason)
            report['navigation_passed'] = False
    if near and failures:
        near['passed'] = False
    if case.precision and not failures:
        requested_xy = options.get('goal_xy_m', goal['xy_goal_tolerance'])
        requested_yaw = options.get('goal_yaw_rad', goal['yaw_goal_tolerance'])
        tolerance = arrival_limits() if case.project else (requested_xy, requested_yaw)
        live_precision = case.project and stream_live and stream_plan
        if live_precision:
            center = case.model.center(Pose(x, y, yaw))
            distance = math.hypot(center.x-field.destination.x, center.y-field.destination.y)
            send_frame(dict(stage='precision', phase='planning_approach', x=x, y=y, yaw=yaw,
                            vx=0., vy=0., angular=0., speed=0., distance=distance,
                            center_error_m=distance, yaw_error_rad=math.remainder(yaw-field.destination.yaw, math.tau)))

        def start_observer():
            if not node.context.ok():
                raise InterruptedError('Planar maneuver cancelled')
            return live_maneuver(case.model, send_frame, node.context.ok)

        fine_options = dict(hold=case.hold, initial=state, allow_side=case.settings['travel_policy'] != 'no_strafe',
                            tolerance=tolerance, start_observer=start_observer if live_precision else None)
        if reservation is None:
            report['precision'] = precision_trial(field, case.model, Pose(x,y,yaw), **fine_options)
        else:
            from tools.planar_field import precision_steps
            steps = precision_steps(field, case.model, Pose(x,y,yaw), **fine_options)
            fine_active = True
            try:
                while True:
                    fine_step = next(steps)
                    phase = fine_step[3]
                    # One proposal per world tick. Resume only after all peers
                    # have committed, including during the final stopped hold.
                    while fine_step is not None:
                        yield
            except StopIteration as complete:
                report['precision'] = complete.value
                # Thirty integrated ticks can span slightly less than 500 ms
                # on the shared ROS timer. Keep holding the route and voting
                # in every guarded world step until both clocks are satisfied.
                if complete.value['passed']:
                    from vehicle_core.course import DT
                    deadline = time.monotonic()+case.hold+2.
                    count = len(fine_frames)
                    while stopped_span(fine_frames) < case.hold:
                        if time.monotonic() > deadline or state.twist != Demand():
                            failures.append('车队共同时间未取得连续停稳采样')
                            break
                        phase = 'hold'
                        fine_step = (*motion_step(case.model, Pose(x, y, yaw), state, Demand(), DT), phase)
                        while fine_step is not None:
                            yield
                    report['channel_hold_ticks'] = len(fine_frames)-count
            except (RuntimeError, TimeoutError, ValueError) as exc:
                failures.append(str(exc))
                save(report)
                raise
            finally:
                fine_active = False
                steps.close()
            phase = 'arrived'
        if not report['precision']['passed']:
            if case.project and field.direction and field.direction.failure:
                report['precision']['failure'] = field.direction.failure
            failures.append(report['precision']['failure'])
        elif near and report['precision'] != expected:
            failures.append('近点精停与停稳后试算不符')
        elif case.project and case.project.get('depart'):
            # A failed arrival must never trigger even the first reverse step.
            validate_arrival(report)
        if not failures and case.project and case.project.get('depart'):
            from tools.planar_field import departure_trial
            try:
                report['departure_plan'] = yield from plan_departure(report['precision'])
            except (ValueError, RuntimeError, TimeoutError) as exc:
                if corridor:
                    report['rejected_corridor'] = corridor
                failures.append(f'退站前规划失败，车辆留在本站 · {exc}')
            else:
                on_step = start_observer() if live_precision else None
                exit_state = departure_trial(field, case.model, report['precision'], case.hold, on_step=on_step,
                                             alignment=corridor.get('alignment'))
                report['departure'] = exit_state
                if not exit_state['passed']:
                    if field.direction and field.direction.failure:
                        exit_state['failure'] = field.direction.failure
                    failures.append(exit_state['failure'])
                elif (exit_state['final_base'] != report['departure_plan']['start']
                      or exit_state['final_steers'] != report['departure_plan']['steers']):
                    failures.append('实际退站出口或舵角与预规划不符，禁止跟踪下一段')
    if reservation is not None and case.project.get('fleet_tour'):
        report['final_steers'] = list(state.steers)
    save(report)
    case.parked = not failures
    if reservation is not None and not failures:
        try:
            release('arrived')
        except ValueError as exc:
            failures.append(str(exc))
            raise
    if reservation is None:
        print(json.dumps({k: v for k, v in report.items() if k not in (
            'samples', 'steering', 'plan', 'planner_path', 'navigation_readback')}, allow_nan=False), flush=True)
    if failures:
        raise RuntimeError('; '.join(failures))


def main():
    worker_start = time.monotonic()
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
    parser.add_argument('--trace-only', action='store_true', help='Skip live UI frames, keep the full result trace')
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
    trace_only = vars(args).pop('trace_only')
    if trace_only and (not args.output or (project and 'members' in project)):
        parser.error('Trace-only runs need a single vehicle and a trace destination')
    behavior_tree = vars(args).pop('behavior_tree')
    if project:
        for member in project.get('members', [project]):
            settings = member['settings']
            graceful = settings['navigation']['controller'] == 'graceful'
            if graceful != (settings.get('planar_profile') == 'graceful-v1') or (graceful and (
                    args.hold < .5 or behavior_tree or (member.get('entry') and not args.precision))):
                parser.error('Graceful requires direct FollowPath, a 0.5 s hold and insertion after a gate')
    if behavior_tree and (model.holonomic or (project and 'members' in project)):
        parser.error('Tree comparison requires one non-holonomic chassis')
    behavior_tree = behavior_tree or bool(project and project.get('navigation_tree'))
    precision = vars(args).pop('precision')
    if project and (args.hold != PROJECT_HOLD_S or (project.get('precision_stop') is not None
                                                   and project['precision_stop'] is not precision)):
        parser.error('Project requires a 0.5 s stop and matching precision mode')
    if project and 'members' in project and (
            project.get('fleet_protocol') != 2 or project.get('precision_stop') is not precision
            or any(m.get('precision_stop') is not precision for m in project['members'])):
        parser.error('Fleet version or precision mismatch. Recompile the preview and update both workers.')
    slow = vars(args).pop('low_rtf')
    scene, hold, output = (vars(args).pop(k) for k in ('scene','hold','output'))
    if not .1 <= hold <= 2 or (output and output.exists()):
        parser.error('Require 0.1–2 s hold and a new output path')
    tuning = vars(args).pop('tuning')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    rclpy.init(args=[])
    try:
        from tools.planar_worker import LiveWriter
        with tempfile.TemporaryDirectory() as root, LiveWriter(None if trace_only else output) as display:
            ns = 'planar_'+uuid.uuid4().hex[:10]
            if project and 'members' in project:
                from tools.planar_fleet import run_fleet
                def fleet_participant(node, case, call):
                    case.worker_start = worker_start
                    return participant(node, case, call)
                run_fleet(project, Path(root), ns, hold, output, fleet_participant, display)
                return
            case = SimpleNamespace(worker_start=worker_start, display=display, trace_only=trace_only, behavior_tree=behavior_tree, project=project, scene=scene, hold=hold, output=output, model=model, precision=precision, settings={'low_rtf':slow, 'navigation':vars(args), 'nav_tuning':tuning},
                                   frame=lambda name: ns+'/'+name)
            if vars(args).get('controller') == 'graceful':
                # Terminal pruning needs the densified final segment regardless of
                # the entry point; projects get it from compile_project.
                case.settings['planar_profile'] = 'graceful-v1'
            if project:
                case.settings.update(project['settings'])
            else:
                case.settings['clearance_m'] = {'static': STANDARD_CLEARANCE_M}
            configure_travel(case)
            if behavior_tree:
                from vehicle_core.course import formal_tree, digest, TREE_NAME
                case.tree_path = Path(root) / TREE_NAME
                case.tree_path.write_text(formal_tree(case.settings))
                case.tree_sha256 = digest(case.tree_path)
                if project and project.get('navigation_tree', case.tree_sha256) != case.tree_sha256:
                    raise ValueError('行为树已变化，请重新编译任务')
            params = nav_parameters(case)
            check_navigation_identity(case, params)
            (Path(root)/'nav2.yaml').write_text(parameter_yaml(params))
            path = Path(root)/'params.yaml'
            path.write_text(parameter_yaml({ns:params}))
            if not check(path, '/'+ns, case, exercise=exercise):
                raise RuntimeError('Configuration audit failed')
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
