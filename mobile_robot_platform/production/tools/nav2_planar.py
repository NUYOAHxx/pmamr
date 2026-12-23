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
from tools.planar_field import FIELDS, precision_trial
from vehicle_core.drive import Actuation, motion_step
from vehicle_core.model import Pose, Twist as Demand
from vehicle_core.carter import navigation_model
from vehicle_core.model import MODELS
from vehicle_core.nav_config import nav_parameters, parameter_yaml


def exercise(node, case, call):
    field = FIELDS[case.scene]
    gx, gy, heading = field.goal
    import rclpy
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped, Twist
    from lifecycle_msgs.msg import Transition
    from lifecycle_msgs.srv import ChangeState
    from nav_msgs.msg import OccupancyGrid, Odometry
    from nav2_msgs.action import ComputePathToPose, FollowPath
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
    world.data = field.grid()
    grid.publish(world)
    base, frame = case.frame('base_link'), case.frame('odom')
    x = y = yaw = peak = lateral = 0.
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

    def tick():
        nonlocal x, y, yaw, previous, peak, lateral, travel, hits, state, last_preview
        now = time.monotonic()
        dt = now - previous
        previous = now
        if dt > .25:
            raise RuntimeError('Simulator missed heartbeat')
        vel = command if now-last < .2 else Twist()
        demand = Demand(vel.linear.x, vel.angular.z, vel.linear.y)
        if not all(map(math.isfinite, demand.vector)) or (not case.model.holonomic and abs(demand.vy) > 1e-6):
            raise ValueError('Invalid body command')
        pose_after, state, _ = motion_step(case.model, Pose(x,y,yaw), state, demand, dt)
        x, y, yaw = pose_after.x, pose_after.y, pose_after.yaw
        v, w, vy = state.twist.v, state.twist.w, state.twist.vy
        peak = max(peak, abs(v))
        travel += state.twist.speed*dt
        lateral = max(lateral, abs(y))
        trace.append((now, x, y, yaw, v, w, *stages.get('cmd_vel_nav',(None,None)),
                      *stages.get('cmd_vel_smoothed',(None,None)),
                      *(now-received[k] if k in received else None for k in counts), vy))
        if case.output and now-last_preview > .25:
            last_preview = now
            tmp = case.output.with_suffix('.tmp')
            tmp.write_text(json.dumps(dict(scene=case.scene, goal=field.goal, boxes=field.boxes,
                footprint=case.model.footprint, xy=[[r[1],r[2]] for r in trace[::5]], speed=state.twist.speed, yaw=yaw,
                distance=field.errors(x,y,yaw)[0], monitor=events[-1][1:] if events else None,
                plan=[[p.pose.position.x,p.pose.position.y] for p in path.poses] if path else [])))
            tmp.replace(case.output.with_suffix('.live.json'))
        if field.collision(case.model.footprint, x, y, yaw):
            raise RuntimeError(f'Footprint contact at {x}, {y}, {yaw}')
        stamp = node.get_clock().now().to_msg()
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
        ranges = field.ranges(x, y, yaw)
        hits += sum(map(math.isfinite, ranges))
        rays = LaserScan(angle_min=-math.pi, angle_max=math.pi-math.pi/180, angle_increment=math.pi/180,
                         range_min=.03, range_max=12., ranges=ranges)
        rays.header.frame_id, rays.header.stamp = base, stamp
        scan.publish(rays)

    path = None
    node.create_timer(.02, tick)
    for name in ('collision_monitor', 'velocity_smoother', 'controller_server', 'planner_server'):
        req = ChangeState.Request(transition=Transition(id=Transition.TRANSITION_ACTIVATE))
        if not call(name+'/change_state', ChangeState, req).success:
            raise RuntimeError('Failed to activate '+name)

    def run(action, name, goal):
        client = ActionClient(node, action, name)
        def wait(test, seconds):
            deadline = time.monotonic()+seconds
            while not test():
                if time.monotonic() > deadline:
                    raise TimeoutError(f'{name}: {counts}, x={x}')
                rclpy.spin_once(node, timeout_sec=.02)
        try:
            wait(client.server_is_ready, 4)
            sent = client.send_goal_async(goal)
            wait(sent.done, 4)
            if not sent.result().accepted:
                raise RuntimeError(name+' rejected')
            result = sent.result().get_result_async()
            wait(result.done, 45)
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
    begin = time.monotonic()
    path = None

    def save(report):
        if case.output:
            report.update(plan=[[p.pose.position.x,p.pose.position.y] for p in (path.poses if path else [])],
                          boxes=field.boxes, columns=['seconds','x','y','yaw','v','w','nav_v','nav_w','smooth_v','smooth_w',
                          'nav_age_s','smooth_age_s','output_age_s','vy'], model=case.model.name, footprint=case.model.footprint,
                          monitor_events=[dict(seconds=t-begin, action=a, polygon=p) for t,a,p in events],
                          samples=[[t-begin,*rest] for t,*rest in trace if t>=begin])
            with case.output.open('x') as out:
                json.dump(report, out, allow_nan=False)

    try:
        path = run(ComputePathToPose, 'compute_path_to_pose', ComputePathToPose.Goal(goal=target, planner_id='GridBased')).path
        if len(path.poses) < 2 or path.header.frame_id != 'map':
            raise RuntimeError('Invalid path')
        run(FollowPath, 'follow_path', FollowPath.Goal(path=path, controller_id='FollowPath', goal_checker_id='goal_checker'))
        success = time.monotonic()
        at_success = dict(x=x, y=y, speed=state.twist.speed, angular=state.twist.w, distance_m=travel)
        if success-last > .2:
            raise RuntimeError('Stale final command at action success')
        # A command timeout alone is not a stop. Require an explicit zero and
        # a continuous window of stationary simulated odometry samples.
        deadline = time.monotonic()+4.
        quiet = None
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
            sample = trace[-1]
            if (sample[0] >= success and math.hypot(command.linear.x,command.linear.y) <= .001 and abs(command.angular.z) <= .001
                    and math.hypot(sample[4],sample[-1]) <= .001 and abs(sample[5]) <= .001):
                if quiet is None:
                    quiet = sample[0]
                if sample[0]-quiet >= case.hold:
                    break
            else:
                quiet = None
        else:
            raise RuntimeError('No sustained stop after action success')
    except (RuntimeError, TimeoutError, ValueError) as exc:
        distance, angle = field.errors(x,y,yaw)
        save(dict(case.settings['navigation'], scene=case.scene, goal=field.goal, tuning=case.settings['nav_tuning'],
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
                  goal=field.goal, checker=goal, path_points=len(path.poses), commands=counts, scan_hits=hits,
                  at_success=at_success, final_x=x, final_y=y, peak_mps=peak, final_error_m=error,
                  yaw_error_rad=yaw_error, elapsed_s=success-begin, coast_m=travel-at_success['distance_m'],
                  settle_s=quiet-success, hold_s=case.hold, travel_m=travel, failures=failures)
    report['navigation_passed'] = not failures
    report['low_rtf'] = case.settings['low_rtf']
    if not failures and case.precision:
        report['precision'] = precision_trial(field, case.model, Pose(x,y,yaw), hold=case.hold,
            allow_side=case.settings['nav_tuning'].get('travel_mode') != 2)
        if not report['precision']['passed']:
            failures.append(report['precision']['failure'])
    print(json.dumps(report, allow_nan=False), flush=True)
    save(report)
    if failures:
        raise RuntimeError('; '.join(failures))


def main():
    import rclpy
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--planner', choices=['navfn','smac'], default='navfn')
    parser.add_argument('--controller', choices=['dwb','mppi','rpp'], default='dwb')
    parser.add_argument('--tuning', type=json.loads, default={}, help='JSON navigation overrides for this run only')
    parser.add_argument('--scene', choices=tuple(FIELDS), default='straight')
    parser.add_argument('--hold', type=float, default=.25, help='Post-action zero velocity duration, seconds')
    parser.add_argument('--output', type=Path, help='New JSON path for plan and sampled trajectory')
    parser.add_argument('--model', choices=[*MODELS,'carter'], default='differential')
    parser.add_argument('--precision', action='store_true')
    parser.add_argument('--low-rtf', action='store_true')
    args = parser.parse_args()
    name = vars(args).pop('model')
    model = navigation_model() if name == 'carter' else MODELS[name]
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
            case = SimpleNamespace(scene=scene, hold=hold, output=output, model=model, precision=precision, settings={'low_rtf':slow, 'navigation':vars(args), 'nav_tuning':tuning},
                                   frame=lambda name: ns+'/'+name)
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
