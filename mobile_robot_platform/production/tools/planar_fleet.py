"""One planar world. Each member runs the single-vehicle ROS participant, not a replay."""
from contextlib import ExitStack
import json
from types import SimpleNamespace
import time

from tools.check_nav2_jazzy import configured
from vehicle_core.model import load_model
from vehicle_core.nav_config import nav_parameters, parameter_yaml
from vehicle_core.traffic import check_sweeps


def world_step(robots, now, stamp, margin):
    # Two-phase update: nobody observes a mixture of t and t+dt poses.
    moves, boxes = {}, {}
    for name, robot in robots.items():
        before, after, bound = robot.advance(now)
        box = robot.case.model.envelope_pose
        moves[name] = box(before), bound
        boxes[name] = box(after)
    check_sweeps(moves, margin)
    for name, robot in robots.items():
        robot.publish(stamp, [box for other, box in boxes.items() if other != name])


def run_fleet(project, root, ns, hold, output, participant):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rosgraph_msgs.msg import Clock

    members = project['members']
    if not output or not 2 <= len(members) <= 4:
        raise ValueError('Fleet requires 2–4 robots and a trace destination')
    robots = {}
    released = {}
    margin = project['settings']['clearance_m']['vehicle']
    clock_topic = '/' + ns + '/clock'
    failures = []
    with ExitStack() as stack:
        executor = SingleThreadedExecutor()
        stack.callback(executor.shutdown)
        owner = rclpy.create_node('world', namespace='/'+ns)
        stack.callback(owner.destroy_node)
        executor.add_node(owner)
        clock = owner.create_publisher(Clock, clock_topic, 10)
        active = False
        last_live = 0.

        def step():
            nonlocal last_live
            now = time.monotonic()
            stamp = owner.get_clock().now().to_msg()
            clock.publish(Clock(clock=stamp))
            if not active:
                return
            world_step(robots, now, stamp, margin)
            if now-last_live > .25:
                last_live = now
                paths = [r.case.output.with_suffix('.live.json') for r in robots.values()]
                if all(path.is_file() for path in paths):
                    live = [json.loads(path.read_text()) for path in paths]
                    tmp = output.with_suffix('.tmp')
                    tmp.write_text(json.dumps(dict(live[0], members=live), allow_nan=False))
                    tmp.replace(output.with_suffix('.live.json'))

        from tools.nav2_planar import configure_travel, feedback_period
        # Clock must already be running for lifecycle configuration.
        timer = owner.create_timer(.02, step)
        for i, member in enumerate(members):
            name = f'robot{i+1:02}'
            namespace = ns+'_'+name
            directory = root/name
            directory.mkdir()
            data = {**project, **member}
            case = SimpleNamespace(project=data, scene='project', hold=hold, precision=False,
                reservation=project['reservations'][name], released=released, robot=name,
                model=load_model(data['vehicle']), settings=data['settings'], peer_beams=0,
                output=directory/'trace.json', frame=lambda frame, ns=namespace: ns+'/'+frame)
            configure_travel(case)
            params = nav_parameters(case)
            (directory/'nav2.yaml').write_text(parameter_yaml(params))
            path = directory/'params.yaml'
            path.write_text(parameter_yaml({namespace: params}))
            node, call, audit = stack.enter_context(configured(path, '/'+namespace, case,
                simulation=True, executor=executor, clock_topic=clock_topic))
            if audit['status'] != 'matched':
                raise RuntimeError(name+': parameter readback failed')
            case.navigation_readback = audit
            robots[name] = SimpleNamespace(case=case, task=participant(node, case, call), namespace=namespace)
        period = min(feedback_period(r.case) for r in robots.values())
        timer.timer_period_ns = int(period*1e9)
        for robot in robots.values():
            robot.case.world_period = period
            robot.advance, robot.publish, robot.activate = next(robot.task)
            stack.callback(robot.task.close)
        active = True
        for robot in robots.values():
            robot.activate()
        started = time.monotonic()
        pending = dict(robots)
        for robot in robots.values():
            robot.case.begin = started
        try:
            while pending:
                for name, robot in list(pending.items()):
                    try:
                        next(robot.task)
                    except StopIteration:
                        del pending[name]
                    except (ValueError, RuntimeError, TimeoutError) as exc:
                        del pending[name]
                        raise RuntimeError(f'{name}: {exc}') from exc
                if pending:
                    executor.spin_once(timeout_sec=.01)
        except (ValueError, RuntimeError, TimeoutError) as exc:
            failures.append(str(exc))
            for robot in pending.values():
                try:
                    robot.task.throw(RuntimeError('Fleet stopped: '+str(exc)))
                except (RuntimeError, StopIteration):
                    pass
        finally:
            active = False
        traces = []
        for name, robot in robots.items():
            trace = getattr(robot.case, 'fleet_trace', None)
            if trace is None:
                raise RuntimeError(f'{name}: missing fleet trace: {failures}')
            traces.append(dict(trace, robot=name, namespace=robot.namespace))
        with output.open('x') as stream:
            json.dump(dict(members=traces, project_key=project['key'], clock_topic=clock_topic,
                           failures=failures, vehicle_margin_m=margin), stream, allow_nan=False)
        if failures:
            raise RuntimeError(failures[0])
