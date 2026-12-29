"""One planar world. Each member runs the single-vehicle ROS participant, not a replay."""
from contextlib import ExitStack
from dataclasses import dataclass
from itertools import combinations
from math import isfinite
from vehicle_core.course import require
from tools.planar_peer_guard import check_peer_braking
from tools.planar_routes import RouteCoordinator
import json
from types import SimpleNamespace
import time

from tools.check_nav2_jazzy import configured
from vehicle_core.model import load_model
from vehicle_core.nav_config import nav_parameters, parameter_yaml, check_navigation_identity
from vehicle_core.traffic import check_sweeps


@dataclass(frozen=True)
class Proposal:
    before: object
    after: object
    reach: float
    twist: object
    commit: object
    brake: object = None


def select_brakes(robots, proposals, margin, *, max_trials=256):
    """Return replacements without committing any proposal.

    Both fleet guards are pairwise. If a pair fails as proposed and braking
    only B cannot fix it, every solution must brake A. This is a necessary
    condition only. Check the entire world again, including new conflicts.
    """
    require(robots.keys() == proposals.keys() and proposals, 'Incomplete world')
    models = {n: r.case.model for n,r in robots.items()}
    boxes = {n: models[n].envelope_pose(p.before) for n,p in proposals.items()}

    def safe(group, *, propagate=False):
        require(all(isfinite(p.reach) and p.reach >= 0 for p in group.values()), 'Invalid relative sweep')
        try:
            check_sweeps({n: (boxes[n],p.reach) for n,p in group.items()}, margin)
            check_peer_braking({n: (models[n],p.after,p.twist) for n,p in group.items()}, margin)
        except ValueError as exc:
            if propagate or not str(exc).startswith(('blocked relative sweep:', 'blocked peer braking sweep:')):
                raise
            return False
        return True

    if not any(p.brake for p in proposals.values()):
        # Retain the detailed guard error for a world with no alternative.
        safe(proposals, propagate=True)
        return {}
    if safe(proposals):
        return {}
    order = sorted((n for n,p in proposals.items() if p.brake),
                   key=lambda n: (robots[n].case.project['priority'], -int(n[-2:])))
    brakes = {n: proposals[n].brake() for n in order}
    require(all(p.before == proposals[n].before for n,p in brakes.items()), 'Brake changed origin')
    forced = set()
    for a,b in combinations(proposals, 2):
        if safe({a: proposals[a], b: proposals[b]}):
            continue
        for n,other in ((a,b),(b,a)):
            if other not in brakes or not safe({k: proposals[k] if k == n else brakes[k] for k in (a,b)}):
                require(n in brakes, 'Conflict requires an unavailable brake')
                forced.add(n)
    remaining = [n for n in order if n not in forced]
    # Filtering by a mandatory subset preserves world_step's size and tie order.
    trials = 0
    for size in range(0 if forced else 1, len(remaining)+1):
        for extra in combinations(remaining, size):
            trials += 1
            require(trials <= max_trials, 'Brake trial budget exhausted, no commit')
            chosen = {n: brakes[n] for n in order if n in forced or n in extra}
            if safe(proposals | chosen):
                return chosen
    raise ValueError('No safe braking combination')


def world_step(robots, now, stamp, margin):
    # Propose, test the whole world, then commit once. A rejected proposal
    # must never reach a peer's scan or appear in a trajectory.
    proposals = {n: r.advance(now) for n, r in robots.items()}

    selected = select_brakes(robots, proposals, margin)
    proposals.update(selected)
    for name, proposal in proposals.items():
        case = robots[name].case
        routes = getattr(case, 'routes', None)
        if getattr(routes, 'automatic', False):
            # Lifecycle calls can spin the world timer before the common
            # mission epoch exists. All participants are still parked then.
            routes.observe(name, proposal, now-getattr(case, 'begin', now))
    for n in selected:
        robots[n].case.peer_brakes += 1
    boxes = {n: robots[n].case.model.envelope_pose(p.after) for n, p in proposals.items()}
    for proposal in proposals.values():
        proposal.commit()
    for name, robot in robots.items():
        robot.publish(stamp, [box for other, box in boxes.items() if other != name])


def run_fleet(project, root, ns, hold, output, participant, display):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rosgraph_msgs.msg import Clock

    members = project['members']
    if not output or not 2 <= len(members) <= 4:
        raise ValueError('Fleet requires 2–4 robots and a trace destination')
    routes = RouteCoordinator(project)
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
            if now-last_live >= 1 / 60:
                last_live = now
                live = [getattr(r.case, 'live_pose', None) for r in robots.values()]
                if all(live):
                    display.submit('live', (dict(live[0], members=live), None))

        from tools.nav2_planar import configure_travel, feedback_period
        # Clock must already be running for lifecycle configuration.
        timer = owner.create_timer(.01, step)
        for i, member in enumerate(members):
            name = f'robot{i+1:02}'
            namespace = ns+'_'+name
            directory = root/name
            directory.mkdir()
            data = {**project, **member}
            case = SimpleNamespace(project=data, scene='project', hold=hold, precision=member.get('precision_stop', False),
                routes=routes, peer_brakes=0,
                reservation=project['reservations'][name], released=released, robot=name, parked=True,
                model=load_model(data['vehicle']), settings=data['settings'], peer_beams=0,
                output=directory/'trace.json', frame=lambda frame, ns=namespace: ns+'/'+frame)
            configure_travel(case)
            params = nav_parameters(case)
            check_navigation_identity(case, params)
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
