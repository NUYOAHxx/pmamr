"""Configure (never activate) real Jazzy servers in an isolated test environment.

Run with ROS sourced: python3 -m tools.check_nav2_jazzy [--overrides]
No map, simulator or robot required. Does not evaluate driving performance.
"""
from contextlib import contextmanager
import argparse
import json
import platform
import xml.etree.ElementTree as ET
import os
from pathlib import Path
import signal
import subprocess
import tempfile
from types import SimpleNamespace
import uuid

from vehicle_core.model import MODELS
from vehicle_core.carter import navigation_model
from vehicle_core.nav_config import nav_parameters, parameter_yaml
from ros2_ws.src.mrp_bringup.mrp_bringup.nav_audit import readback

SERVERS = {'planner_server': 'nav2_planner', 'controller_server': 'nav2_controller',
           'velocity_smoother': 'nav2_velocity_smoother', 'collision_monitor': 'nav2_collision_monitor'}
OVERRIDES = dict(goal_xy_m=.075, goal_yaw_rad=.08, goal_stopped=1, goal_linear_mps=.025,
                 goal_angular_rps=.04, progress_radius_m=.09, smoothing_hz=40.,
                 mppi_constraint_weight=4.5, mppi_cost_weight=4.6, mppi_goal_angle_weight=3.2,
                 mppi_path_align_weight=9., mppi_path_angle_weight=2.8, navfn_final_heading=1, smac_iterations=3456, smac_non_straight=1.4,
                 dwb_path_forward_m=.14, dwb_goal_forward_m=.13, dwb_slowing=4.,
                 mppi_iterations=2, mppi_gamma=.02, mppi_temperature=.25,
                 rpp_curve_radius_m=.7, rpp_approach_dist_m=.4)


def capture(case, call):
    """Capture configured values, not presumed factory defaults."""
    from ament_index_python.packages import get_package_share_directory
    from rcl_interfaces.srv import ListParameters, GetParameters, DescribeParameters
    from rclpy.parameter import parameter_value_to_python
    from vehicle_core.nav_config import PLANNER_PACKAGES, CONTROLLER_PACKAGES
    choice = case.settings['navigation']
    packages = set(SERVERS.values()) | {PLANNER_PACKAGES[choice['planner']], CONTROLLER_PACKAGES[choice['controller']]}
    versions = {name: ET.parse(Path(get_package_share_directory(name))/'package.xml').findtext('version')
                for name in sorted(packages)}
    result = dict(model=case.model.name, navigation=choice, versions=versions, parameters={})
    for server in SERVERS:
        names = sorted(call(server+'/list_parameters', ListParameters, ListParameters.Request(depth=0)).result.names)
        names = [key for key in names if not key.startswith(('qos_overrides.', 'bond.'))]
        descriptors = call(server+'/describe_parameters', DescribeParameters,
                           DescribeParameters.Request(names=names)).descriptors
        if len(descriptors) != len(names):
            raise RuntimeError('Missing descriptors: '+server)
        for descriptor in descriptors:
            key = descriptor.name
            if not descriptor.type:
                continue
            response = call(server+'/get_parameters', GetParameters, GetParameters.Request(names=[key]))
            value = parameter_value_to_python(response.values[0]) if response.values and response.values[0].type else None
            if hasattr(value, 'tolist'):
                value = value.tolist()
            if isinstance(value, bytes):
                value = list(value)
            result['parameters'][server+'.'+key] = dict(value=value, type=descriptor.type,
                    read_only=descriptor.read_only, description=descriptor.description)
    return result


def check(path, namespace, case, *, exercise=None, catalog=None):
    with configured(path, namespace, case, simulation=bool(exercise)) as (node, call, report):
        if report['status'] != 'matched':
            return False
        if catalog:
            catalog(case, call)
        if exercise:
            case.navigation_readback = report
            exercise(node, case, call)
        return True


@contextmanager
def configured(path, namespace, case, *, simulation, executor=None, clock_topic=None):
    """Hold a real server group until its simulation (possibly shared) exits."""
    from ament_index_python.packages import get_package_prefix
    import rclpy
    from lifecycle_msgs.srv import ChangeState
    from lifecycle_msgs.msg import Transition

    node = rclpy.create_node('check_parameters', namespace=namespace)
    processes = []
    if executor is not None:
        executor.add_node(node)
    if simulation and not clock_topic:
        from rosgraph_msgs.msg import Clock
        clock = node.create_publisher(Clock, 'clock', 10)
        node.create_timer(.02, lambda: clock.publish(Clock(clock=node.get_clock().now().to_msg())))

    def call(name, service, request):
        client = node.create_client(service, name)
        if not client.wait_for_service(timeout_sec=8.):
            raise RuntimeError('No service: ' + name)
        future = client.call_async(request)
        if executor is None:
            rclpy.spin_until_future_complete(node, future, timeout_sec=12.)
        else:
            executor.spin_until_future_complete(future, timeout_sec=12.)
        if not future.done():
            raise RuntimeError('Timeout: ' + name)
        return future.result()

    try:
        for server, package in SERVERS.items():
            exe = Path(get_package_prefix(package)) / 'lib' / package / server
            extra = []
            if simulation:
                for topic in ('tf', 'tf_static', 'map', 'clock'):
                    dest = clock_topic if topic == 'clock' and clock_topic else namespace+'/'+topic
                    extra.extend(['-r', '/'+topic+':='+dest])
                if server in ('controller_server', 'velocity_smoother'):
                    extra.extend(['-r', 'cmd_vel:=cmd_vel_nav'])
            processes.append(subprocess.Popen([str(exe), '--ros-args', '-r', '__ns:='+namespace,
                              '-r', '__node:='+server, '--params-file', str(path), *extra, '--log-level', 'error']))
        for server in SERVERS:
            req = ChangeState.Request(transition=Transition(id=Transition.TRANSITION_CONFIGURE))
            if not call(server+'/change_state', ChangeState, req).success:
                raise RuntimeError('Failed to configure ' + server)
        bridge = SimpleNamespace(case=case, run_dir=path.parent, sample={'stamp_ns': 0},
                                 create_client=node.create_client, destroy_client=node.destroy_client,
                                 tick=lambda: executor.spin_once(timeout_sec=.01) if executor else rclpy.spin_once(node, timeout_sec=.01))
        report = readback(bridge)
        print(report['status'], report['checked'], report['missing'], report['differences'], report['errors'], flush=True)
        yield node, call, report
    finally:
        for proc in processes:
            proc.send_signal(signal.SIGINT)
        for proc in processes:
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        if executor is not None:
            executor.remove_node(node)
        node.destroy_node()


def main():
    import rclpy
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--overrides', action='store_true')
    parser.add_argument('--all', action='store_true', help='Run all catalog combinations')
    parser.add_argument('--catalog', type=Path, help='Save versioned configured node evidence to a new JSON file')
    args = parser.parse_args()
    records = []
    def collect(case, call):
        records.append(capture(case, call))
    if args.catalog and args.catalog.exists():
        parser.error('Catalog already exists')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    rclpy.init(args=[])
    ok = True
    try:
        with tempfile.TemporaryDirectory() as tmp:
            models = dict(MODELS, carter=navigation_model())
            cases = [('differential', 'navfn', 'dwb'), ('differential', 'smac', 'rpp'),
                     ('mecanum', 'smac', 'mppi')]
            if args.all:
                cases = [(name, planner, controller) for name, model in models.items()
                         for planner in ('navfn', 'smac') for controller in ('dwb', 'mppi', 'rpp')
                         if not (model.holonomic and controller == 'rpp')]
            for model, planner, controller in cases:
                print(model, planner, controller, flush=True)
                namespace = 'probe_'+uuid.uuid4().hex[:10]
                settings = dict(navigation=dict(planner=planner, controller=controller),
                                nav_tuning=OVERRIDES if args.overrides else {})
                case = SimpleNamespace(model=models[model], settings=settings, frame=lambda name: namespace+'/'+name)
                snapshot = nav_parameters(case)
                (Path(tmp)/'nav2.yaml').write_text(parameter_yaml(snapshot))
                path = Path(tmp)/'params.yaml'
                path.write_text(parameter_yaml({namespace: snapshot}))
                ok &= check(path, '/'+namespace, case, catalog=collect if args.catalog else None)
    finally:
        rclpy.shutdown()
    if args.catalog and ok:
        data = dict(schema=1, ros=os.environ.get('ROS_DISTRO'), architecture=platform.machine(),
                    overrides=args.overrides, records=records)
        text = json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2)
        with args.catalog.open('x') as out:
            out.write(text+'\n')
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
