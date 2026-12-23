"""Read selected declared parameters from the active, robot-namespaced Nav2 nodes."""
import math
import time


def targets(snapshot):
    def params(node):
        return snapshot[node]['ros__parameters']

    planner = params('planner_server')['GridBased']
    server = params('controller_server')
    control = {'controller_frequency': server['controller_frequency'],
               'progress_checker.movement_time_allowance': server['progress_checker']['movement_time_allowance']}
    for plugin in [*server['controller_plugins'], 'goal_checker', 'progress_checker']:
        for key, value in server[plugin].items():
            if isinstance(value, dict):
                for field, scalar in value.items():
                    control[f'{plugin}.{key}.{field}'] = scalar
            elif not isinstance(value, list):
                control[f'{plugin}.{key}'] = value
    monitor = params('collision_monitor')
    return {'planner_server': {'GridBased.' + k: v for k, v in planner.items()},
            'controller_server': control,
            'velocity_smoother': {k: params('velocity_smoother')[k] for k in
                                  ('max_velocity', 'min_velocity', 'max_accel', 'max_decel', 'velocity_timeout', 'smoothing_frequency')},
            'collision_monitor': {'source_timeout': monitor['source_timeout'],
                                  'FootprintApproach.time_before_collision': monitor['FootprintApproach']['time_before_collision']}}


def same(a, b):
    if type(a) is not type(b):
        return False
    if isinstance(a, list):
        return len(a) == len(b) and all(same(x, y) for x, y in zip(a, b))
    return math.isclose(a, b, rel_tol=1e-9, abs_tol=1e-10) if isinstance(a, float) else a == b


def compare(expected, observed):
    missing, differences = [], {}
    for name, value in expected.items():
        actual = observed.get(name)
        if actual is None:
            missing.append(name)
        elif not same(value, actual):
            differences[name] = {'expected': value, 'actual': actual}
    return dict(status='mismatch' if differences else 'partial' if missing else 'matched',
                checked=len(expected)-len(missing), missing=missing, differences=differences,
                observed=observed)


def readback(bridge):
    from rcl_interfaces.srv import GetParameters
    from rclpy.parameter import parameter_value_to_python
    from vehicle_core.course import PARAMS_NAME

    from vehicle_core.nav_config import nav_parameters, parameter_yaml

    snapshot = nav_parameters(bridge.case)
    if parameter_yaml(snapshot).encode() != (bridge.run_dir / PARAMS_NAME).read_bytes():
        # Never substitute current defaults when replaying an older frozen trial.
        return dict(status='unavailable', checked=0, reason='snapshot format or generator changed')
    groups = targets(snapshot)
    expected = {node + '.' + k: v for node, fields in groups.items() for k, v in fields.items()}
    clients, pending, observed, errors = {}, {}, {}, {}

    def request(node, names):
        future = clients[node].call_async(GetParameters.Request(names=list(names)))
        pending[future] = (node, names)

    try:
        for node in groups:
            clients[node] = bridge.create_client(GetParameters, node + '/get_parameters')
        deadline = time.monotonic() + 2.0
        waiting = set(groups)
        while (waiting or pending) and time.monotonic() < deadline:
            for node in list(waiting):
                if clients[node].service_is_ready():
                    waiting.remove(node)
                    request(node, tuple(groups[node]))
            for future, (node, names) in list(pending.items()):
                if not future.done():
                    continue
                del pending[future]
                if future.exception() is not None:
                    errors[node] = str(future.exception())
                    continue
                values = future.result().values
                if len(values) != len(names):
                    # Jazzy can return an empty batch for a single undeclared key.
                    # Bisect without extending the original heartbeat deadline.
                    if len(names) > 1:
                        mid = len(names) // 2
                        request(node, names[:mid])
                        request(node, names[mid:])
                    else:
                        errors[node + '.' + names[0]] = 'incomplete parameter response'
                    continue
                for key, raw in zip(names, values):
                    value = parameter_value_to_python(raw) if raw.type else None
                    if hasattr(value, 'tolist'):
                        value = value.tolist()
                    if any(isinstance(v, float) and not math.isfinite(v) for v in
                           (value if isinstance(value, list) else [value])):
                        value = 'non-finite'
                    if value is not None:
                        observed[node + '.' + key] = value
            if waiting or pending:
                bridge.tick()  # keep simulation heartbeat and feedback checks active
        errors.update({node: 'service unavailable' for node in waiting})
        errors.update({node: 'response timeout' for node, _ in pending.values()})
    finally:
        for client in clients.values():
            bridge.destroy_client(client)
    return dict(compare(expected, observed), errors=errors, stamp_ns=bridge.sample['stamp_ns'])
