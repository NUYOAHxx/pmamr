"""Check the generated Nav2 snapshot and inventory other declared project parameters."""
import math
import time


def targets(snapshot, *, behavior_tree=False):
    """Audit all generated leaves of the nodes launched for this task."""
    from vehicle_core.nav_config import parameter_groups
    return {node: fields for node, fields in parameter_groups(snapshot).items()
            if behavior_tree or node not in ('bt_navigator', 'behavior_server', 'smoother_server')}


def same(a, b):
    if type(a) is not type(b):
        return False
    if isinstance(a, list):
        return len(a) == len(b) and all(same(x, y) for x, y in zip(a, b, strict=True))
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
    groups = targets(snapshot, behavior_tree=getattr(bridge.case, 'behavior_tree', False))
    expected = {node + '.' + k: v for node, fields in groups.items() for k, v in fields.items()}
    clients, pending, observed, errors = {}, {}, {}, {}
    # Project diagnostics include values the generator does not explicitly set.
    # Never turn those into claimed matches or treat them as factory defaults.
    listings, type_clients, unset = {}, {}, []
    inventory = bool(getattr(bridge.case, 'project', None) or getattr(bridge.case, 'inventory', False))
    if inventory:
        from rcl_interfaces.srv import GetParameterTypes, ListParameters

    def request(node, names):
        future = clients[node].call_async(GetParameters.Request(names=list(names)))
        pending[future] = (node, names, 'values')

    try:
        for node in groups:
            clients[node] = bridge.create_client(GetParameters, node + '/get_parameters')
            if inventory:
                listings[node] = bridge.create_client(ListParameters, node + '/list_parameters')
                type_clients[node] = bridge.create_client(GetParameterTypes, node + '/get_parameter_types')
        deadline = time.monotonic() + 2.0
        waiting, listing = set(groups), set(listings)
        while (waiting or listing or pending) and time.monotonic() < deadline:
            for node in list(listing):
                if (node not in waiting and listings[node].service_is_ready()
                        and type_clients[node].service_is_ready()):
                    listing.remove(node)
                    future = listings[node].call_async(ListParameters.Request())
                    pending[future] = (node, (), 'list')
            for node in list(waiting):
                if clients[node].service_is_ready():
                    waiting.remove(node)
                    request(node, tuple(groups[node]))
            for future, (node, names, operation) in list(pending.items()):
                if not future.done():
                    continue
                del pending[future]
                if future.exception() is not None:
                    errors[node + '/' + operation] = str(future.exception())
                    continue
                if operation == 'list':
                    extras = tuple(sorted(set(future.result().result.names) - groups[node].keys()))
                    if extras:
                        # GetParameters rejects a whole batch on an uninitialized typed
                        # declaration. Only classify extras as unset on explicit ROS evidence.
                        query = GetParameterTypes.Request(names=list(extras))
                        pending[type_clients[node].call_async(query)] = (node, extras, 'types')
                    continue
                if operation == 'types':
                    types = future.result().types
                    if len(types) != len(names):
                        errors[node + '/types'] = 'incomplete parameter type response'
                        continue
                    unset.extend(node + '.' + k for k, t in zip(names, types, strict=True) if not t)
                    initialized = tuple(k for k, t in zip(names, types, strict=True) if t)
                    if initialized:
                        request(node, initialized)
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
                for key, raw in zip(names, values, strict=True):
                    value = parameter_value_to_python(raw) if raw.type else None
                    if hasattr(value, 'tolist'):
                        value = value.tolist()
                    if any(isinstance(v, float) and not math.isfinite(v) for v in
                           (value if isinstance(value, list) else [value])):
                        value = 'non-finite'
                    if value is not None:
                        observed[node + '.' + key] = value
                    elif key not in groups[node]:
                        unset.append(node + '.' + key)
            if waiting or listing or pending:
                bridge.tick()  # keep simulation heartbeat and feedback checks active
        errors.update({node + '/inventory': 'list or type service unavailable' for node in listing})
        errors.update({node: 'service unavailable' for node in waiting})
        errors.update({node + '/' + op: 'response timeout' for node, _, op in pending.values()})
    finally:
        for client in (*clients.values(), *listings.values(), *type_clients.values()):
            bridge.destroy_client(client)
    result = compare(expected, observed)
    # A failed enumeration is not evidence that every declared parameter was
    # inventoried, even when all generated keys were returned successfully.
    if errors and result['status'] == 'matched':
        result['status'] = 'partial'
    return dict(result, errors=errors, unset=sorted(unset),
                generated_keys=sorted(expected), stamp_ns=bridge.sample['stamp_ns'])
