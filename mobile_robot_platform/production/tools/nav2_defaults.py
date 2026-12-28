"""Observe omitted Nav2 parameters in isolated, inactive Jazzy nodes.

The full snapshot is solely the list of comparison keys. params.yaml, actually
loaded by ROS, contains only the plugin wiring below and monitor configuration.
Never classify an explicitly supplied value as a plugin default.
"""
import argparse
from copy import deepcopy
import json
import os
from pathlib import Path
import tempfile
from uuid import uuid4

from tools.check_studio_nav import generated
from vehicle_core.model import MODELS
from vehicle_core.nav_config import parameter_groups, parameter_yaml, point_strategies


def minimal(parameters):
    params = deepcopy(parameters)
    for section in ('planner_server', 'controller_server', 'velocity_smoother', 'local_costmap', 'global_costmap'):
        node = params[section]
        if section.endswith('costmap'):
            node = node[section]
        def wiring(data):
            out = {}
            for name, value in data.items():
                if isinstance(value, dict):
                    child = wiring(value)
                    if child:
                        out[name] = child
                elif name.endswith('plugins') or name in ('plugin', 'critics', 'observation_sources', 'topic', 'lattice_filepath'):
                    out[name] = value
            return out
        node['ros__parameters'] = wiring(node['ros__parameters']) or {'use_sim_time': False}
    return params


def main():
    import rclpy
    from tools.check_nav2_jazzy import configured
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID', '87') == '87':
        parser.error('choose a separate ROS domain')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    model = MODELS['differential']
    rclpy.init(args=[])
    try:
        with args.output.open('x') as out, tempfile.TemporaryDirectory() as root:
            for planner, controller in [('navfn','dwb'), ('smac2d','mppi'), ('smac','graceful'), ('lattice','rpp')]:
                ns = 'defaults_' + uuid4().hex[:8]
                s = next(s for s in point_strategies(model) if (s['planner'], s['controller']) == (planner, controller))
                case, full, _ = generated(model, s, ns)
                small = minimal(full)
                path = Path(root)/'params.yaml'
                path.write_text(parameter_yaml({ns: small}))
                (path.parent/'nav2.yaml').write_text(parameter_yaml(full))
                supplied = [n+'.'+k for n, fields in parameter_groups(small).items() for k in fields]
                with configured(path, '/'+ns, case, simulation=False) as (_, _, report):
                    if report.get('errors') or not report.get('observed'):
                        raise RuntimeError(str(report.get('errors')))
                    omitted = {k: v for k, v in report['observed'].items() if k not in supplied}
                    print(json.dumps(dict(planner=planner, controller=controller, supplied=supplied, defaults=omitted),
                                     allow_nan=False), file=out, flush=True)
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
