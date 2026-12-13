import json
import sys
import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def remove_params(context, path):
    path.unlink(missing_ok=True)


def setup(context):
    if LaunchConfiguration("historical_fixture").perform(context) != "true":
        raise RuntimeError("Use ros/carter_baseline.sh nav for the official Small Warehouse map and RViz. "
                           "The old nine-point scene requires historical_fixture:=true.")
    root = Path(LaunchConfiguration("root").perform(context)).resolve()
    model = LaunchConfiguration("model").perform(context)
    sys.path.insert(0, str(root))
    from core.config import load_manifest
    cfg = load_manifest(f"config/warehouse_01/{model}.json", root=root)
    vehicle, limits = cfg.vehicle, cfg.limits
    share = Path(get_package_share_directory("mrp_nav"))
    params = yaml.safe_load((share / "config/nav2.yaml").read_text())
    params["map_server"]["ros__parameters"]["yaml_filename"] = str(cfg.scene.map_yaml)
    for name in ("local_costmap", "global_costmap"):
        cost = params[name][name]["ros__parameters"]
        cost["footprint"] = json.dumps(vehicle.footprint(navigation=True))
        cost["use_sim_time"] = True
    ctrl = params["controller_server"]["ros__parameters"]["FollowPath"]
    omni = vehicle.drive != "diff"
    ctrl.update(motion_model="Omni" if omni else "DiffDrive",
                vx_max=limits.forward_mps, vx_min=-limits.reverse_mps,
                vy_max=limits.lateral_mps if omni else 0.0,
                wz_max=limits.yaw_radps, ax_max=limits.accel_mps2,
                ax_min=-limits.accel_mps2, ay_max=limits.accel_mps2)
    if omni:
        ctrl["critics"].remove("PreferForwardCritic")
        params["planner_server"]["ros__parameters"]["GridBased"] = dict(
            plugin="nav2_smac_planner::SmacPlanner2D", tolerance=0.05,
            allow_unknown=False, max_planning_time=4.0)
    servers = dict(map_server="nav2_map_server", planner_server="nav2_planner",
                   controller_server="nav2_controller", behavior_server="nav2_behaviors",
                   bt_navigator="nav2_bt_navigator")
    for name in servers:
        params[name]["ros__parameters"]["use_sim_time"] = True
    with tempfile.NamedTemporaryFile(mode="w", suffix=".yaml", delete=False) as stream:
        # Expand shared YAML mappings before passing them to rcl_yaml_param_parser.
        yaml.safe_dump(json.loads(json.dumps(params)), stream)
    params_path = Path(stream.name)
    cleanup = RegisterEventHandler(OnShutdown(on_shutdown=[
        OpaqueFunction(function=remove_params, kwargs={"path": params_path}),
    ]))
    common = dict(output="screen", on_exit=Shutdown(reason="Navigation process exited"))
    actions = [cleanup, Node(package="mrp_nav", executable="bridge.py",
                             arguments=[str(root), model], **common)]
    for name, package in servers.items():
        actions.append(Node(package=package, executable=name, name=name,
                            parameters=[str(params_path)], **common))
    actions.append(Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                        name="navigation_lifecycle", parameters=[dict(
                            use_sim_time=True, autostart=True, node_names=list(servers))], **common))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("root"),
        DeclareLaunchArgument("historical_fixture", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("model", default_value="diff",
                              choices=["diff", "carter", "mecanum", "omni4", "dual_steer"]),
        OpaqueFunction(function=setup)])
