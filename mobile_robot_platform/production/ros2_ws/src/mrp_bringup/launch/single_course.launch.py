"""Load a shared map and the installed Jazzy Nav2 navigation lifecycle group."""
import os
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushROSNamespace

from vehicle_core.course import PARAMS_NAME, require, verify_run
from vehicle_core.fleet import load_fleet
from vehicle_core.visual import observer_profile
from vehicle_core.nav_config import CONTROLLER_PACKAGES, PLANNER_PACKAGES, navigation_selection


def launch_course(context):
    require(os.environ.get('ROS_DISTRO') == 'jazzy', 'source the installed ROS 2 Jazzy environment')
    run = Path(LaunchConfiguration('run').perform(context)).resolve()
    fleet = (run / 'fleet.json').is_file()
    if fleet:
        cases = load_fleet(run)
    else:
        case = verify_run(run)
        require('fleet' not in case.settings, 'use fleet root')
        cases = {case.robot: case}
    pending = set(cases)
    actions = []
    for name, case in cases.items():
        folder = run / name if fleet else run
        actions.extend(instance(context, folder, case, pending, name == min(cases)))
    return actions


def instance(context, run, case, pending, leader):
    choice = navigation_selection(case.settings, case.model)
    for package in (PLANNER_PACKAGES[choice['planner']], CONTROLLER_PACKAGES[choice['controller']]):
        try:
            get_package_share_directory(package)
        except PackageNotFoundError as exc:
            raise RuntimeError(f'Selected Nav2 plugin package is absent from Jazzy: {package}') from exc
    nav_launch = Path(get_package_share_directory('nav2_bringup')) / 'launch' / 'navigation_launch.py'
    map_server = Node(
        package='nav2_map_server', executable='map_server', name='map_server', namespace='/',
        parameters=[{'use_sim_time': True, 'yaml_filename': str(case.assets['map_yaml']),
                     'topic_name': '/map', 'frame_id': 'map'}], output='screen')
    map_manager = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_shared_map',
        namespace='/', parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': ['map_server']}],
        output='screen')
    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(nav_launch)), launch_arguments={
            'namespace': case.robot, 'use_sim_time': 'True', 'autostart': 'True',
            'use_composition': 'False', 'use_respawn': 'False', 'params_file': str(run / PARAMS_NAME),
        }.items())
    end = LaunchConfiguration('series_end').perform(context)
    require(not end or 'fleet' not in case.settings,'series is for single-vehicle batches only')
    extra = ['--series-end',end] if end else []
    trial = Node(package='mrp_bringup', executable='single_trial', name='trial', output='screen',
                 arguments=['--run', str(run)]+extra, parameters=[{'use_sim_time': True}],
                 remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')])
    robot_group = GroupAction([PushROSNamespace(case.robot), nav, trial])
    def exited(event, context):
        pending.discard(case.robot)
        if event.returncode or not pending:
            return [EmitEvent(event=Shutdown(reason=f'{case.robot} exited ({event.returncode}); inspect trial evidence'))]
        return []

    finish = RegisterEventHandler(OnProcessExit(target_action=trial, on_exit=exited))
    actions = [finish, map_server, map_manager, robot_group] if leader else [finish, robot_group]
    selected = LaunchConfiguration('observe').perform(context)
    if IfCondition(LaunchConfiguration('rviz')).evaluate(context) and (
            selected in ('all', case.robot) or (leader and not selected)):
        profile = Path(get_package_share_directory('mrp_bringup')) / 'rviz' / 'single_course.rviz'
        observer = run / 'observer.rviz'
        observer.write_text(observer_profile(profile.read_text(), case))
        actions.append(Node(package='rviz2', executable='rviz2', name='observer', namespace=case.robot,
                            arguments=['-d', str(observer)], parameters=[{'use_sim_time': True}],
                            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')], output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('run', description='Prepared, unused run directory'),
                              DeclareLaunchArgument('rviz', default_value='true', description='Open read-only RViz'),
                              DeclareLaunchArgument('series_end', default_value=''),
                              DeclareLaunchArgument('observe', default_value='', description='Robot name, all, or first by default'),
                              OpaqueFunction(function=launch_course)])
