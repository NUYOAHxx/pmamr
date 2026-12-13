"""Load a shared map and the installed Jazzy Nav2 navigation lifecycle group."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushROSNamespace

from vehicle_core.course import PARAMS_NAME, require, verify_run


def launch_course(context):
    require(os.environ.get('ROS_DISTRO') == 'jazzy', 'source the installed ROS 2 Jazzy environment')
    run = Path(LaunchConfiguration('run').perform(context)).resolve()
    case = verify_run(run)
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
    trial = Node(package='mrp_bringup', executable='single_trial', name='trial', output='screen',
                 arguments=['--run', str(run)], parameters=[{'use_sim_time': True}],
                 remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')])
    robot_group = GroupAction([PushROSNamespace(case.robot), nav, trial])
    finish = RegisterEventHandler(OnProcessExit(target_action=trial, on_exit=[
        EmitEvent(event=Shutdown(reason='single trial process exited; inspect ros_trial.json and run evaluation')),
    ]))
    return [finish, map_server, map_manager, robot_group]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('run', description='Prepared, unused run directory'),
                              OpaqueFunction(function=launch_course)])
