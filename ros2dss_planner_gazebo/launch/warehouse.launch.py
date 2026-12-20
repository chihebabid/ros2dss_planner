"""Gazebo with two robots, their Nav2, and the planner with examples/<world>/system_nav2.yaml."""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            Shutdown)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SHARE = get_package_share_directory('ros2dss_planner_gazebo')

# Where each robot starts: the pose of its initial marking in the system file
WORLDS = {
    'warehouse': {
        'carrier': {'X': '0.0', 'Y': '0.0', 'COLOR': '0.1 0.3 0.9'},
        'courier': {'X': '6.0', 'Y': '4.0', 'COLOR': '0.9 0.3 0.1'},
    },
    'assembly_cell': {
        'supplier': {'X': '3.0', 'Y': '-1.6', 'COLOR': '0.10 0.36 0.85'},
        'shipper': {'X': '-3.0', 'Y': '1.6', 'COLOR': '0.0 0.62 0.48'},
    },
}
NAV2 = {
    'nav2_map_server': 'map_server',
    'nav2_amcl': 'amcl',
    'nav2_planner': 'planner_server',
    'nav2_controller': 'controller_server',
    'nav2_behaviors': 'behavior_server',
    'nav2_bt_navigator': 'bt_navigator',
    'nav2_lifecycle_manager': 'lifecycle_manager',
}


def filled(directory, world, file, robot, values):
    """Copies a file of the package for a robot, with its values, and returns the path of the copy."""
    with open(os.path.join(SHARE, file)) as f:
        text = f.read()
    for key, value in {'ROBOT': robot, 'MAP': os.path.join(SHARE, 'maps', f'{world}.yaml'), **values}.items():
        text = text.replace(f'@{key}@', value)
    path = os.path.join(directory, f'{robot}_{os.path.basename(file)}')
    with open(path, 'w') as f:
        f.write(text)
    return path


def robots(context):
    world = LaunchConfiguration('world').perform(context)
    directory = tempfile.mkdtemp(prefix='ros2dss_planner_gazebo_')
    result = []
    for robot, values in WORLDS[world].items():
        result.append(Node(package='ros_gz_sim', executable='create', name='create', namespace=robot, output='screen',
                           arguments=['-world', world, '-file', filled(directory, world, 'models/robot.sdf', robot, values),
                                      '-name', robot, '-x', values['X'], '-y', values['Y'], '-z', '0.005']))
        result.append(Node(package='ros_gz_bridge', executable='parameter_bridge', name='bridge', namespace=robot,
                           parameters=[{'config_file': filled(directory, world, 'config/bridge.yaml', robot, values)}],
                           output='screen'))
        config = filled(directory, world, 'config/nav2.yaml', robot, values)
        for package, executable in NAV2.items():
            result.append(Node(package=package, executable=executable, name=executable, namespace=robot,
                               remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')], parameters=[config],
                               output='screen'))
    if world == 'assembly_cell':
        result.append(Node(package='ros2dss_planner_gazebo', executable='assembly_cell_scene.py', output='screen'))
    return result


def generate_launch_description():
    planner = get_package_share_directory('ros2dss_planner')
    name = LaunchConfiguration('world')
    world = [SHARE, '/worlds/', name, '.sdf']
    headless = LaunchConfiguration('headless')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='warehouse', choices=list(WORLDS)),
        DeclareLaunchArgument('headless', default_value='false', description='Gazebo without its window'),
        DeclareLaunchArgument('system', default_value=[planner, '/examples/', name, '/system_nav2.yaml'],
                              description='YAML file describing the robots'),
        ExecuteProcess(cmd=['gz', 'sim', '-r', world], output='screen', on_exit=Shutdown(),
                       condition=UnlessCondition(headless)),
        ExecuteProcess(cmd=['gz', 'sim', '-r', '-s', '--headless-rendering', world], output='screen', on_exit=Shutdown(),
                       condition=IfCondition(headless)),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge', output='screen',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
        OpaqueFunction(function=robots),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(planner, 'launch', 'planner.launch.py')),
            launch_arguments={'system': LaunchConfiguration('system'), 'use_sim_time': 'true'}.items()),
    ])
