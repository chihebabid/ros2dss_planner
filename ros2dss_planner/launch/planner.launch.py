"""Starts the node of every robot of a system file, and the coordinator."""
import os

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def flatten(value, prefix=''):
    if not isinstance(value, dict):
        return {prefix: value}
    result = {}
    for key, item in value.items():
        result.update(flatten(item, f'{prefix}.{key}' if prefix else str(key)))
    return result


def nodes(context):
    system_file = os.path.abspath(LaunchConfiguration('system').perform(context))
    with open(system_file) as f:
        system = yaml.safe_load(f)
    result = []

    tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    def flag(argument):
        return LaunchConfiguration(argument).perform(context).lower() in ('true', '1')

    for name, robot in system['robots'].items():
        robot = dict(robot)
        # The models are given relatively to the system file
        robot['model_file'] = os.path.join(os.path.dirname(system_file), robot.pop('model'))
        robot['time_scale'] = float(LaunchConfiguration('time_scale').perform(context))
        navigation = robot.pop('navigation', None)
        if navigation:
            # Its transitions are performed by Nav2, through ros2dss_planner_nav2
            for transition in navigation['transitions']:
                robot.setdefault('transitions', {}).setdefault(transition, {}).setdefault('action', 'navigate')
            result.append(Node(package='ros2dss_planner_nav2', executable='nav2_performer', namespace=name,
                               remappings=tf,  # As nav2_bringup does in a namespace
                               parameters=[flatten(navigation), {'use_sim_time': flag('use_sim_time')}], output='screen'))
            if flag('fake_navigation'):
                first = next(iter(navigation['poses'].values()))
                result.append(Node(package='ros2dss_planner_nav2', executable='fake_navigation', namespace=name,
                                   remappings=tf,
                                   parameters=[{'initial_pose': [float(x) for x in first]}], output='screen'))
        result.append(Node(package='ros2dss_planner', executable='robot_node', namespace=name,
                           parameters=[flatten(robot), {'use_sim_time': flag('use_sim_time')}], output='screen'))
    coordinator = {'robots': list(system['robots']), **(system.get('coordinator') or {})}
    result.append(Node(package='ros2dss_planner', executable='coordinator_node',
                       parameters=[coordinator, {'use_sim_time': flag('use_sim_time')}], output='screen'))
    return result


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('system', description='YAML file describing the robots'),
        DeclareLaunchArgument('time_scale', default_value='1.0',
                              description='Scale of the durations of the simulated transitions'),
        DeclareLaunchArgument('use_sim_time', default_value='false', description='Durations measured with the clock of the simulator'),
        DeclareLaunchArgument('fake_navigation', default_value='false',
                              description='Replaces Nav2 by straight moves, each robot starting at the first of its poses'),
        OpaqueFunction(function=nodes),
    ])
