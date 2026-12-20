"""The demo of warehouse.launch.py (same arguments) with the world and the system of the assembly cell."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    path = os.path.join(get_package_share_directory('ros2dss_planner_gazebo'), 'launch', 'warehouse.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false', description='Gazebo without its window'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments={
            'world': 'assembly_cell', 'headless': LaunchConfiguration('headless')}.items()),
    ])
