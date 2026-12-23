"""Find, square up and sort three randomly placed cubes with the camera on the arm."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from rascl_simulation.bringup import simulated_robot


def generate_launch_description():
    seed = ParameterValue(LaunchConfiguration('seed'), value_type=int)
    detector = Node(package='rascl_vision', executable='cube_detector', output='screen')
    task = Node(package='rascl_simulation', executable='sort_cubes', output='screen')
    return LaunchDescription([
        DeclareLaunchArgument(
            'seed', default_value='20', description='Any number: another random layout'),
        detector,
        *simulated_robot('sort.rviz', task, camera=True, seed=seed),
    ])
