"""Stack three cubes in RViz: real task node and controllers, simulated physics."""

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from rascl_simulation.bringup import simulated_robot


def generate_launch_description():
    trajectory = PathJoinSubstitution(
        [FindPackageShare('rascl_simulation'), 'data', 'sim_task1_trajectory.csv'])
    task = Node(
        package='rascl_wp3_ss26_group2', executable='wp3_tsk1', name='wp3_tsk1', output='screen',
        parameters=[{'trajectory_file': trajectory}])
    return LaunchDescription(simulated_robot('demo.rviz', task))
