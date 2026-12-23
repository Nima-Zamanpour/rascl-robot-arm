"""Stack three cubes in RViz: real task node and controllers, simulated motors."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import (
    Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    description = FindPackageShare('rascl_description')
    simulation = FindPackageShare('rascl_simulation')
    robot_description = {'robot_description': ParameterValue(Command([
        FindExecutable(name='xacro'), ' ',
        PathJoinSubstitution([description, 'urdf', 'rasclOnlyBaseShoulder.urdf']),
        ' hardware_plugin:=mock_components/GenericSystem',
    ]), value_type=str)}

    control = Node(
        package='controller_manager', executable='ros2_control_node',
        parameters=[robot_description,
                    PathJoinSubstitution([description, 'config', 'rascl_controllers.yaml'])])
    # The model is drawn from the converted angles, not from the motor angles.
    state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[robot_description], remappings=[('joint_states', 'model_joint_states')])
    viewer = Node(package='rascl_simulation', executable='sim_viewer', output='screen')
    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', PathJoinSubstitution([simulation, 'rviz', 'demo.rviz'])],
        condition=IfCondition(LaunchConfiguration('rviz')))
    spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_state_broadcaster', 'rascl_arm_controller'])
    task = Node(
        package='rascl_wp3_ss26_group2', executable='wp3_tsk1', name='wp3_tsk1', output='screen',
        parameters=[{'trajectory_file': PathJoinSubstitution(
            [simulation, 'data', 'sim_task1_trajectory.csv'])}])

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        control, state_publisher, viewer, rviz, spawner,
        RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=[task])),
    ])
