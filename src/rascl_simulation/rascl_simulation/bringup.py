"""Launch actions that both demos share: the simulated robot, its controller and RViz."""

from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import (
    Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def simulated_robot(rviz_config: str, task: Node, camera: bool = False, **physics) -> list:
    """Everything needed to run ``task``; it starts once the controller is active."""
    description = FindPackageShare('rascl_description')
    simulation = FindPackageShare('rascl_simulation')
    robot_description = {'robot_description': ParameterValue(Command([
        FindExecutable(name='xacro'), ' ',
        PathJoinSubstitution([description, 'urdf', 'rasclOnlyBaseShoulder.urdf']),
        ' hardware_plugin:=', LaunchConfiguration('hardware_plugin'),
        f' camera:={str(camera).lower()}',
    ]), value_type=str)}

    control = Node(
        package='controller_manager', executable='ros2_control_node',
        parameters=[robot_description,
                    PathJoinSubstitution([description, 'config', 'rascl_controllers.yaml'])])
    # The model is drawn from the converted angles, not from the motor angles.
    state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[robot_description, {'publish_frequency': 100.0}],
        remappings=[('joint_states', 'model_joint_states')])
    simulated_drives = Node(
        package='rascl_simulation', executable='physics_sim', output='screen',
        parameters=[{'camera': camera, **physics}])
    rviz = Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', PathJoinSubstitution([simulation, 'rviz', rviz_config])],
        condition=IfCondition(LaunchConfiguration('rviz')))
    spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_state_broadcaster', 'rascl_arm_controller'])
    return [
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        DeclareLaunchArgument(
            'hardware_plugin',
            default_value='joint_state_topic_hardware_interface/JointStateTopicSystem',
            description='Older installations: topic_based_ros2_control/TopicBasedSystem'),
        simulated_drives, control, state_publisher, rviz, spawner,
        RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=[task])),
    ]
