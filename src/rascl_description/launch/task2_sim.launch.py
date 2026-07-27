from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, EnvironmentVariable, FindExecutable
from launch_ros.actions import Node


def generate_launch_description():
    description_share = Path(get_package_share_directory('rascl_description'))
    ros_gz_share = Path(get_package_share_directory('ros_gz_sim'))

    world = description_share / 'worlds' / 'task2.world.sdf'
    simulation_urdf = description_share / 'urdf' / 'rascl_sim.urdf.xacro'
    gazebo_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[
            str(description_share.parent),
            ':',
            EnvironmentVariable('GZ_SIM_RESOURCE_PATH', default_value=''),
        ],
    )
    robot_description = {
        'robot_description': Command([
            FindExecutable(name='xacro'),
            ' ',
            str(simulation_urdf),
        ])
    }

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(ros_gz_share / 'launch' / 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {world}'}.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[robot_description],
        output='screen',
    )

    spawn_robot = TimerAction(
        period=2.0,
        actions=[
            Node(
                package='ros_gz_sim',
                executable='create',
                arguments=[
                    '-name', 'rascl',
                    '-topic', 'robot_description',
                    '-x', '0.0',
                    '-y', '0.0',
                    '-z', '0.02',
                ],
                output='screen',
            ),
        ],
    )

    spawn_controllers = TimerAction(
        period=7.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=[
                    'joint_state_broadcaster',
                    '--controller-manager',
                    '/controller_manager',
                ],
                output='screen',
            ),
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=[
                    'rascl_arm_controller',
                    '--controller-manager',
                    '/controller_manager',
                ],
                output='screen',
            ),
        ],
    )

    return LaunchDescription([
        gazebo_resource_path,
        gazebo,
        robot_state_publisher,
        spawn_robot,
        spawn_controllers,
    ])
