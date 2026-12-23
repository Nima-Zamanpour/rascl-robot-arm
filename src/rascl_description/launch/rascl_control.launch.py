from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.substitutions import (
    Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [
                    FindPackageShare("rascl_description"),
                    "urdf",
                    "rasclOnlyBaseShoulder.urdf",
                ]
            ),
            " use_fake_hardware:=", LaunchConfiguration("use_fake_hardware"),
            " adapter:=", LaunchConfiguration("adapter"),
        ]
    )
    robot_description = {"robot_description": robot_description_content}

    robot_controllers = PathJoinSubstitution(
        [
            FindPackageShare("rascl_description"),
            "config",
            "rascl_controllers.yaml",
        ]
    )

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, robot_controllers],
        output="both",
    )

    robot_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[robot_description],
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    rascl_arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["rascl_arm_controller", "-c", "/controller_manager"],
    )

    # Delay spawner after control_node to ensure manager is up
    delay_jsb_spawner = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=control_node,
            on_start=[joint_state_broadcaster_spawner],
        )
    )

    delay_arm_controller_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[rascl_arm_controller_spawner],
        )
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "adapter", default_value="enp2s0",
                description="Network interface connected to the EtherCAT drives"),
            DeclareLaunchArgument(
                "use_fake_hardware", default_value="false",
                description="Echo commands as states instead of using the robot"),
            robot_state_pub_node,
            control_node,
            delay_jsb_spawner,
            delay_arm_controller_spawner,
        ]
    )
