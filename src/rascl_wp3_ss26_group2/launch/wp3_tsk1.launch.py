from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def generate_launch_description():
    share = Path(get_package_share_directory('rascl_wp3_ss26_group2'))
    return LaunchDescription([
        Node(
            package='rascl_wp3_ss26_group2',
            executable='wp3_tsk1',
            name='wp3_tsk1',
            parameters=[str(share / 'config' / 'wp3.yaml')],
            output='screen',
        ),
    ])
