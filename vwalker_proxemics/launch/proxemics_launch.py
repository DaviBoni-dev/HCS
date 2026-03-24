from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from pathlib import Path

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='vwalker_proxemics',
            executable='proxemics',
            name='proxemics',
            output='screen'
        )
    ]) 