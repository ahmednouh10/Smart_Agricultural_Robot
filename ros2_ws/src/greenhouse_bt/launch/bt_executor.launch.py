"""bt_executor (new file, nothing existing is changed). Not part of real.launch.py in Phase 2."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('greenhouse_bt'), 'config', 'bt_executor.yaml')
    return LaunchDescription([
        Node(package='greenhouse_bt', executable='bt_executor', name='bt_executor', output='screen', parameters=[cfg]),
    ])
