import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('drivers'), 'config', 'serial_config.yaml')

    serial_node = Node(
        package='drivers',
        executable='serial_bridge_node',
        name='serial_bridge',
        namespace='',
        output='screen',
        emulate_tty=True,
        parameters=[config],
        respawn=True,
        respawn_delay=1
    )

    return LaunchDescription([serial_node])
