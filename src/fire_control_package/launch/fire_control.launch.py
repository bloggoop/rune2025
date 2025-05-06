import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription

import launch
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

from launch_ros.actions import Node

def generate_launch_description():
    fire_control_config = os.path.join(
        get_package_share_directory('fire_control_package'), 'config', 'fire_params.yaml')

    fire_control = ComposableNodeContainer(
        name='fire_control_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='fire_control_package',
                plugin='rm::FireControlNode',
                name='fire_control_package',
                parameters=[fire_control_config],
                extra_arguments=[{'use_intra_process_comms': True}]
                ),
        ],
        output='both',
        on_exit=launch.actions.Shutdown(),
    )

    return LaunchDescription([fire_control])