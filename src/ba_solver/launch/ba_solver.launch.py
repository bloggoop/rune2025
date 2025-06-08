import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription

import launch
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

def generate_launch_description():
    ba_solver = ComposableNodeContainer(
        name='ba_solver_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='ba_solver',
                plugin='rm::basolver::BaSolver',
                name='ba_solver',
                parameters=[],
                extra_arguments=[{'use_intra_process_comms': True}]
            ),
        ],
        output='both',
        on_exit=launch.actions.Shutdown(),
    )

    return LaunchDescription([ba_solver])