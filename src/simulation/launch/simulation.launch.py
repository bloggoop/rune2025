import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription

import launch
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

from launch_ros.actions import Node

def generate_launch_description():
    simulation = ComposableNodeContainer(
        name='simulation',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='simulation',
                plugin='rm::sim::SimModel',
                name='Sim',
                extra_arguments=[{'use_intra_process_comms': False}]
                )
        ],
        output='both',
        ros_arguments=['--log-level', 'info'],
        on_exit=launch.actions.Shutdown()
    )

    return LaunchDescription([simulation])