import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription

import launch
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

from launch_ros.actions import Node


def generate_launch_description():
    recognition_config = os.path.join(
        get_package_share_directory('recognition_package'), 'config', 'recognition_params.yaml')
    sub_pub_topic_name = os.path.join(
        get_package_share_directory('recognition_package'), 'config', 'sub_pub_topic_name.yaml')
    serial_driver_config = os.path.join(
        get_package_share_directory('rm_serial_driver'), 'config', 'serial_driver.yaml')

    sentry_auto_system = ComposableNodeContainer(
        name='sentry_auto_system_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='recognition_package',
                plugin='rm::RecognitionNode',
                name='RecognitionNode',
                parameters=[recognition_config, sub_pub_topic_name],
                extra_arguments=[{'use_intra_process_comms': True}]),
            ComposableNode(
                package='tracker_package',
                plugin='rm::TrackerNode',
                name='TrackerNode',
                extra_arguments=[{'use_intra_process_comms': True}]),
            ComposableNode(
                package='rm_serial_driver',
                plugin='rm_serial_driver::RMSerialDriver',
                name='RMSerialDriver',
                parameters=[serial_driver_config],
                extra_arguments=[{'use_intra_process_comms': True}]),
        ],
        output='both',
        respawn=True,
        respawn_delay=5
    )

    return LaunchDescription([sentry_auto_system])
