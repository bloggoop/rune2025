import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription

import launch
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

from launch_ros.actions import Node


def generate_launch_description():
    serial_bridge_config = os.path.join(
        get_package_share_directory('drivers'), 'config', 'serial_config.yaml')
    camera_params_ = os.path.join(
        get_package_share_directory('camera_sdk'), 'config', 'camParams.yaml')
    recognition_config = os.path.join(
        get_package_share_directory('recognition_package'), 'config', 'recognition_params.yaml')
    sub_pub_topic_name = os.path.join(
        get_package_share_directory('recognition_package'), 'config', 'sub_pub_topic_name.yaml')
    serial_driver_config = os.path.join(
        get_package_share_directory('rm_serial_driver'), 'config', 'serial_driver.yaml')
    filter_config = os.path.join(
        get_package_share_directory('tracker_package'), 'config', 'filter_params.yaml')

    sentry_auto_system = ComposableNodeContainer(
        name='sentry_auto_system_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            # ComposableNode(
            #     package='drivers',
            #     plugin='drivers::SerialBridge',
            #     name='serial_bridge',
            #     parameters=[serial_bridge_config],
            #     extra_arguments=[{'use_intra_process_comms': True}],
            #     ),
            ComposableNode(
                package='camera_sdk',
                plugin='rmCamera::RosCam',
                name='hk_camera',
                parameters=[camera_params_],
                extra_arguments=[{'use_intra_process_comms': True}]),
            # ComposableNode(
            #     package='recognition_package',
            #     plugin='rm::RecognitionNode',
            #     name='recognition_package',
            #     parameters=[recognition_config, sub_pub_topic_name],
            #     extra_arguments=[{'use_intra_process_comms': True}]),
            ComposableNode(
                package='apriltag_package',
                plugin='rm::AprilTagNode',
                name='apriltag_package',
                extra_arguments=[{'use_intra_process_comms': True}]),
            # ComposableNode(
            #     package='rm_serial_driver',
            #     plugin='rm_serial_driver::RMSerialDriver',
            #     name='rm_serial_driver',
            #     parameters=[serial_driver_config],
            #     extra_arguments=[{'use_intra_process_comms': True}]),
            # ComposableNode(
            #     package='test_package',
            #     plugin='TestNode',
            #     name='test_node',
            #     extra_arguments=[{'use_intra_process_comms': True}],
            #     ),
            # ComposableNode(
            #     package='tracker_package',
            #     plugin='rm::TrackerNode',
            #     name='tracker_package',
            #     parameters=[filter_config],
            #     extra_arguments=[{'use_intra_process_comms': True}]),
            # ComposableNode(
            #     package='fire_control_package',
            #     plugin='rm::FireControlNode',
            #     name='fire_control_package',
            #     extra_arguments=[{'use_intra_process_comms': True}]),
        ],
        output='both',
        # on_exit=launch.actions.Shutdown(),
        # respawn=True,
        # respawn_delay=5,
    )

    return LaunchDescription([sentry_auto_system])
