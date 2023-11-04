'''
Author: Vergissmeinnicht zjz0@outlook.com
Date: 2023-10-29 20:58:05
LastEditors: Vergissmeinnicht zjz0@outlook.com
LastEditTime: 2023-10-30 23:53:26
FilePath: /Sentry_AutoSystem/src/recognition_package/launch/recognition_node.track_node.launch.py
Description:

Copyright (c) 2023 by Zheng Junzhe, All Rights Reserved.
'''
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription

import launch
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

from launch_ros.actions import Node
# from launch.event_handlers import (OnExecutionComplete, OnProcessExit,
#                                 OnProcessIO, OnProcessStart, OnShutdown)
# from launch.substitutions import EnvironmentVariable

def generate_launch_description():
    recognition_config = os.path.join(
        get_package_share_directory('recognition_package'), 'config', 'recognition_params.yaml')
    armor_config = os.path.join(
        get_package_share_directory('recognition_package'), 'config', 'armor_params.yaml')
    pretreat_config = os.path.join(
        get_package_share_directory('recognition_package'), 'config', 'pretreat_params.yaml')
    serial_config = os.path.join(
        get_package_share_directory('rm_serial_driver'), 'config', 'serial_driver.yaml')
    # recognition_node = Node(
    #     package='recognition_package',
    #     executable='recognition_node',
    #     namespace='',
    #     output='screen',
    #     emulate_tty=True,
    #     parameters=[recognition_config, armor_config, pretreat_config],
    #     respawn=True,
    #     respawn_delay=5
    #
    # )

    sentry = ComposableNodeContainer(
        name='sentry_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='recognition_package',
                plugin='rm::RecognitionNode',
                name='recognition_node',
                # executable='recognition_module',
                parameters=[recognition_config, armor_config, pretreat_config],
                extra_arguments=[{'use_intra_process_comms': True}]),
            ComposableNode(
                package='sentry_camera',
                plugin='CamNodeHK',
                name='sentry_camera',
                # executable='HKCam_module',
                extra_arguments=[{'use_intra_process_comms': True}]),
            ComposableNode(
                package='track_package',
                plugin='rm::TrackNode',
                name='track_node',
                extra_arguments=[{'use_intra_process_comms': True}]),
            ComposableNode(
                package='rm_serial_driver',
                plugin='rm_serial_driver::RMSerialDriver',
                name='rm_serial_driver',
                parameters=[serial_config],
                extra_arguments=[{'use_intra_process_comms': True}]),
        ],
        output='both',
        respawn=True,  # 启用自动重启
        respawn_delay=1,  # 重新启动之前的延迟（以秒为单位）
    )

    return LaunchDescription([sentry])
