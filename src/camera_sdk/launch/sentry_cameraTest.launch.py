import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription

import launch
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

from launch_ros.actions import Node
from launch.actions import RegisterEventHandler
from launch.event_handlers import (OnExecutionComplete, OnProcessExit,
                                OnProcessIO, OnProcessStart, OnShutdown)
# from launch.substitutions import EnvironmentVariable

def generate_launch_description():
    camera_params_ = os.path.join(
        get_package_share_directory('camera_sdk'), 'config', 'camParams.yaml')
    camera_params2_ = os.path.join(
        get_package_share_directory('camera_sdk'), 'config', 'camParamsTest.yaml')
    hk_camera = ComposableNodeContainer(
        name='hk_camera',
        namespace='',
        package='camera_sdk',
        executable='HKCam_module',
        parameters=[camera_params_],
        composable_node_descriptions=[
            ComposableNode(
                package='camera_sdk',
                plugin='HKCam',
                name='hk_camera',
                extra_arguments=[{'use_intra_process_comms': True}]),
        ],
        output='both',
        respawn=True,  # 启用自动重启
        respawn_delay=1,  # 重新启动之前的延迟（以秒为单位）
    )
    hk_camera2 = ComposableNodeContainer(
        name='hk_camera',
        namespace='',
        package='camera_sdk',
        executable='HKCam_module',
        parameters=[camera_params2_],
        composable_node_descriptions=[
            ComposableNode(
                package='camera_sdk',
                plugin='HKCam',
                name='hk_camera',
                extra_arguments=[{'use_intra_process_comms': True}]),
        ],
        output='both',
        respawn=True,  # 启用自动重启
        respawn_delay=1,  # 重新启动之前的延迟（以秒为单位）
    )

    return LaunchDescription([hk_camera, hk_camera2])
