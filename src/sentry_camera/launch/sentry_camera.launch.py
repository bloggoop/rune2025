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
    # recognition_config = os.path.join(
    #     get_package_share_directory('recognition_package'), 'config', 'recognition_params.yaml')
    # armor_config = os.path.join(
    #     get_package_share_directory('recognition_package'), 'config', 'armor_params.yaml')
    # pretreat_config = os.path.join(
    #     get_package_share_directory('recognition_package'), 'config', 'pretreat_params.yaml')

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

    sentry_camera = ComposableNodeContainer(
        name='sentry_camera',
        namespace='',
        package='sentry_camera',
        executable='HKCam_module',
        parameters=[],
        composable_node_descriptions=[
            ComposableNode(
                package='sentry_camera',
                plugin='CamNodeHK',
                name='sentry_camera',
                extra_arguments=[{'use_intra_process_comms': True}]),
        ],
        output='both',
    )

    return LaunchDescription([sentry_camera])
