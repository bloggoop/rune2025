import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription

import launch
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

from launch_ros.actions import Node

sys.path.append(os.path.dirname(__file__))
from composable_node import *

def generate_launch_description():
    gimbal2camera = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='gimbal_to_camera',
        arguments=['--frame-id', 'gimbal_frame', '--child-frame-id', 'camera_frame',
                   '--x', '0.08', '--y', '0.0', '--z', '-0.05387',
                   '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0']
    )
    gimbal2VT = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='gimbal_to_VT',
        arguments=['--frame-id', 'gimbal_frame', '--child-frame-id', 'VT_frame',
                   '--x', '0.151', '--y', '0.0', '--z', '0.051',
                   '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0']
    )

    base2gimbal_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_gimbal_odom',
        arguments=['--frame-id', 'base_frame', '--child-frame-id', 'gimbal_odom_frame',
                   '--x', '0.0', '--y', '0.0', '--z', '0.05',
                   '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0']
    )

    sentry_auto_system_node = [
        fire_control_node,
        # bag_recorder,
        # coordinate,
        # ba_solver,
        # camera_frame,
        # information_node,
        # serial_bridge,
        # recognition_node,
        # rune_node,
        # CV_Model_node,
        # NormalSpinning_Model_node,
        # NormalSpinning_Model_pekf_node,
        # OutpostSpin_Model_node,
        # test_node,
        # rune_OpenVINO_node,
        # rune_recognition_node,
        # rune_tracker_node,
        # rune_prediction_node,
        simulation_node,
        # visualization_node,
    ]

    sentry_feel_system_node = [
        left_recognition,
        right_recognition,
        back_recognition,
        HIK_Right,
        HIK_Left,
        HIK_Back,    
    ]

    sentry_auto_system = ComposableNodeContainer(
        name='sentry_auto_system_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions = sentry_auto_system_node,
        output='both',
        on_exit=launch.actions.Shutdown(),
    )

    sentry_feel_system = ComposableNodeContainer(
        name='sentry_feel_system_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions = sentry_feel_system_node,
        output='both',
        on_exit=launch.actions.Shutdown(),
    )

    return LaunchDescription([gimbal2camera, gimbal2VT, base2gimbal_odom, sentry_auto_system])
