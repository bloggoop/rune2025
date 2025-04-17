import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription

import launch
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

from launch_ros.actions import Node


def generate_launch_description():
# ---------------------------------------- autoaim config ---------------------------------------- #
    serial_bridge_config = os.path.join(
        get_package_share_directory('drivers'), 'config', 'serial_config.yaml')
    information_config = os.path.join(
        get_package_share_directory('information_package'), 'config', 'transform_params.yaml')
    information_camera_config = os.path.join(
        get_package_share_directory('information_package'), 'config', 'camera_params.yaml')
    camera_params_ = os.path.join(
        get_package_share_directory('ros_camera'), 'config', 'front.yaml')
    recognition_config = os.path.join(
        get_package_share_directory('recognition_package'), 'config', 'recognition_params.yaml')
    reco_sub_pub_topic_name = os.path.join(
        get_package_share_directory('recognition_package'), 'config', 'sub_pub_topic_name.yaml')
    filter_config = os.path.join(
        get_package_share_directory('tracker'), 'config', 'filter_params.yaml')
    tracker_topic_name = os.path.join(
        get_package_share_directory('tracker'), 'config', 'sub_pub_topic_name.yaml')
    fire_control_config = os.path.join(
        get_package_share_directory('fire_control_package'), 'config', 'fire_params.yaml')
    
# ------------------------------------------ rune config ----------------------------------------- #
    # 比赛使用参数
    rune_reco_config = os.path.join(
        get_package_share_directory('rune'),
        'config',
        'reco_config.yaml'
    )
    # 家里测试使用参数
    rune_reco_hometest_config = os.path.join(
        get_package_share_directory('rune'),
        'config',
        'reco_home_test.yaml'
    )
    rune_control_config = os.path.join(
        get_package_share_directory('rune'),
        'config',
        'control_node.yaml'
    )
    rune_tracker_config = os.path.join(
        get_package_share_directory('rune'),
        'config',
        'tracker_node.yaml' 
    )

    #大符参数
    openvino_config = os.path.join(
        get_package_share_directory('rune'),
        'config',
        'OpenVINO_rune.yaml'
    )

# ---------------------------------------- ComposableNode ---------------------------------------- #
    sentry_auto_system = ComposableNodeContainer(
        name='sentry_auto_system_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            # ComposableNode(
            #     package='fire_control_package',
            #     plugin='rm::FireControlNode',
            #     name='fire_control_package',
            #     parameters=[fire_control_config],
            #     extra_arguments=[{'use_intra_process_comms': True}]
            #     ),

            # ComposableNode(
            #     package='bag_recorder',
            #     plugin='rm::BagRecorder',
            #     name='bag_recorder',
            #     extra_arguments=[{'use_intra_process_comms': True}]
            #     ),
            
            # ComposableNode(
            #     package='transform',
            #     plugin='rm::transform::Coordinate',
            #     name='coordinate',
            #     extra_arguments=[{'use_intra_process_comms': True}]
            #     ),
            
            # ComposableNode(
            #     package='rune',
            #     plugin='rune::TransformNode',
            #     name='transform_node',
            #     namespace='rune',
            #     extra_arguments=[{'use_intra_process_comms': True}]
            #     ),
            
            # ComposableNode(
            #     package='ros_camera',
            #     plugin='rmCamera::CameraNode',
            #     name='camera_node',
            #     parameters=[camera_params_],
            #     extra_arguments=[{'use_intra_process_comms': True}]
            #     ),

            # ComposableNode(
            #     package='information_package',
            #     plugin='rm::InformationNode',
            #     name='information_package',
            #     parameters=[information_config, information_camera_config],
            #     extra_arguments=[{'use_intra_process_comms': True}]
            #     ),
            
            # ComposableNode(
            #     package='drivers',
            #     plugin='drivers::SerialBridge',
            #     name='serial_bridge',
            #     parameters=[serial_bridge_config],
            #     extra_arguments=[{'use_intra_process_comms': True}],
            #     ),
            
            # ComposableNode(
            #     package='recognition_package',
            #     plugin='rm::RecognitionNode',
            #     name='recognition_package',
            #     parameters=[recognition_config, reco_sub_pub_topic_name],
            #     extra_arguments=[{'use_intra_process_comms': True}]
            #     ),
            ComposableNode(
              package = 'rune',
              plugin = 'rune::TestNode',
              name = 'TestNode',
              namespace = 'rune',
              extra_arguments=[{'use_intra_process_comms': True}]
            ),
            
            ComposableNode(
              package = 'rune',
              plugin = 'rune::OpenVINO_node',
              name = 'OpenVINO_node',
              namespace = 'rune',
              parameters = [openvino_config],
              extra_arguments=[{'use_intra_process_comms': True}]
            ),

            

            # ComposableNode(
            #     package='rune',
            #     plugin='rune::RecognitionNode',
            #     name='recognition_node',
            #     namespace='rune',
            #     parameters=[rune_reco_config],
            #     extra_arguments=[{'use_intra_process_comms': True}]
            #     ),
            
            # ComposableNode(
            #     package='tracker',
            #     plugin='rm::tracker::CV_Model',
            #     name='CV_Model',
            #     parameters=[filter_config, tracker_topic_name],
            #     extra_arguments=[{'use_intra_process_comms': True}]
            #     ),
            # ComposableNode(
            #     package='tracker',
            #     plugin='rm::tracker::NormalSpinning_Model',
            #     name='NormalSpinning_Model',
            #     parameters=[filter_config, tracker_topic_name],
            #     extra_arguments=[{'use_intra_process_comms': True}]
            #     ),
            # ComposableNode(
            #     package='tracker',
            #     plugin='rm::tracker::BalanceSpinning_Model',
            #     name='BalanceSpinning_Model',
            #     parameters=[filter_config, tracker_topic_name],
            #     extra_arguments=[{'use_intra_process_comms': True}]
            #     ),
            # ComposableNode(
            #     package='tracker',
            #     plugin='rm::tracker::OutpostSpinning_Model',
            #     name='OutpostSpinning_Model',
            #     parameters=[filter_config, tracker_topic_name],
            #     extra_arguments=[{'use_intra_process_comms': True}]
            #     ),
            
            # ComposableNode(
            #     package='rune',
            #     plugin='rune::TrackerNode',
            #     name='tracker_node',
            #     namespace='rune',
            #     parameters=[rune_tracker_config],
            #     extra_arguments=[{'use_intra_process_comms': True}]
            #     ),

            # ComposableNode(
            #     package='rune',
            #     plugin='rune::PredictionNode',
            #     name='prediction_node',
            #     namespace='rune',
            #     extra_arguments=[{'use_intra_process_comms': True}]
            #     )
        ],
        output='both',
        on_exit=launch.actions.Shutdown(),
        # respawn=True,
        # respawn_delay=5,
    )

    return LaunchDescription([sentry_auto_system])
