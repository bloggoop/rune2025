import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription

import launch
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

from launch_ros.actions import Node


sys.path.append(os.path.dirname(__file__))
from params import *

fire_control_node = ComposableNode(
    package='fire_control_package',
    plugin='rm::FireControlNode',
    name='fire_control_package',
    parameters=[fire_control_config, bullet_solve_config],
    extra_arguments=[{'use_intra_process_comms': False}]
)

bag_recorder = ComposableNode(
    package='bag_recorder',
    plugin='rm::BagRecorder',
    name='bag_recorder',
    extra_arguments=[{'use_intra_process_comms': False}]
)

coordinate = ComposableNode(
    package='transform',
    plugin='rm::transform::Coordinate',
    name='coordinate',
    parameters=[transform_topic_name],
    extra_arguments=[{'use_intra_process_comms': False}]
)


ba_solver = ComposableNode(
    package='ba_solver',
    plugin='rm::basolver::BaSolver',
    name='ba_solver',
    parameters=[],
    extra_arguments=[{'use_intra_process_comms': True}]
)

camera_frame = ComposableNode(
    package='ros_camera',
    plugin='rmCamera::CameraNode',
    name='camera_frame',
    parameters=[camera_params_],
    extra_arguments=[{'use_intra_process_comms': True}]
)

# camera_frame = ComposableNode(
#     package='camera_bridge',
#     plugin='CameraBridge::HIK',
#     name='camera_frame',
#     parameters=[HIK_Main_config],
#     extra_arguments=[{'use_intra_process_comms': False}]
# )

information_node = ComposableNode(
    package='information_package',
    plugin='rm::InformationNode',
    name='information_package',
    parameters=[information_camera_config],
    extra_arguments=[{'use_intra_process_comms': False}]
)

serial_bridge = ComposableNode(
    package='drivers',
    plugin='drivers::SerialBridge',
    name='serial_bridge',
    parameters=[serial_bridge_config],
    extra_arguments=[{'use_intra_process_comms': False}],
)

recognition_node = ComposableNode(
    package='recognition_package',
    plugin='rm::RecognitionNode',
    name='recognition_package',
    parameters=[HIK_Main_Recognition_config, recognition_config, reco_sub_pub_topic_name],
    extra_arguments=[{'use_intra_process_comms': True}]
)

# rune_node = ComposableNode(
#     package='rune',
#     plugin='rune::TransformNode',
#     name='transform_node',
#     namespace='rune',
#     extra_arguments=[{'use_intra_process_comms': False}]
# )

CV_Model_node = ComposableNode(
    package='tracker',
    plugin='rm::tracker::CV_Model',
    name='CV_Model',
    parameters=[filter_config, cv_model_tracker_topic_name],
    extra_arguments=[{'use_intra_process_comms': False}]
)

NormalSpinning_Model_node = ComposableNode(
    package='tracker',
    plugin='rm::tracker::NormalSpinning_Model',
    name='NormalSpinning_Model',
    parameters=[filter_config, normal_spinning_model_tracker_topic_name],
    extra_arguments=[{'use_intra_process_comms': True}]
)

NormalSpinning_Model_pekf_node = ComposableNode(
    package='tracker',
    plugin='rm::tracker::NormalSpinning_Model_pekf',
    name='NormalSpinning_Model_pekf',
    parameters=[filter_config, normal_spinning_model_pekf_tracker_topic_name],
    extra_arguments=[{'use_intra_process_comms': False}]
)

OutpostSpin_Model_node = ComposableNode(
    package='tracker',
    plugin='rm::tracker::OutpostSpin_Model',
    name='OutpostSpin_Model',
    parameters=[filter_config, outpost_spin_model_tracker_topic_name],
    extra_arguments=[{'use_intra_process_comms': False}]
)

# test_node = ComposableNode(
#     package = 'rune',
#     plugin = 'rune::TestNode',
#     name = 'TestNode',
#     namespace = 'rune',
#     extra_arguments=[{'use_intra_process_comms': True}]
# )

# rune_OpenVINO_node = ComposableNode(
#     package = 'rune',
#     plugin = 'rune::OpenVINO_node',
#     name = 'OpenVINO_node',
#     namespace = 'rune',
#     parameters = [openvino_config],
#     extra_arguments=[{'use_intra_process_comms': True}]
# )

# rune_recognition_node = ComposableNode(
#     package='rune',
#     plugin='rune::RecognitionNode',
#     name='recognition_node',
#     namespace='rune',
#     parameters=[rune_reco_config],
#     extra_arguments=[{'use_intra_process_comms': True}]
# )

# rune_tracker_node = ComposableNode(
#     package='rune',
#     plugin='rune::TrackerNode',
#     name='tracker_node',
#     namespace='rune',
#     parameters=[rune_tracker_config],
#     extra_arguments=[{'use_intra_process_comms': True}]
# )

# rune_prediction_node = ComposableNode(
#     package='rune',
#     plugin='rune::PredictionNode',
#     name='prediction_node',
#     namespace='rune',
#     parameters=[rune_predict_config],
#     extra_arguments=[{'use_intra_process_comms': True}]
# )

left_recognition = ComposableNode(
    package='recognition_package',
    plugin='rm::RecognitionNode',
    name='left_recognition',
    parameters=[HIK_feel_rec_config, HIK_Left_Recognition_config, recognition_config, reco_sub_pub_topic_name],
    extra_arguments=[{'use_intra_process_comms': True}]
),

right_recognition = ComposableNode(
    package='recognition_package',
    plugin='rm::RecognitionNode',
    name='right_recognition',
    parameters=[HIK_feel_rec_config, HIK_Right_Recognition_config, recognition_config, reco_sub_pub_topic_name],
    extra_arguments=[{'use_intra_process_comms': True}]
),

back_recognition = ComposableNode(
    package='recognition_package',
    plugin='rm::RecognitionNode',
    name='back_recognition',
    parameters=[HIK_feel_rec_config, HIK_Back_Recognition_config, recognition_config, reco_sub_pub_topic_name],
    extra_arguments=[{'use_intra_process_comms': True}]
)

HIK_Right = ComposableNode(
    package='camera_bridge',
    plugin='CameraBridge::HIK',
    name='HIK_Right',
    parameters=[HIL_feel_config, HIK_Right_config],
    extra_arguments=[{'use_intra_process_comms': True}]
)

HIK_Left = ComposableNode(
    package='camera_bridge',
    plugin='CameraBridge::HIK',
    name='HIK_Left',
    parameters=[HIL_feel_config, HIK_Left_config],
    extra_arguments=[{'use_intra_process_comms': True}]
)

HIK_Back = ComposableNode(
    package='camera_bridge',
    plugin='CameraBridge::HIK',
    name='HIK_Back',
    parameters=[HIL_feel_config, HIK_Back_config],
    extra_arguments=[{'use_intra_process_comms': True}]
)

simulation_node = ComposableNode(
    package='simulation',
    plugin='rm::sim::SimModel',
    name='Sim',
    extra_arguments=[{'use_intra_process_comms': False}]
)

visualization_node = ComposableNode(
    package='visualization',
    plugin='rm::Visual',
    name='Visual',
    extra_arguments=[{'use_intra_process_comms': False}]
)