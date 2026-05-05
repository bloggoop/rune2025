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
    fire_control_config = os.path.join(
        get_package_share_directory('fire_control_package'), 'config', 'fire_params.yaml')
    bullet_solve_config = os.path.join(
        get_package_share_directory('fire_control_package'), 'config', 'bullet_params.yaml')
# ------------------------------------------ rune config ----------------------------------------- #
    # 比赛使用参数
    # rune_reco_config = os.path.join(
    #     get_package_share_directory('rune'),
    #     'config',
    #     'reco_config.yaml'
    # )
    # # 家里测试使用参数
    # rune_reco_hometest_config = os.path.join(
    #     get_package_share_directory('rune'),
    #     'config',
    #     'reco_home_test.yaml'
    # )
    # rune_control_config = os.path.join(
    #     get_package_share_directory('rune'), 'config', 'control_node.yaml'
    # )
    rune_tracker_config = os.path.join(
        get_package_share_directory('rune'),
        'config',
        'tracker_node.yaml'
    )
    openvino_config = os.path.join(
        get_package_share_directory('rune'),
        'config',
        'OpenVINO_rune.yaml'
    )
    prediction_config= os.path.join(
        get_package_share_directory('rune'),
        'config',
        'predict_config.yaml'
    )
# ------------------------------------------ topic config ----------------------------------------- #
    transform_topic_name = {
        "sub_camera_units_topic_name": "/recognition_package/autoaim/camera/units",
        "pub_odom_units_topic_name": "/autoaim/odom/units",
        "pub_camera2odom_topic_name": "/autoaim/transform/camera2odom",
        "pub_debug_time_match_yaw_topic_name": "/autoaim/debug/odom/yaw",
        "pub_debug_time_match_pitch_topic_name": "/autoaim/debug/odom/pitch",
        "source_frame": "camera_frame",
        "target_frame": "odom_frame"
    }

    HIK_Main_config = {
      "exposure_time": 1200.0,
      "gain": 16.0,
      "camera_acsn": 'DA5321050',
      "camera_namespace": 'camera_bridge',
      "use_sensor_data_qos": True,
      "fps": 160.0,
      "ReverseX": False,
      "ReverseY": False,
      "use_callback": False,
      "use_queue": True,
      "use_camera_stamp": True,
      "use_record": False,
      "record_fps": 10,
    }

    HIK_Main_Recognition_config = {
        "sub_image_topic_name": "/camera/front/capture",
        "sub_camera_info_topic_name": "/camera/front/camera_info",
        "pub_armors_topic_name": "/autoaim/camera/units",
        "debug": {
            "debug": True,                          # 调试模式
            "src": False,                           # 显示原图
            "rec": True,                            # 显示识别图
            "classifier_input": False,              # 显示数字识别输入
            "lightbar_area": False,                 # 显示面积筛除
            "lightbar_fit_degree": False,           # 显示拟合度筛除
            "lightbar_angle": False,                # 显示角度筛除
            "lightbar_h_w_ratio": False,            # 显示长宽比筛除
            "enemy_lightbar": False,                # 显示敌方灯条
            "perpendicularity": False,              # 显示垂直度筛除
            "angle_diff": False,                    # 显示灯条对角度筛除
            "length_ratio": False,                  # 显示灯条对长度比筛除
            "dist_length_ratio": False,             # 显示灯条对距离比筛除
            'classifier': True,                     # 显示数字识别
        },
        "is_use_buffer": False,
    }

    HIL_feel_config = {
      "camera_namespace": 'camera_bridge',
      "use_sensor_data_qos": True,
      "fps": 10.0,
      "use_callback": False,
      "use_record": False,
      "record_fps": 10,
    }

    HIK_Right_config = {
      "camera_acsn": 'DA5321050',
      "exposure_time": 1200.0,
      "gain": 16.0,
    }
    
    HIK_Left_config = {
      "camera_acsn": 'DA4546710',
      "exposure_time": 1200.0,
      "gain": 16.0,
    }
    
    HIK_Back_config = {
      "camera_acsn": 'DA5342827',
      "exposure_time": 1200.0,
      "gain": 16.0,
    }

    HIK_feel_rec_config = {
        "debug": {
            "debug": False,                         # 调试模式
            "src": False,                           # 显示原图
            "rec": True,                            # 显示识别图
            "classifier_input": False,              # 显示数字识别输入
            "lightbar_area": False,                 # 显示面积筛除
            "lightbar_fit_degree": False,           # 显示拟合度筛除
            "lightbar_angle": False,                # 显示角度筛除
            "lightbar_h_w_ratio": False,            # 显示长宽比筛除
            "enemy_lightbar": False,                # 显示敌方灯条
            "perpendicularity": False,              # 显示垂直度筛除
            "angle_diff": False,                    # 显示灯条对角度筛除
            "length_ratio": False,                  # 显示灯条对长度比筛除
            "dist_length_ratio": False,             # 显示灯条对距离比筛除
            'classifier': True,                     # 显示数字识别
        },
        "is_use_buffer": False,
    }

    HIK_Left_Recognition_config = {
        "sub_image_topic_name": "/camera_bridge/HIK_Left/image",
        "sub_camera_info_topic_name": "/camera_bridge/HIK_Left/camera_info",
        "pub_armors_topic_name": "/autoaim/HIK_Left/units",
    }
    
    HIK_Right_Recognition_config = {
        "sub_image_topic_name": "/camera_bridge/HIK_Right/image",
        "sub_camera_info_topic_name": "/camera_bridge/HIK_Right/camera_info",
        "pub_armors_topic_name": "/autoaim/HIK_Right/units",
    }
    
    HIK_Back_Recognition_config = {
        "sub_image_topic_name": "/camera_bridge/HIK_Back/image",
        "sub_camera_info_topic_name": "/camera_bridge/HIK_Back/camera_info",
        "pub_armors_topic_name": "/autoaim/HIK_Back/units",
    }

    
    tracker_model_sub_camera_units_topic_name = "/recognition_package/autoaim/camera/units"
    tracker_model_sub_odom_units_topic_name = "/autoaim/odom/units"
    tracker_model_sub_camera2odom_topic_name = "/autoaim/transform/camera2odom"
    
    cv_model_tracker_topic_name = {
        "sub_camera_units_topic_name": tracker_model_sub_camera_units_topic_name,
        "sub_odom_units_topic_name": tracker_model_sub_odom_units_topic_name,
        "sub_camera2odom_topic_name": tracker_model_sub_camera2odom_topic_name,
        "pub_odom_units_topic_name": "/tracker/cv_model/odom_units",
        "pub_odom_tracked_units_topic_name": "/tracker/cv_model/odom_tracked_units",
        "debug_topic": "/debug/cv_model"
    }
    normal_spinning_model_tracker_topic_name = {
        "sub_camera_units_topic_name": tracker_model_sub_camera_units_topic_name,
        "sub_odom_units_topic_name": tracker_model_sub_odom_units_topic_name,
        "sub_camera2odom_topic_name": tracker_model_sub_camera2odom_topic_name,
        "pub_odom_units_topic_name": "/tracker/normal_spinning_model/odom_units",
        "pub_odom_tracked_units_topic_name": "/tracker/normal_spinning_model/odom_tracked_units"
    }
    outpost_spin_model_tracker_topic_name = {
        "debug": False,
        "sub_camera_units_topic_name": tracker_model_sub_camera_units_topic_name,
        "sub_odom_units_topic_name": tracker_model_sub_odom_units_topic_name,
        "sub_camera2odom_topic_name": tracker_model_sub_camera2odom_topic_name,
        "pub_odom_units_topic_name": "/tracker/outpost_spinning_model/odom_units",
        "pub_odom_tracked_units_topic_name": "/tracker/outpost_spinning_model/odom_tracked_units"
    }
    outpost_spinning_model_tracker_topic_name = {
        "debug": False,
        "sub_camera_units_topic_name": tracker_model_sub_camera_units_topic_name,
        "sub_odom_units_topic_name": tracker_model_sub_odom_units_topic_name,
        "sub_camera2odom_topic_name": tracker_model_sub_camera2odom_topic_name,
        "pub_odom_units_topic_name": "/tracker/outpost_spinning_model/odom_units",
        "pub_odom_tracked_units_topic_name": "/tracker/outpost_spinning_model/odom_tracked_units"
    }

    normal_spinning_model_pekf_tracker_topic_name = {
        "debug": False,
        "sub_recognition_units_topic_name": tracker_model_sub_camera_units_topic_name,
        "sub_camera_info_topic_name": "/camera/front/camera_info",
        "sub_camera2odom_topic_name": tracker_model_sub_camera2odom_topic_name,
        "sub_odom_units_topic_name" : tracker_model_sub_odom_units_topic_name,
        "pub_odom_units_topic_name": "/tracker/normal_spinning_model_pekf/odom_units",
        "pub_odom_tracked_units_topic_name": "/tracker/normal_spinning_model_pekf/odom_tracked_units"
    }

# ------------------------------------------ TF2 ----------------------------------------- #
    gimbal2camera = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='gimbal_to_camera',
        arguments=['--frame-id', 'gimbal_frame', '--child-frame-id', 'camera_frame',
                   '--x', '0.0', '--y', '0.0', '--z', '0.0',
                   '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0']
    )
    gimbal2VT = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='gimbal_to_VT',
        arguments=['--frame-id', 'gimbal_frame', '--child-frame-id', 'VT_frame',
                   '--x', '0.0', '--y', '0.0', '--z', '0.0',
                   '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0']
    )    

# ---------------------------------------- ComposableNode ---------------------------------------- #
    sentry_auto_system = ComposableNodeContainer(
        name='sentry_auto_system_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=[
            ComposableNode(
                package='fire_control_package',
                plugin='rm::FireControlNode',
                name='fire_control_package',
                parameters=[fire_control_config, bullet_solve_config],
                extra_arguments=[{'use_intra_process_comms': False}]
                ),

            ComposableNode(
                package='bag_recorder',
                plugin='rm::BagRecorder',
                name='bag_recorder',
                extra_arguments=[{'use_intra_process_comms': False}]
                ),

            ComposableNode(
                package='transform',
                plugin='rm::transform::Coordinate',
                name='coordinate',
                parameters=[transform_topic_name],
                extra_arguments=[{'use_intra_process_comms': False}]
                ),
            # ComposableNode(
            #     package='ba_solver',
            #     plugin='rm::basolver::BaSolver',
            #     name='ba_solver',
            #     parameters=[],
            #     extra_arguments=[{'use_intra_process_comms': True}]
            # ),

            # ComposableNode(
            #     package='ros_camera',
            #     plugin='rmCamera::CameraNode',
            #     name='camera_frame',
            #     parameters=[camera_params_],
            #     extra_arguments=[{'use_intra_process_comms': True}]
            #     ),

            ComposableNode(
                package='camera_bridge',
                plugin='CameraBridge::HIK',
                name='camera_frame',
                parameters=[HIK_Main_config],
                extra_arguments=[{'use_intra_process_comms': False}]
                ),

            ComposableNode(
                package='information_package',
                plugin='rm::InformationNode',
                name='information_package',
                parameters=[information_camera_config],
                extra_arguments=[{'use_intra_process_comms': False}]
                ),

            ComposableNode(
                package='drivers',
                plugin='drivers::SerialBridge',
                name='serial_bridge',
                parameters=[serial_bridge_config],
                extra_arguments=[{'use_intra_process_comms': False}],
                ),
            
            ComposableNode(
                package='recognition_package',
                plugin='rm::RecognitionNode',
                name='recognition_package',
                parameters=[HIK_Main_Recognition_config, recognition_config, reco_sub_pub_topic_name],
                extra_arguments=[{'use_intra_process_comms': True}]
                ),

            ComposableNode(
                package='rune',
                plugin='rune::TransformNode',
                name='transform_node',
                namespace='rune',
                extra_arguments=[{'use_intra_process_comms': False}]
                ),
            
            ComposableNode(
                package='tracker',
                plugin='rm::tracker::CV_Model',
                name='CV_Model',
                parameters=[filter_config, cv_model_tracker_topic_name],
                extra_arguments=[{'use_intra_process_comms': False}]
                ),
            ComposableNode(
                package='tracker',
                plugin='rm::tracker::NormalSpinning_Model',
                name='NormalSpinning_Model',
                parameters=[filter_config, normal_spinning_model_tracker_topic_name],
                extra_arguments=[{'use_intra_process_comms': True}]
                ),
            ComposableNode(
                package='tracker',
                plugin='rm::tracker::OutpostSpin_Model',
                name='OutpostSpin_Model',
                parameters=[filter_config, outpost_spin_model_tracker_topic_name],
                extra_arguments=[{'use_intra_process_comms': False}]
                ),
            ComposableNode(
                package='tracker',
                plugin='rm::tracker::NormalSpinning_Model_pekf',
                name='NormalSpinning_Model_pekf',
                parameters=[filter_config, normal_spinning_model_pekf_tracker_topic_name],
                extra_arguments=[{'use_intra_process_comms': False}]
                ),
            
            # ComposableNode(
            #     package = 'rune',
            #     plugin = 'rune::TestNode',
            #     name = 'TestNode',
            #     namespace = 'rune',
            #     extra_arguments=[{'use_intra_process_comms': True}]
            # ),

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

            ComposableNode(
                package='rune',
                plugin='rune::TrackerNode',
                name='tracker_node',
                namespace='rune',
                parameters=[rune_tracker_config],
                extra_arguments=[{'use_intra_process_comms': True}]
                ),

            ComposableNode(
                package='rune',
                plugin='rune::PredictionNode',
                name='prediction_node',
                namespace='rune',
                parameters=[prediction_config],
                extra_arguments=[{'use_intra_process_comms': True}]
                )
        ],
        output='both',
        on_exit=launch.actions.Shutdown(),
    )

    sentry_feel_system = ComposableNodeContainer(
        name='sentry_feel_system_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='recognition_package',
                plugin='rm::RecognitionNode',
                name='left_recognition',
                parameters=[HIK_feel_rec_config, HIK_Left_Recognition_config, recognition_config, reco_sub_pub_topic_name],
                extra_arguments=[{'use_intra_process_comms': True}]
                ),
            
            ComposableNode(
                package='recognition_package',
                plugin='rm::RecognitionNode',
                name='right_recognition',
                parameters=[HIK_feel_rec_config, HIK_Right_Recognition_config, recognition_config, reco_sub_pub_topic_name],
                extra_arguments=[{'use_intra_process_comms': True}]
                ),
            
            ComposableNode(
                package='recognition_package',
                plugin='rm::RecognitionNode',
                name='back_recognition',
                parameters=[HIK_feel_rec_config, HIK_Back_Recognition_config, recognition_config, reco_sub_pub_topic_name],
                extra_arguments=[{'use_intra_process_comms': True}]
                ),
            
            ComposableNode(
                package='camera_bridge',
                plugin='CameraBridge::HIK',
                name='HIK_Right',
                parameters=[HIL_feel_config, HIK_Right_config],
                extra_arguments=[{'use_intra_process_comms': True}]
                ),
            ComposableNode(
                package='camera_bridge',
                plugin='CameraBridge::HIK',
                name='HIK_Left',
                parameters=[HIL_feel_config, HIK_Left_config],
                extra_arguments=[{'use_intra_process_comms': True}]
                ),
            ComposableNode(
                package='camera_bridge',
                plugin='CameraBridge::HIK',
                name='HIK_Back',
                parameters=[HIL_feel_config, HIK_Back_config],
                extra_arguments=[{'use_intra_process_comms': True}]
                ),
        ],
        output='both',
        on_exit=launch.actions.Shutdown(),
    )

    return LaunchDescription([gimbal2camera, gimbal2VT, sentry_auto_system])