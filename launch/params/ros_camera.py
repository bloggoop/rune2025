import os
from ament_index_python.packages import get_package_share_directory

camera_params_ = os.path.join(
    get_package_share_directory('ros_camera'), 'config', 'front.yaml')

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