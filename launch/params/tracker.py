import os
from ament_index_python.packages import get_package_share_directory

filter_config = os.path.join(
    get_package_share_directory('tracker'), 'config', 'filter_params.yaml')


USE_BA_SOLVER = False

tracker_model_sub_camera_units_topic_name = ""
tracker_model_sub_odom_units_topic_name = ""
tracker_model_sub_camera2odom_topic_name = ""

if USE_BA_SOLVER:
    tracker_model_sub_camera_units_topic_name = "/ba/camera/units"
    tracker_model_sub_odom_units_topic_name = "/ba/odom/units"
    tracker_model_sub_camera2odom_topic_name = "/ba/transform/camera2odom"
else:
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