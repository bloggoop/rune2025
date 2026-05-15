import os
from ament_index_python.packages import get_package_share_directory

transform_topic_name = {
    "sub_camera_units_topic_name": "/recognition_package/autoaim/camera/units",
    "pub_odom_units_topic_name": "/autoaim/odom/units",
    "pub_camera2odom_topic_name": "/autoaim/transform/camera2odom",
    "pub_debug_time_match_yaw_topic_name": "/autoaim/debug/odom/yaw",
    "pub_debug_time_match_pitch_topic_name": "/autoaim/debug/odom/pitch",
    "source_frame": "camera_frame",
    "target_frame": "odom_frame"
}