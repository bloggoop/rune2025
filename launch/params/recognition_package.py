import os
from ament_index_python.packages import get_package_share_directory

recognition_config = os.path.join(
    get_package_share_directory('recognition_package'), 'config', 'recognition_params.yaml')

reco_sub_pub_topic_name = os.path.join(
    get_package_share_directory('recognition_package'), 'config', 'sub_pub_topic_name.yaml')